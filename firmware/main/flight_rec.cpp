// Flight recorder runtime: the three producer rings, the sender task, NVS
// config. See flight_rec.h for the contract and docs/flight-recorder.md.
#include "flight_rec.h"

#include <string.h>

#include <atomic>
#include <new>

#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu_sampler.h"
#include "leg_odom.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "shared.h"
#include "timesync.h"
#include "wifi_link.h"

namespace robot {
namespace flight {
namespace {

using flightrec::Ev;
using flightrec::Source;

static_assert(obs::kNumBusJoints <= flightrec::kMaxJoints,
              "the record carries at most kMaxJoints joints");

constexpr const char* kNs = "bimo";
constexpr const char* kKeyIp = "rec_ip";
constexpr const char* kKeyPort = "rec_port";
constexpr const char* kKeyOn = "rec_on";
constexpr const char* kKeyIdle = "rec_idle";

constexpr int kDefaultIdleHz = 10;
// A bench read slower than this WITH a servo missing means a servo is silent and
// the SYNC READ is sitting out its timeouts: after kSlowReadsToBackoff such reads in
// a row, pause reads for kBackoffUs rather than stall the pose stream. A slow read
// where every servo answered is a scheduling stall, not a silent servo: no back-off
// (10-30: the old 1 s back-off on any slow read blanked ~20-40 % of a stand's ticks).
constexpr uint32_t kBenchReadSlowUs = 8000;
constexpr int kSlowReadsToBackoff = 2;
constexpr int64_t kBackoffUs = 250000;
constexpr int kSenderPeriodMs = 4;
constexpr int64_t kHelloPeriodUs = 1000000;

// Rings: 16 x 578 B each, one per producer task. ctrl makes 50/s, the sender
// drains every 4 ms, so 16 slots is 320 ms of WiFi/scheduler stall before ctrl
// drops anything. The bench loop's ring (its ~43 Hz bench ticks and its
// events) comes from the heap at start(): static DRAM is full.
using HouseRing = flightrec::Ring<16>;
flightrec::Ring<16> g_ring_ctrl;
HouseRing g_ring_house;
HouseRing* g_ring_bench = nullptr;

std::atomic<bool> g_enabled{false};
std::atomic<uint32_t> g_ip{0};          // host order
std::atomic<uint16_t> g_port{flightrec::kDefaultPort};
std::atomic<int> g_idle_hz{kDefaultIdleHz};
uint32_t g_boot_id = 0;
TaskHandle_t g_house_task = nullptr;
TaskHandle_t g_bench_task = nullptr;

std::atomic<uint32_t> g_seq{0};
std::atomic<uint32_t> g_sent{0};
std::atomic<uint32_t> g_drop_ring{0};
std::atomic<uint32_t> g_drop_net{0};
std::atomic<uint32_t> g_drop_task{0};
std::atomic<uint32_t> g_max_push_ctrl{0};
std::atomic<uint32_t> g_max_push_house{0};
std::atomic<uint32_t> g_bench_read_us{0};
std::atomic<uint32_t> g_bench_read_max{0};
std::atomic<uint32_t> g_bench_reads{0};
std::atomic<uint32_t> g_bench_backoffs{0};
std::atomic<uint32_t> g_ctrl_records{0};
std::atomic<uint32_t> g_bench_records{0};
std::atomic<uint32_t> g_idle_records{0};
std::atomic<uint32_t> g_events{0};

// Bench-loop-task-only state (recordBench, houseTick, idleDue).
int64_t g_backoff_until = 0;
int g_slow_missing = 0;         // consecutive slow reads with a servo missing
int64_t g_next_idle = 0;
uint32_t g_house_ticks = 0;
uint8_t g_last_bal_state = 0;
int g_last_mode = -1;
// ctrl-only state.
uint8_t g_last_link_state = 0xFF;
// The records being built, one per producer, in static storage rather than
// on the producers' stacks (a Tick is ~0.6 KB). Each is touched by its one
// producer task only; placement new resets it. The bench tick is the bench
// loop task's.
flightrec::Tick g_ctrl_tick;
flightrec::Tick g_house_tick;
scsbus::Feedback g_house_fb[obs::kNumBusJoints];

// A core-0/benched producer of events: housekeeping (CLI lines, their output,
// link edges) or the bench loop (its ticks, its prints, mode and balance
// changes). Each has its own ring and its own scratch, so neither ever waits
// on the other (bench_loop.h).
// The scratch is raw storage (placement new per event), so it sits in .bss.
struct Scratch {
    alignas(flightrec::Event) unsigned char e[sizeof(flightrec::Event)];
    char line[flightrec::kMaxText + 1];
};
Scratch g_scratch_house;
// The bench loop's half, one heap block (start()).
struct BenchMem {
    HouseRing ring;
    Scratch scratch;
};
struct Producer {
    HouseRing* ring;
    uint8_t src;                               // flightrec::Event::src
    Scratch* scratch;
};
Producer g_prod_house{&g_ring_house, 0, &g_scratch_house};
Producer g_prod_bench{nullptr, 2, nullptr};

constexpr int kSenderStackWords = 3072;
StackType_t g_sender_stack[kSenderStackWords];
StaticTask_t g_sender_tcb;

flightrec::Header header(int64_t t_boot_us) {
    flightrec::Header h;
    h.boot_id = g_boot_id;
    h.seq = g_seq.fetch_add(1, std::memory_order_relaxed);
    h.t_boot_us = static_cast<uint64_t>(t_boot_us);
    h.t_utc_us = timeFromBootUs(t_boot_us);
    h.drop_ring = g_drop_ring.load(std::memory_order_relaxed);
    h.drop_net = g_drop_net.load(std::memory_order_relaxed);
    return h;
}

void noteMax(std::atomic<uint32_t>& m, uint32_t v) {
    // Two producers note into g_max_push_house: compare-and-swap, so neither's max is lost.
    uint32_t cur = m.load(std::memory_order_relaxed);
    while (v > cur && !m.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {
    }
}

template <size_t N>
bool pushTick(flightrec::Ring<N>& ring, const flightrec::Tick& t, int64_t t0) {
    // The seq is taken even when the ring is full: the hole it leaves is how
    // the collector learns of the drop.
    const flightrec::Header h = header(t0);
    uint8_t* slot = ring.claim();
    if (!slot) {
        g_drop_ring.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    ring.publish(flightrec::encodeTick(slot, flightrec::kMaxPacket, h, t));
    return true;
}

template <size_t N>
void pushEvent(flightrec::Ring<N>& ring, const flightrec::Event& e) {
    const flightrec::Header h = header(esp_timer_get_time());
    uint8_t* slot = ring.claim();
    if (!slot) {
        g_drop_ring.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    ring.publish(flightrec::encodeEvent(slot, flightrec::kMaxPacket, h, e));
    g_events.fetch_add(1, std::memory_order_relaxed);
}

// The calling task's producer, or nullptr (counted) for any other task.
Producer* producer() {
    const TaskHandle_t me = xTaskGetCurrentTaskHandle();
    if (g_house_task != nullptr && me == g_house_task) return &g_prod_house;
    if (g_bench_task != nullptr && me == g_bench_task && g_prod_bench.ring != nullptr) {
        return &g_prod_bench;
    }
    g_drop_task.fetch_add(1, std::memory_order_relaxed);
    return nullptr;
}

bool onBenchTask() {
    if (g_bench_task != nullptr && xTaskGetCurrentTaskHandle() == g_bench_task &&
        g_ring_bench != nullptr) {
        return true;
    }
    g_drop_task.fetch_add(1, std::memory_order_relaxed);
    return false;
}

void fillImu(flightrec::Tick& t, const imu::Sample& s, bool valid, int64_t t0) {
    if (!valid) return;
    t.flags |= flightrec::kTfImuValid;
    t.imu_age_us = static_cast<int32_t>(t0 - static_cast<int64_t>(s.t_us));
    memcpy(t.accel, s.accel, sizeof t.accel);
    memcpy(t.gyro, s.gyro, sizeof t.gyro);
    memcpy(t.quat, s.quat, sizeof t.quat);
    memcpy(t.up, s.up, sizeof t.up);
    flightrec::rollPitchFromQuat(t.quat, &t.roll, &t.pitch);
}

void fillFeedback(flightrec::Joint& j, const scsbus::Feedback& f) {
    j.status = f.status;
    j.temp_c = f.temperature_c;
    j.voltage_dv = f.voltage_dv;
    j.moving = f.moving;
    j.pos = flightrec::sat16(f.position);
    j.speed = flightrec::sat16(f.speed);
    j.load = flightrec::sat16(f.load);
    j.current = flightrec::sat16(f.current);
}

// -- NVS ---------------------------------------------------------------------
void loadConfig() {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return;
    uint32_t ip = 0;
    uint16_t port = 0;
    uint8_t on = 0, idle = 0;
    if (nvs_get_u32(h, kKeyIp, &ip) == ESP_OK) g_ip.store(ip);
    if (nvs_get_u16(h, kKeyPort, &port) == ESP_OK && port != 0) g_port.store(port);
    if (nvs_get_u8(h, kKeyIdle, &idle) == ESP_OK) g_idle_hz.store(idle);
    if (nvs_get_u8(h, kKeyOn, &on) == ESP_OK) g_enabled.store(on != 0 && g_ip.load() != 0);
    nvs_close(h);
}

void saveConfig() {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u32(h, kKeyIp, g_ip.load());
    nvs_set_u16(h, kKeyPort, g_port.load());
    nvs_set_u8(h, kKeyOn, g_enabled.load() ? 1 : 0);
    nvs_set_u8(h, kKeyIdle, static_cast<uint8_t>(g_idle_hz.load()));
    nvs_commit(h);
    nvs_close(h);
}

// -- the sender ----------------------------------------------------------------
size_t buildHello(uint8_t* out, size_t cap) {
    flightrec::Hello m;
    const esp_app_desc_t* d = esp_app_get_description();
    strncpy(m.fw, d->version, sizeof m.fw - 1);
    TimeStatus ts;
    timeGetStatus(ts);
    m.utc_synced = ts.synced ? 1 : 0;
    m.ntp_syncs = ts.syncs;
    m.enabled = g_enabled.load() ? 1 : 0;
    m.idle_hz = static_cast<uint8_t>(g_idle_hz.load());
    m.cal_ok = g_cal_from_nvs.load() ? 1 : 0;
    m.produced = g_seq.load();
    m.sent = g_sent.load();
    m.drop_ring = g_drop_ring.load();
    m.drop_net = g_drop_net.load();
    m.max_push_ctrl_us = g_max_push_ctrl.load();
    m.max_push_house_us = g_max_push_house.load();
    m.bench_read_us = g_bench_read_us.load();
    m.ctrl_ticks = g_telemetry.ticks.load();
    m.ctrl_late = g_telemetry.overruns.load();
    m.ctrl_worst_us = g_telemetry.worst_tick_us.load();
    m.us_read = g_telemetry.us_read.load();
    m.us_imu = g_telemetry.us_imu.load();
    m.us_obs = g_telemetry.us_obs.load();
    m.us_net = g_telemetry.us_net.load();
    m.us_write = g_telemetry.us_write.load();
    m.us_other = g_telemetry.us_other.load();
    m.uptime_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    // A torn read against a `cal` write is a one-hello glitch; the collector
    // keeps the latest hello per session and says so.
    const obs::Calibration& cal = calibration();
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        m.id[b] = obs::kBusServoId[b];
        m.fitted[b] = cal.fitted[b];
        m.dir[b] = cal.dir[b];
        m.zero[b] = flightrec::sat16(cal.zero_steps[b]);
    }
    return flightrec::encodeHello(out, cap, header(esp_timer_get_time()), m);
}

bool sendOne(int sock, const uint8_t* p, size_t len) {
    const uint32_t ip = g_ip.load();
    if (sock < 0 || ip == 0 || !wifiConnected()) return false;
    sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = lwip_htonl(ip);
    to.sin_port = lwip_htons(g_port.load());
    return lwip_sendto(sock, p, len, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&to),
                       sizeof to) == static_cast<int>(len);
}

template <size_t N>
void drain(flightrec::Ring<N>& ring, int sock) {
    size_t len = 0;
    while (const uint8_t* p = ring.peek(&len)) {
        if (sendOne(sock, p, len)) {
            g_sent.fetch_add(1, std::memory_order_relaxed);
        } else {
            g_drop_net.fetch_add(1, std::memory_order_relaxed);
        }
        ring.pop();
    }
}

void senderTask(void*) {
    int sock = -1;
    int64_t next_hello = 0;
    static uint8_t hello[flightrec::kMaxPacket];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(kSenderPeriodMs));
        if (sock < 0 && wifiConnected()) {
            sock = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        }
        // Drained even while disabled: a record produced just before `rec off`
        // still goes out (or is counted), and the rings start the next
        // recording empty.
        drain(g_ring_ctrl, sock);
        drain(g_ring_house, sock);
        if (g_ring_bench != nullptr) drain(*g_ring_bench, sock);
        const int64_t now = esp_timer_get_time();
        if (g_enabled.load() && now >= next_hello) {
            next_hello = now + kHelloPeriodUs;
            const size_t n = buildHello(hello, sizeof hello);
            if (n && sendOne(sock, hello, n)) {
                g_sent.fetch_add(1, std::memory_order_relaxed);
            } else {
                g_drop_net.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }
}

}  // namespace

bool enabled() { return g_enabled.load(std::memory_order_relaxed); }

void start() {
    g_boot_id = esp_random();
    if (g_boot_id == 0) g_boot_id = 1;
    loadConfig();
    // Without it the bench loop's records and events are dropped and counted
    // (drop_task), and everything else records as before.
    void* mem = heap_caps_malloc(sizeof(BenchMem), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (mem != nullptr) {
        BenchMem* m = new (mem) BenchMem();
        g_ring_bench = &m->ring;
        g_prod_bench.scratch = &m->scratch;
        g_prod_bench.ring = g_ring_bench;
    }
    // Below the IMU sampler (4) and the link tasks (5), above housekeeping (2):
    // the rings drain promptly while the CLI is busy, and nothing that keeps
    // the robot safe ever waits on a send.
    xTaskCreateStaticPinnedToCore(senderTask, "flightrec", kSenderStackWords, nullptr,
                                  3, g_sender_stack, &g_sender_tcb, 0);
}

// -- ctrl (core 1) -------------------------------------------------------------
#if BIMO_LEG_ODOM
void ctrlEvent(Ev code, const char* text, int32_t a, int32_t b) {
    if (!enabled()) return;
    flightrec::Event e;
    e.code = code;
    e.src = 1;
    e.a = a;
    e.b = b;
    flightrec::setText(e, text);
    pushEvent(g_ring_ctrl, e);
}
#endif

void recordCtrl(const CtrlView& v) {
    if (!enabled()) return;
    const int64_t t_in = esp_timer_get_time();
    flightrec::Tick& t = *new (&g_ctrl_tick) flightrec::Tick();
    t.source = Source::kCtrl;
    t.link_state = v.link_state;
    t.tick = v.tick;
    t.work_us = static_cast<uint32_t>(t_in - v.t0_us);
    t.fb_off_us = static_cast<int32_t>((v.read0_us + v.read1_us) / 2 - v.t0_us);
    t.fb_read_us = static_cast<uint32_t>(v.read1_us - v.read0_us);
    if (v.torque_on) t.flags |= flightrec::kTfTorque;
    if (v.fallen) t.flags |= flightrec::kTfFallen;
    if (v.nwr > 0) t.flags |= flightrec::kTfWrote;
    if (v.nfit > 0) t.flags |= flightrec::kTfFbRead;
    if (v.imu) fillImu(t, *v.imu, v.imu->valid, v.t0_us);
    for (int i = 0; i < v.ncmd && i < flightrec::kNumCmd; ++i) t.ctrl.cmd[i] = v.cmd[i];
    t.ctrl.phase = v.phase;
    t.ctrl.vbat_mv = v.vbat_mv;
    t.ctrl.batt = v.batt;

    // The loop's own target for each of the policy's joints, before the shaper
    // and the takeover ramp: the action through the trained action map, or the
    // get-up's or the walk's reference plus the policy's correction.
    int32_t nominal[obs::kNumBusJoints];
    bool nom_ok[obs::kNumBusJoints] = {};
    if (v.target && v.cal) {
        for (int j = 0; j < obs::kNumJoints; ++j) {
            const int b = obs::policyToBus(j);
            nominal[b] = obs::angleToSteps(j, v.target[j], *v.cal);
            nom_ok[b] = true;
        }
    }
    // bus index -> its slot in this tick's SYNC WRITE, -1 = not written
    int wr_of_bus[obs::kNumBusJoints];
    for (int b = 0; b < obs::kNumBusJoints; ++b) wr_of_bus[b] = -1;
    for (int w = 0; w < v.nwr; ++w) {
        const int b = obs::busIndexOfId(v.wr_id[w]);
        if (b >= 0) wr_of_bus[b] = w;
    }
    int n = 0;
    for (int k = 0; k < v.nfit && n < flightrec::kMaxJoints; ++k) {
        const int b = v.fit_bus[k];
        flightrec::Joint& j = t.joint[n++];
        j.bus = static_cast<uint8_t>(b);
        if (v.fit_pol[k] >= 0) j.flags |= flightrec::kJfDriven;
        if (v.fb_ok[b]) j.flags |= flightrec::kJfFbOk;
        fillFeedback(j, v.fb[b]);
        const int w = wr_of_bus[b];
        if (w >= 0) {
            j.goal = flightrec::sat16(v.wr_steps[w]);
            j.goal_speed = v.wr_speed ? v.wr_speed[w] : 0;
            j.flags |= flightrec::kJfGoalValid | flightrec::kJfWritten;
        }
        if (nom_ok[b]) {
            j.nominal = flightrec::sat16(nominal[b]);
            j.flags |= flightrec::kJfNomValid;
        } else if (j.flags & flightrec::kJfGoalValid) {
            // a HELD servo: its target is the hold the loop wrote
            j.nominal = j.goal;
            j.flags |= flightrec::kJfNomValid;
        }
    }
    t.njoint = static_cast<uint8_t>(n);
    if (pushTick(g_ring_ctrl, t, v.t0_us)) g_ctrl_records.fetch_add(1, std::memory_order_relaxed);
    if (v.link_state != g_last_link_state) {
        flightrec::Event e;
        e.code = Ev::kLinkState;
        e.src = 1;
        e.a = g_last_link_state == 0xFF ? -1 : g_last_link_state;
        e.b = v.link_state;
        g_last_link_state = v.link_state;
        pushEvent(g_ring_ctrl, e);
    }
    noteMax(g_max_push_ctrl, static_cast<uint32_t>(esp_timer_get_time() - t_in));
}

// -- housekeeping (core 0) and the bench loop (core 1) ----------------------------
void bindHouseTask() { g_house_task = xTaskGetCurrentTaskHandle(); }
void bindBenchTask() { g_bench_task = xTaskGetCurrentTaskHandle(); }

void event(Ev code, const char* text, int32_t a, int32_t b) {
    if (!enabled()) return;
    Producer* pr = producer();
    if (pr == nullptr) return;
    const int64_t t_in = esp_timer_get_time();
    // The producer's own scratch, like g_house_tick: this runs deep inside CLI
    // commands and ticks (via the sink), where a 0.3 KB local is not free.
    flightrec::Event& e = *new (pr->scratch->e) flightrec::Event();
    e.code = code;
    e.src = pr->src;
    e.a = a;
    e.b = b;
    flightrec::setText(e, text);
    pushEvent(*pr->ring, e);
    noteMax(g_max_push_house, static_cast<uint32_t>(esp_timer_get_time() - t_in));
}

void outputText(const char* text, int32_t chan) {
    if (!enabled() || text == nullptr) return;
    Producer* pr = producer();
    if (pr == nullptr) return;
    // One event per line; empty lines are dropped.
    const char* p = text;
    char* line = pr->scratch->line;   // the producer's own
    constexpr size_t kLineCap = sizeof(Scratch::line);
    int lines = 0;
    while (*p) {
        size_t n = strcspn(p, "\r\n");
        if (n > 0) {
            const size_t m = n < kLineCap - 1 ? n : kLineCap - 1;
            memcpy(line, p, m);
            line[m] = 0;
            event(Ev::kOut, line, chan);
            // A held reply comes as one string (`track steps`: 17 lines) and
            // housekeeping's ring has 16 slots: let the sender drain it.
            if (++lines % 8 == 0 && pr == &g_prod_house) {
                vTaskDelay(pdMS_TO_TICKS(kSenderPeriodMs + 1));
            }
        }
        p += n;
        while (*p == '\r' || *p == '\n') ++p;
    }
}

void houseTick() {
    if (!enabled()) {
        g_last_mode = -1;
        return;
    }
    const int mode = (g_mode_request.load() == Mode::kRun ? 1 : 0) |
                     (g_ctrl_owns_bus.load() ? 2 : 0);
    if (mode != g_last_mode) {
        g_last_mode = mode;
        event(Ev::kMode, (mode & 1) ? "run" : "bench", mode, g_arm_result.load());
    }
}

bool idleDue() {
    const int hz = g_idle_hz.load();
    if (!enabled() || hz <= 0) return false;
    const int64_t now = esp_timer_get_time();
    if (now < g_next_idle) return false;
    g_next_idle = now + 1000000 / hz;
    return true;
}

uint32_t recordBench(scsbus::Bus* bus, const BenchView& v) {
    if (!enabled() || !onBenchTask()) return 0;
    const int64_t t_in = esp_timer_get_time();
    flightrec::Tick& t = *new (&g_house_tick) flightrec::Tick();
    t.source = v.source;
    t.link_state = static_cast<uint8_t>(linkproto::LinkState::kBench);
    t.tick = ++g_house_ticks;
    t.work_us = v.work_us;
    if (v.traj_active) t.flags |= flightrec::kTfTraj;
    if (v.home_pending) t.flags |= flightrec::kTfHome;
    if (v.bal_engaged) t.flags |= flightrec::kTfBal;
    if (v.wrote) t.flags |= flightrec::kTfWrote;
    t.ctrl.home_stage = v.home_stage;
    t.bal = v.bal;
    t.ctrl.vbat_mv = g_telemetry.vbat_mv.load();   // the sync read below refines it
    {
        imu::Sample s{};
        uint32_t age_ms = 0;
        const bool have = peekImu(s, &age_ms);
        fillImu(t, s, have && s.valid, v.t0_us);
    }

    // The fitted set from the live calibration (only the CLI writes it, with
    // the bench lock held -- as this task holds it now, bench_loop.h).
    int fit_bus[obs::kNumBusJoints];
    uint8_t fit_id[obs::kNumBusJoints];
    const int nfit = fittedBusJoints(calibration(), fit_bus, fit_id);
    scsbus::Feedback* fb = g_house_fb;
    bool ok[obs::kNumBusJoints] = {};
    uint32_t spent = 0;
    const int64_t now = esp_timer_get_time();
    if (bus && nfit > 0 && now >= g_backoff_until) {
        const int64_t r0 = esp_timer_get_time();
        bus->syncReadFeedback(fit_id, static_cast<size_t>(nfit), fb, ok);
        const int64_t r1 = esp_timer_get_time();
        spent = static_cast<uint32_t>(r1 - r0);
        t.flags |= flightrec::kTfFbRead;
        t.fb_off_us = static_cast<int32_t>((r0 + r1) / 2 - v.t0_us);
        t.fb_read_us = spent;
        g_bench_read_us.store(spent);
        noteMax(g_bench_read_max, spent);
        g_bench_reads.fetch_add(1, std::memory_order_relaxed);
        // The leg odometry (leg_odom.h, a build option) on this very reading.
        if constexpr (odom::kFitted) {
            odom::Reading r;
            r.nfit = nfit;
            r.fit_bus = fit_bus;
            r.fb = fb;
            r.ok = ok;
            r.cal = &calibration();
            r.quat = t.quat;
            r.imu_valid = (t.flags & flightrec::kTfImuValid) != 0;
            r.imu_age_us = t.imu_age_us;
            odom::tick(odom::Loop::kBench, v.t0_us, r);
        }
        bool all = true;
        for (int k = 0; k < nfit; ++k) all = all && ok[k];
        // This tick's own pack: the first servo that answered (ctrl_task's
        // rule; 0 = none did, keep the beacon's). Published to the beacon as
        // well, which no armed loop is updating while benched.
        for (int k = 0; k < nfit; ++k) {
            if (ok[k] && fb[k].voltage_dv != 0) {
                t.ctrl.vbat_mv = static_cast<uint16_t>(fb[k].voltage_dv * 100u);
                g_telemetry.vbat_mv.store(t.ctrl.vbat_mv);
                break;
            }
        }
        g_slow_missing = (spent > kBenchReadSlowUs && !all) ? g_slow_missing + 1 : 0;
        if (g_slow_missing >= kSlowReadsToBackoff) {
            g_slow_missing = 0;
            g_backoff_until = r1 + kBackoffUs;
            g_bench_backoffs.fetch_add(1, std::memory_order_relaxed);
            event(Ev::kFbBackoff, "bench feedback: a servo silent on 2 slow reads in a row; "
                  "reads paused 250 ms", static_cast<int32_t>(spent));
        }
    }
    int n = 0;
    for (int k = 0; k < nfit && n < flightrec::kMaxJoints; ++k) {
        const int b = fit_bus[k];
        flightrec::Joint& j = t.joint[n++];
        j.bus = static_cast<uint8_t>(b);
        if (ok[k]) {
            j.flags |= flightrec::kJfFbOk;
            fillFeedback(j, fb[k]);
        }
        if (v.on && v.on[b]) {
            j.flags |= flightrec::kJfDriven;
            if (v.nominal) {
                j.nominal = flightrec::sat16(v.nominal[b]);
                j.flags |= flightrec::kJfNomValid;
            }
            if (v.goal) {
                j.goal = flightrec::sat16(v.goal[b]);
                j.flags |= flightrec::kJfGoalValid;
            }
            if (v.speed) j.goal_speed = v.speed[b];
            if (v.written && v.written[b]) j.flags |= flightrec::kJfWritten;
        }
    }
    t.njoint = static_cast<uint8_t>(n);
    if (v.bal.state != g_last_bal_state) {
        event(Ev::kBalState, nullptr, g_last_bal_state, v.bal.state);
        g_last_bal_state = v.bal.state;
    }
    if (pushTick(*g_ring_bench, t, v.t0_us)) {
        (v.source == Source::kBenchIdle ? g_idle_records : g_bench_records)
            .fetch_add(1, std::memory_order_relaxed);
    }
    const uint32_t total = static_cast<uint32_t>(esp_timer_get_time() - t_in);
    noteMax(g_max_push_house, total - spent);
    return total;
}

// -- configuration -------------------------------------------------------------
void getStatus(Status& out) {
    out.enabled = g_enabled.load();
    out.ip = g_ip.load();
    out.port = g_port.load();
    out.idle_hz = g_idle_hz.load();
    out.wifi = wifiConnected();
    out.utc = timeNowUs() != 0;
    out.boot_id = g_boot_id;
    out.seq = g_seq.load();
    out.sent = g_sent.load();
    out.drop_ring = g_drop_ring.load();
    out.drop_net = g_drop_net.load();
    out.drop_task = g_drop_task.load();
    out.max_push_ctrl_us = g_max_push_ctrl.load();
    out.max_push_house_us = g_max_push_house.load();
    out.bench_read_us = g_bench_read_us.load();
    out.bench_read_max_us = g_bench_read_max.load();
    out.bench_reads = g_bench_reads.load();
    out.bench_backoffs = g_bench_backoffs.load();
    out.ctrl_records = g_ctrl_records.load();
    out.bench_records = g_bench_records.load();
    out.idle_records = g_idle_records.load();
    out.events = g_events.load();
}

bool configure(uint32_t ip, uint16_t port, bool save) {
    if (ip == 0) return false;
    g_ip.store(ip);
    g_port.store(port ? port : flightrec::kDefaultPort);
    g_enabled.store(true);
    if (save) saveConfig();
    return true;
}

void setEnabled(bool on, bool save) {
    g_enabled.store(on && g_ip.load() != 0);
    if (save) saveConfig();
}

void setIdleHz(int hz, bool save) {
    if (hz < 0) hz = 0;
    if (hz > 50) hz = 50;
    g_idle_hz.store(hz);
    if (save) saveConfig();
}

}  // namespace flight
}  // namespace robot
