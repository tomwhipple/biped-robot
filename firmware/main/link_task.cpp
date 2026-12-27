// Core-0 tasks: the tethered command link and housekeeping.
//
// v1 carries the protocol over UART0 (the USB tether, and the 40-pin
// header's P_TX/P_RX, which the Pi uses: issue #395). That is the must-have
// path -- docs/control-channel.md specifies identical framing over UDP and
// UART0, so adding the WiFi socket later is a second producer into the same
// mailbox, not a second protocol. See firmware/README.md for the v2 seam.
#include "link_task.h"
#include "beacon.h"
#include "timesync.h"

#include <stdio.h>
#include <string.h>

#include <atomic>

#include "board.h"
#include "cli.h"
#include "flight_rec.h"
#include "leg_odom.h"
#include "pack_sense.h"
#include "wcli/wcli.h"
#include "wifi_cli.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "linkproto/framing.h"
#include "linkproto/leg_pose.h"
#include "linkproto/protocol.h"
#include "power_rail.h"
#include "shared.h"

namespace robot {
namespace {

// Bytes on ESP-IDF. 4096 since the link task assembles the tether
// commander's beacon (#395): a Telemetry, a 75 B frame and 17 joint angles
// on top of the CLI line it already held.
constexpr int kLinkStackWords = 4096;
constexpr int kHouseStackWords = 8192;   // bytes on ESP-IDF; 4096 left 1264 B free once the flight recorder encoded from here (10-30)
constexpr size_t kCliLineMax = linkproto::kMaxCliLine + 1;
constexpr int kCliQueueLen = 4;

StackType_t g_link_stack[kLinkStackWords];
StaticTask_t g_link_tcb;
StackType_t g_house_stack[kHouseStackWords];
StaticTask_t g_house_tcb;

// Static queue storage: no heap after init. One queue for both channels, so
// tether and Wi-Fi lines run one at a time, in arrival order, on one task.
enum class CliSrc : uint8_t { kTether = 0, kWifi = 1 };
struct CliLine {
    char text[kCliLineMax];
    CliSrc src;
    uint32_t seq;   // the Wi-Fi CLI command seq (wifi_cli.h); 0 for the tether
};
uint8_t g_cli_storage[kCliQueueLen * sizeof(CliLine)];
StaticQueue_t g_cli_qbuf;
QueueHandle_t g_cli_queue = nullptr;

uint8_t g_cmd_storage[sizeof(CommandMsg)];
StaticQueue_t g_cmd_qbuf;

linkproto::Demux g_demux;

// UART0's commander (linkproto::TetherCommander). The link task is the only
// writer of all of these; the housekeeping task reads g_tether_present to
// leave the classic beacon to it, `tether` reads the rest.
std::atomic<bool> g_tether_present{false};
std::atomic<uint8_t> g_tether_ask{0};   // bit 0 pose, 1 att, 2 pwr
std::atomic<uint32_t> g_tether_rx{0};
std::atomic<uint32_t> g_tether_bad{0};
std::atomic<uint32_t> g_tether_tx{0};
std::atomic<uint32_t> g_tether_tx_ext{0};

// The observation dump's one line buffer (obs_dump.h). File scope rather than
// on the housekeeping stack: 1.5 KB is most of a small task stack, and there
// is exactly one writer of this UART anyway.
char g_obs_line[kObsDumpLineMax];

// One driver write per text line, however many lines come at once (a `track
// steps` reply is up to 1.6 KB in one string). The UART driver holds its TX
// lock for the whole of one write and spins while its 512 B buffer is full. The
// link task's beacon waits for that lock: meanwhile it reads no command frame
// and no operator stop, and the writer spins at the link task's priority, above
// the IMU sampler. Line by line that lasts one line (~10 ms), not ~100 ms.
void uartSay(const char* s) {
    while (*s != '\0') {
        const char* nl = strchr(s, '\n');
        const size_t n = nl != nullptr ? static_cast<size_t>(nl - s) + 1 : strlen(s);
        uart_write_bytes(board::kHostUart, s, n);
        s += n;
    }
}

// The sink for a TETHER line's reply: the tether, and -- when the flight
// recorder is on -- one EVENT per printed line, so every verdict the CLI
// gives (refusals, readbacks) is in the recording with its timestamp, not
// only in whatever caught the serial port.
void tetherSay(const char* s) {
    uartSay(s);
    flight::outputText(s, flightrec::kChanTether);
}

// The housekeeping loop's own sink, for what it prints OUTSIDE any command
// line (balance ON/ARMED/ABORT/landed from poseTick, home readbacks, link
// arm/home edges): the tether and the recorder as above, and the Wi-Fi CLI
// client if one is listening -- these verdicts are robot state, whichever
// channel started the motion. A tether line's own reply is not copied to
// the Wi-Fi client (tetherSay), nor a Wi-Fi reply to the tether.
void houseSay(const char* s) {
    tetherSay(s);
    wcliAsyncOutput(s);
}

// The tether commander's beacon, when one is due (TetherCommander): the
// same assembly and the same request rule as the radio's (beacon.h), on a
// drift-free 10 Hz schedule of its own. Written from this task, not the
// housekeeping one, so a long CLI command cannot stall it -- a commander
// calls the link lost after 500 ms without a beacon. One uart_write_bytes
// per frame keeps its bytes contiguous on the wire (the driver holds its TX
// lock for the call), so a frame lands between two writes, never inside one;
// it can land between two pieces of one text line, so a reader finds frames
// by their magic and CRC, never by lines (pi/bipedd's serial transport).
void tetherBeacon(const linkproto::TetherCommander& cmdr, Beacon& beacon,
                  int64_t& next_us) {
    if (!cmdr.present()) return;
    const int64_t now_us = esp_timer_get_time();
    if (now_us < next_us) return;
    // Resync after a stall rather than bursting to catch up (wifi_link.cpp).
    if (now_us - next_us > 500 * 1000) next_us = now_us;
    next_us += 100 * 1000;
    const linkproto::TetherCommander::Ask a = cmdr.ask();
    uint8_t wire[linkproto::kTlmLenMax];
    bool joints = false;
    const size_t len =
        beacon.build(wire, Beacon::Ask{a.pose, a.att, a.pwr}, now_us, joints);
    if (uart_write_bytes(board::kHostUart, reinterpret_cast<const char*>(wire),
                         len) == static_cast<int>(len)) {
        g_tether_tx.fetch_add(1);
        if (joints) g_tether_tx_ext.fetch_add(1);
    }
    // The leg odometry's pose behind the beacon, a frame of its own (leg_odom.h, a build option).
    if constexpr (odom::kFitted) {
        if (odom::tether()) {
            uint8_t pose[linkproto::kLegPoseLen];
            uart_write_bytes(board::kHostUart, reinterpret_cast<const char*>(pose),
                             odom::linkFrame(pose, now_us));
        }
    }
}

void linkTask(void*) {
    uint8_t rx[64];
    linkproto::TetherCommander cmdr;
    Beacon beacon;
    int64_t next_tlm_us = 0;
    for (;;) {
        // 20 ms: the read returns at least that often, so the beacon below
        // keeps its 10 Hz whether or not bytes are coming in.
        const int n = uart_read_bytes(board::kHostUart, rx, sizeof rx,
                                      pdMS_TO_TICKS(20));
        for (int i = 0; i < n; ++i) {
            switch (g_demux.push(rx[i])) {
                case linkproto::Demux::Event::kFrame: {
                    linkproto::Command pkt{};
                    if (linkproto::decodeCommand(g_demux.frame(),
                                                 g_demux.frameLen(), pkt) !=
                        linkproto::Err::kOk) {
                        g_tether_bad.fetch_add(1);
                        break;    // CRC did its job; drop it silently
                    }
                    // Whoever sent it is the tether's commander from now on,
                    // with the blocks this frame asked for -- an operator
                    // stop included, as over WiFi (it hears the verdict).
                    cmdr.onFrame(pkt);
                    g_tether_ask.store(static_cast<uint8_t>(
                        (pkt.pose() ? 1u : 0u) | (pkt.att() ? 2u : 0u) |
                        (pkt.pwr() ? 4u : 0u)));
                    g_tether_present.store(true);
                    g_tether_rx.fetch_add(1);
                    // Out of band, as over WiFi (shared.h g_op_stops).
                    if (takeOperatorStop(pkt)) break;
                    CommandMsg msg;
                    msg.cmd = pkt;
                    msg.rx_ms =
                        static_cast<float>(esp_timer_get_time()) / 1000.0f;
                    // Latest wins: a stale command must never queue up behind
                    // a late tick (firmware-design section 4).
                    xQueueOverwrite(g_cmd_mailbox, &msg);
                    break;
                }
                case linkproto::Demux::Event::kLine: {
                    CliLine line;
                    strncpy(line.text, g_demux.line(), kCliLineMax - 1);
                    line.text[kCliLineMax - 1] = 0;
                    line.src = CliSrc::kTether;
                    line.seq = 0;
                    // Drop, do not block: the link path must never wait on the
                    // CLI consumer.
                    xQueueSend(g_cli_queue, &line, 0);
                    break;
                }
                case linkproto::Demux::Event::kOverflow:
                    uartSay("line too long\r\n");
                    break;
                case linkproto::Demux::Event::kNone:
                    break;
            }
        }
        tetherBeacon(cmdr, beacon, next_tlm_us);
    }
}

void houseTask(void*) {
    flight::bindHouseTask();
    cli::banner(&uartSay);
    TickType_t next_tlm = xTaskGetTickCount();
    uint32_t arm_edges_seen = g_link_arm_edges.load();
    uint32_t home_edges_seen = g_link_home_edges.load();
    // Observation dump state, owned by this loop alone.
    ObsDumpMode obs_started = ObsDumpMode::kOff;
    TickType_t next_obs = xTaskGetTickCount();
    uint32_t obs_seq_seen = 0;
    for (;;) {
        CliLine line;
        while (xQueueReceive(g_cli_queue, &line, 0) == pdTRUE) {
            if (line.src == CliSrc::kWifi) {
                // Authenticated by the wcli task; the bench-only gate, the
                // allowlist, the recorder event and the reply are there.
                wcliExecute(line.text, line.seq);
                continue;
            }
            // The recorder ships events over UDP in clear: never a secret.
            static char logged[kCliLineMax];   // housekeeping only
            wcli::redactForLog(line.text, logged, sizeof logged);
            flight::event(flightrec::Ev::kCmd, logged, flightrec::kChanTether);
            cli::execute(line.text, &tetherSay);
        }

        // Wireless arm/disarm (shared.h g_link_arm_*): consumed here, between
        // CLI lines, so the mode keeps one writer and a WiFi arm can never
        // land inside a bench-mode bus command. Same gate as `run`.
        const uint32_t edges = g_link_arm_edges.load();
        if (edges != arm_edges_seen) {
            arm_edges_seen = edges;
            flight::event(flightrec::Ev::kArmEdge, nullptr,
                          g_link_arm_level.load() ? 1 : 0);
            cli::linkMode(g_link_arm_level.load(), &houseSay);
        }

        // Wireless "reset the servos" (shared.h g_link_home_edges). Consumed
        // in the same place and for the same reason as the arm edge: this is
        // the only task allowed to drive the bus while benched. It benches
        // the loop itself, so it is honoured from ANY state -- benched,
        // fallen, or E-stopped, which is the entire point of the request.
        const uint32_t homes = g_link_home_edges.load();
        if (homes != home_edges_seen) {
            home_edges_seen = homes;
            flight::event(flightrec::Ev::kHomeEdge, nullptr);
            cli::linkHome(&houseSay);
        }
        // The home's readback, once its slew deadline has passed (typed
        // `home` and the wireless request both arm it). Stores the verdict
        // the beacon actually means: at the zeros, or not.
        if constexpr (rail::kFitted) cli::railTick(&houseSay);
        cli::fallTick(&houseSay);
        cli::servoRamTick(&houseSay);
        cli::benchVbatTick();
        // The INA219's pack voltage (pack_sense.h): 10 Hz, self-scheduled, bounded.
        packSenseTick();
        cli::flailTick(&houseSay);
        cli::homeVerify(&houseSay);
        cli::poseTick(&houseSay);
        // The flight recorder's bench half (flight_rec.h). What it spends on
        // the bus comes back out of this iteration's sleep below, so the
        // stream's tick phase -- and the bench balance loop riding on it --
        // is the same with the recorder on as off.
        const uint32_t rec_us = cli::recorderTick();

        // 10 Hz telemetry, back up the same tether the commands came down:
        // the CLASSIC beacon, for a tether with no commander on it.
        //
        // Without a commander the tether is what it always was: the 31 B
        // frame (kTlmLen) only, and only while the loop runs. It is 115200
        // baud shared with CLI text and the 5 Hz obs dump, and a console on
        // the USB port asked for nothing. Once a command frame has come in on
        // UART0, its sender is the tether's commander and the link task
        // beacons it instead, in every mode, with the blocks it asked for
        // (tetherBeacon above, linkproto::TetherCommander, issue #395); this
        // one then stays quiet, so the tether never carries two beacons.
        if (xTaskGetTickCount() >= next_tlm) {
            next_tlm += pdMS_TO_TICKS(100);
            if (linkproto::TetherCommander::classicBeacon(
                    g_tether_present.load(),
                    g_mode_request.load() == Mode::kRun)) {
                linkproto::Telemetry t{};
                t.seq_echo = g_telemetry.seq_echo.load();
                t.state = static_cast<linkproto::LinkState>(
                    g_telemetry.state.load());
                t.vbat_v = g_telemetry.vbat_mv.load() / 1000.0f;
                t.up_z = g_telemetry.up_z.load();
                t.vx_est = g_telemetry.vx_est.load();
                t.wz_est = g_telemetry.wz_est.load();
                // Bit b = bus joint b (servo kBusServoId[b]), all 17 of them.
                t.servo_err = g_telemetry.servo_err.load();
                t.loop_late_pct = g_telemetry.loop_late_pct.load();
                t.t_us = timeNowUs();   // 0 until SNTP answers (timesync.h)
                uint8_t wire[linkproto::kTlmLen];
                linkproto::encodeTelemetry(wire, t);
                uart_write_bytes(board::kHostUart,
                                 reinterpret_cast<const char*>(wire),
                                 linkproto::kTlmLen);
            }
        }

        // -- observation dump (obs_dump.h) ---------------------------------
        //
        // Text records on the same tether as the binary telemetry above, but
        // never interleaved WITHIN a line: both are written from this one
        // task, so a record reaches the host whole and a host tool can find
        // it by its "OBS," tag in otherwise mixed console output.
        const ObsDumpMode dump = g_obs_dump.mode();
        if (dump == ObsDumpMode::kOff) {
            obs_started = ObsDumpMode::kOff;
        } else if (g_mode_request.load() != Mode::kRun) {
            // The loop went back to bench under us -- it stopped assembling
            // observations, so the dump would go quiet with no explanation.
            // Say so and turn it off; the mode's only writer is this task.
            g_obs_dump.setMode(ObsDumpMode::kOff);
            obs_started = ObsDumpMode::kOff;
            uartSay("obsdump: off -- the loop is benched, no observations\r\n");
        } else {
            if (obs_started == ObsDumpMode::kOff) {
                // First line of every capture: the column names, straight
                // from the generated obs spec.
                if (formatObsHeader(g_obs_line, sizeof g_obs_line)) {
                    uartSay(g_obs_line);
                }
                obs_seq_seen = 0;
                next_obs = xTaskGetTickCount();
                obs_started = dump;
            }
            if (xTaskGetTickCount() >= next_obs) {
                // Rearmed from NOW, not by adding a period: a diagnostic that
                // fell behind must not then burst to catch up on a tether it
                // already half fills.
                next_obs = xTaskGetTickCount() +
                           pdMS_TO_TICKS(kObsDumpPeriodMs);
                ObsRecord rec;
                uint32_t seq = 0;
                // seq unchanged == the loop published nothing since the last
                // record: silence is the honest report, not a repeat.
                if (g_obs_dump.read(rec, seq) && seq != obs_seq_seen) {
                    obs_seq_seen = seq;
                    if (formatObsRecord(rec, g_obs_line, sizeof g_obs_line)) {
                        uartSay(g_obs_line);
                    }
                    if (dump == ObsDumpMode::kOnce) {
                        g_obs_dump.setMode(ObsDumpMode::kOff);
                        obs_started = ObsDumpMode::kOff;
                    }
                }
            }
        }
        // Async output printed this iteration becomes sendable to the
        // Wi-Fi CLI client now, not when a chunk fills.
        wcliHouseTick();
        const TickType_t sleep = pdMS_TO_TICKS(10);
        const TickType_t give_back = pdMS_TO_TICKS(rec_us / 1000u);
        vTaskDelay(give_back < sleep ? sleep - give_back : 1);
    }
}

}  // namespace

void tetherGetStatus(TetherStatus& out) {
    out.commander = g_tether_present.load();
    const uint8_t ask = g_tether_ask.load();
    out.pose = (ask & 1u) != 0;
    out.att = (ask & 2u) != 0;
    out.pwr = (ask & 4u) != 0;
    out.rx_frames = g_tether_rx.load();
    out.rx_bad = g_tether_bad.load();
    out.tx_tlm = g_tether_tx.load();
    out.tx_tlm_ext = g_tether_tx_ext.load();
}

bool submitWifiCliLine(const char* text, uint32_t seq) {
    if (g_cli_queue == nullptr) return false;
    CliLine line;
    strncpy(line.text, text, kCliLineMax - 1);
    line.text[kCliLineMax - 1] = 0;
    line.src = CliSrc::kWifi;
    line.seq = seq;
    return xQueueSend(g_cli_queue, &line, 0) == pdTRUE;
}

void startLinkTask() {
    g_cmd_mailbox = xQueueCreateStatic(1, sizeof(CommandMsg), g_cmd_storage,
                                       &g_cmd_qbuf);
    g_cli_queue = xQueueCreateStatic(kCliQueueLen, sizeof(CliLine),
                                     g_cli_storage, &g_cli_qbuf);
    xTaskCreateStaticPinnedToCore(linkTask, "link", kLinkStackWords, nullptr,
                                  5, g_link_stack, &g_link_tcb, 0);
}

void startHousekeepingTask() {
    xTaskCreateStaticPinnedToCore(houseTask, "housekeeping", kHouseStackWords,
                                  nullptr, 2, g_house_stack, &g_house_tcb, 0);
}

}  // namespace robot
