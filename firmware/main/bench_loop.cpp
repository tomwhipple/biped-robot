// The bench loop's own task. See bench_loop.h for the ownership rules and
// components/benchloop for the pure half.
#include "bench_loop.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <atomic>
#include <new>

#include "benchloop/benchloop.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "flight_rec.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "pack_sense.h"
#include "power_rail.h"

namespace robot {
namespace bench {
namespace {

constexpr const char* kTag = "benchloop";

// Core 1, below ctrl (configMAX_PRIORITIES - 2); the `stream` identification
// task runs at 3 too, since it also waits on the bench lock.
// Core 1 because core 0 carries the Wi-Fi driver (23) and lwIP (18), the link
// tasks (5), the IMU sampler (4) and the recorder's sender (3), all of which
// can preempt anything below them there; on core 1 only ctrl can, and ctrl
// does nothing but service its watchdog while benched -- which is the only
// time this loop drives the bus. 3, not higher: while this task waits for the
// lock, the holder (housekeeping, 2) inherits its priority, and 3 keeps that
// boost under the IMU sampler and the link tasks on core 0.
constexpr UBaseType_t kPriority = 3;
constexpr BaseType_t kCore = 1;
// Bytes (ESP-IDF). The compiler's call graph (-fcallgraph-info=su, the record)
// puts this task's deepest path in our code at ~1.1 KB of frames (flailTick ->
// homeAll -> startSmooth -> a bus read, or poseTick -> say() -> the loop's sink
// -> flight::outputText -> event); add newlib's vsnprintf (~1.5 KB with %f) and
// the UART driver, ~3 KB. 8 KB is what housekeeping had for the same calls
// plus the CLI, a margin for what the graph cannot see; `stat` reports what
// is left on the robot.
constexpr uint32_t kStackBytes = 8192;
// The housekeeping loop's sleep, unchanged: work, then 10 ms less what the
// recorder spent on the bus (flight_rec.h TIMING). poseTick evaluates every
// 20 ms of that, so the stream's rate is what it was.
constexpr TickType_t kSleep = pdMS_TO_TICKS(10);
// A lock wait longer than this is counted (`stat`): half a stream period.
constexpr uint32_t kSlowWaitUs = 5000;

// More than the longest reply the gate allows while playing: `track steps`,
// the per-step poll, formats up to 16 TS lines into one 1632 B buffer (cli.cpp)
// and hands it over in one write; `stat` is ~1 KB.
constexpr size_t kHeldBytes = 2048;
constexpr size_t kTextBytes = 2048;   // ~10 TS lines, while housekeeping is busy
using TextRing = benchloop::TextRing<kTextBytes>;

StaticSemaphore_t g_mu_buf;
SemaphoreHandle_t g_mu = nullptr;

StaticTask_t* g_tcb = nullptr;        // heap, internal RAM (as FreeRTOS needs)
StackType_t* g_stack = nullptr;       // heap, kStackBytes
TaskHandle_t g_task = nullptr;

// Housekeeping only.
benchloop::HeldReply g_held;
uint32_t g_dropped_said = 0;
// Producer: the loop. Consumer: housekeeping.
TextRing* g_text = nullptr;           // heap

// Written by the loop, read by `stat` (housekeeping).
benchloop::MaxGauge g_period_max;
benchloop::MaxGauge g_wait_max;
std::atomic<uint32_t> g_iterations{0};
std::atomic<uint32_t> g_slow_waits{0};

// benchloop::runHeld's Lock: the one mutex (static: there is one lock).
struct BenchLock {
    static void take() { xSemaphoreTake(g_mu, portMAX_DELAY); }
    static void give() { xSemaphoreGive(g_mu); }
};
BenchLock g_lock;

// A CLI line's sink while it runs under the lock: held while the loop plays
// or bench motion is pending (cli::benchHoldsReplies: a pose/track/trace, a
// home's take-up and readback, a flail/stop hold, a latched fall's pick-up,
// or an armed loop). It reads cli.cpp's state, which is safe here because
// this runs inside the line, with the lock held.
void heldSay(const char* s) { g_held.write(s, cli::benchHoldsReplies()); }

// cli::benchHoldsReplies() as of the loop's last iteration, for code outside
// the lock (wifi_cli.cpp's allowlist refusal). Written by the loop only.
std::atomic<bool> g_busy{false};

// The loop's own sink: the flight recorder now (the loop's ring, its own
// timestamp), the tether and the Wi-Fi client from housekeeping. The channel
// is the tether's, as when this text went through housekeeping's houseSay.
void loopSay(const char* s) {
    flight::outputText(s, flightrec::kChanTether);
    g_text->push(s);
}

void benchTask(void*) {
    flight::bindBenchTask();
    int64_t last = esp_timer_get_time();
    for (;;) {
        const int64_t t0 = esp_timer_get_time();
        xSemaphoreTake(g_mu, portMAX_DELAY);
        const int64_t t1 = esp_timer_get_time();
        // The order housekeeping ran them in, after its CLI lines and link
        // edges (link_task.cpp until 2026-11-29).
        if constexpr (rail::kFitted) cli::railTick(&loopSay);
        cli::fallTick(&loopSay);
        cli::servoRamTick(&loopSay);
        cli::benchVbatTick();
        // The INA219's pack voltage (pack_sense.h): 10 Hz, self-scheduled, bounded.
        packSenseTick();
        cli::flailTick(&loopSay);
        cli::homeVerify(&loopSay);
        cli::poseTick(&loopSay);
        // The flight recorder's bench half (flight_rec.h). What it spends on
        // the bus comes back out of this iteration's sleep below, so the
        // stream's tick phase -- and the bench balance loop riding on it --
        // is the same with the recorder on as off.
        const uint32_t rec_us = cli::recorderTick();
        g_busy.store(cli::benchHoldsReplies(), std::memory_order_relaxed);
        xSemaphoreGive(g_mu);

        const uint32_t wait = static_cast<uint32_t>(t1 - t0);
        g_wait_max.note(wait);
        if (wait > kSlowWaitUs) g_slow_waits.fetch_add(1, std::memory_order_relaxed);
        g_period_max.note(static_cast<uint32_t>(t0 - last));
        last = t0;
        g_iterations.fetch_add(1, std::memory_order_relaxed);

        const TickType_t give_back = pdMS_TO_TICKS(rec_us / 1000u);
        vTaskDelay(give_back < kSleep ? kSleep - give_back : 1);
    }
}

void* internal(size_t n) {
    return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

}  // namespace

void init() {
    g_mu = xSemaphoreCreateMutexStatic(&g_mu_buf);
    g_stack = static_cast<StackType_t*>(internal(kStackBytes));
    g_tcb = static_cast<StaticTask_t*>(internal(sizeof(StaticTask_t)));
    void* text = internal(sizeof(TextRing));
    char* held = static_cast<char*>(internal(kHeldBytes));
    if (g_mu == nullptr || g_stack == nullptr || g_tcb == nullptr || text == nullptr || held == nullptr) {
        ESP_LOGE(kTag, "no heap for the bench loop (%u B): stopping",
                 static_cast<unsigned>(kStackBytes + sizeof(StaticTask_t) + sizeof(TextRing) + kHeldBytes));
        abort();
    }
    g_text = new (text) TextRing();
    g_held.attach(held, kHeldBytes);
}

void startTask() {
    g_task = xTaskCreateStaticPinnedToCore(benchTask, "benchloop", kStackBytes, nullptr,
                                           kPriority, g_stack, g_tcb, kCore);
}

bool runLine(const char* line, cli::Sink out, bool remote, cli::Sink out_nowait) {
    return benchloop::runHeld(g_lock, g_held, out, out_nowait,
                              [&] { cli::execute(line, &heldSay, remote); });
}

void runLinkMode(bool run, cli::Sink out) {
    benchloop::runHeld(g_lock, g_held, out, nullptr, [&] { cli::linkMode(run, &heldSay); });
}

void runLinkHome(cli::Sink out) {
    benchloop::runHeld(g_lock, g_held, out, nullptr, [&] { cli::linkHome(&heldSay); });
}

bool busy() { return g_busy.load(std::memory_order_relaxed); }

void drainOutput(cli::Sink out) {
    static char line[256];   // housekeeping only
    while (g_text->pop(line, sizeof line) > 0) out(line);
    const uint32_t dropped = g_text->dropped();
    if (dropped != g_dropped_said) {
        char msg[96];
        snprintf(msg, sizeof msg, "benchloop: %lu line(s) of loop output dropped (the CLI task was busy)\r\n",
                 static_cast<unsigned long>(dropped - g_dropped_said));
        g_dropped_said = dropped;
        out(msg);
    }
}

void lock() { BenchLock::take(); }
void unlock() { BenchLock::give(); }

void takeStats(Stats& out) {
    out.iterations = g_iterations.load(std::memory_order_relaxed);
    out.period_max_us = g_period_max.take();
    out.wait_max_us = g_wait_max.take();
    out.waits_over_5ms = g_slow_waits.load(std::memory_order_relaxed);
    out.held_writes = g_held.heldWrites();
    out.sent_locked = g_held.sentLocked();
    out.text_dropped = g_text != nullptr ? g_text->dropped() : 0;
    out.stack_free_bytes = g_task != nullptr ? static_cast<uint32_t>(uxTaskGetStackHighWaterMark(g_task)) : 0;
}

}  // namespace bench
}  // namespace robot
