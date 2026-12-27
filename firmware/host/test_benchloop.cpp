// The bench loop's own task (#297): the reply hold, the loop's text ring, and
// the reason for both -- with two threads standing in for the housekeeping
// task (CLI lines) and the bench-loop task (cli::poseTick and the other
// ticks), a reply that waits 400 ms on its sink (a full Wi-Fi client window,
// wifiSay's wait) must not hold the bench lock while it waits.
//
// components/benchloop/include/benchloop/benchloop.h is the code under test;
// main/bench_loop.cpp composes it the same way (runHeld around cli::execute,
// HeldReply::write as the line's sink, TextRing for the loop's own prints).
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "benchloop/benchloop.h"
#include "benchloop/paced_tx.h"
#include "test_util.h"

namespace {

using Clock = std::chrono::steady_clock;

// -- a sink that remembers every call ------------------------------------------
std::vector<std::string> g_calls;
void recordSink(const char* s) { g_calls.emplace_back(s); }

void testHeldReplyPassesThroughWhileIdle() {
    char buf[64];
    benchloop::HeldReply h;
    h.attach(buf, sizeof buf);
    g_calls.clear();
    h.begin(&recordSink);
    h.write("scanning ...\r\n", false);
    CHECK_EQ(g_calls.size(), 1);                 // live, as before the change: progress shows
    h.write("found 12\r\n", false);
    CHECK_EQ(g_calls.size(), 2);
    h.end();
    CHECK_EQ(g_calls.size(), 2);                 // nothing was held
    CHECK_EQ(h.heldWrites(), 0);
    CHECK_EQ(h.sentLocked(), 0);
}

void testHeldReplyHoldsWhilePlayingAndSendsInOrder() {
    char buf[64];
    benchloop::HeldReply h;
    h.attach(buf, sizeof buf);
    g_calls.clear();
    h.begin(&recordSink);
    h.write("a\r\n", true);
    h.write("b\r\n", true);
    CHECK_EQ(g_calls.size(), 0);                 // nothing goes out under the lock
    CHECK_EQ(h.pending(), 6);
    h.end();
    CHECK_EQ(g_calls.size(), 1);                 // one send, after the lock
    CHECK(g_calls[0] == "a\r\nb\r\n");
    CHECK_EQ(h.heldWrites(), 2);
    CHECK_EQ(h.sentLocked(), 0);
    CHECK(!h.inLine());

    // the loop stops mid-line (e.g. the command ended the track): the held
    // text goes first, then the live write -- the order printed
    g_calls.clear();
    h.begin(&recordSink);
    h.write("held\r\n", true);
    h.write("live\r\n", false);
    CHECK_EQ(g_calls.size(), 2);
    CHECK(g_calls[0] == "held\r\n");
    CHECK(g_calls[1] == "live\r\n");
    h.end();
    CHECK_EQ(g_calls.size(), 2);
}

void testHeldReplyOverflowIsSentAndCounted() {
    char buf[16];
    benchloop::HeldReply h;
    h.attach(buf, sizeof buf);
    g_calls.clear();
    h.begin(&recordSink);
    h.write("0123456789\r\n", true);             // 12 + NUL fits in 16
    CHECK_EQ(g_calls.size(), 0);
    h.write("abcd\r\n", true);                   // 12 + 6 + NUL does not: the first goes now
    CHECK_EQ(g_calls.size(), 1);
    CHECK(g_calls[0] == "0123456789\r\n");
    CHECK_EQ(h.sentLocked(), 1);
    h.write("this line is longer than the buffer\r\n", true);   // flushes "abcd", then goes as is
    CHECK_EQ(g_calls.size(), 3);
    CHECK(g_calls[1] == "abcd\r\n");
    CHECK(g_calls[2] == "this line is longer than the buffer\r\n");
    CHECK_EQ(h.sentLocked(), 2);
    h.end();
    CHECK_EQ(g_calls.size(), 3);
    // nothing is lost and nothing is reordered: the concatenation is what was printed
    std::string all;
    for (const auto& c : g_calls) all += c;
    CHECK(all == "0123456789\r\nabcd\r\nthis line is longer than the buffer\r\n");
}

void testHeldReplyOutsideALineDrops() {
    char buf[16];
    benchloop::HeldReply h;
    h.attach(buf, sizeof buf);
    g_calls.clear();
    h.write("stray\r\n", true);
    h.write("stray\r\n", false);
    CHECK_EQ(g_calls.size(), 0);
    h.end();
    CHECK_EQ(g_calls.size(), 0);
    // an empty write while holding is nothing
    h.begin(&recordSink);
    h.write("", true);
    h.end();
    CHECK_EQ(g_calls.size(), 0);
}

// -- TextRing -------------------------------------------------------------------
void testTextRingOrderWrapAndDrops() {
    benchloop::TextRing<32> r;
    char out[64];
    CHECK(r.empty());
    CHECK_EQ(r.pop(out, sizeof out), 0);
    CHECK(r.push("pose: done\r\n"));             // 12 + NUL = 13
    CHECK(r.push("TS L 1\r\n"));                 // 8 + NUL = 9 -> 22 of 32
    CHECK(!r.push("balance ABORT\r\n"));         // 16 more: no room, dropped whole
    CHECK_EQ(r.dropped(), 1);
    CHECK_EQ(r.pop(out, sizeof out), 12);
    CHECK(!strcmp(out, "pose: done\r\n"));
    CHECK(r.push("balance ABORT\r\n"));          // wraps around the end of the buffer
    CHECK_EQ(r.pop(out, sizeof out), 8);
    CHECK(!strcmp(out, "TS L 1\r\n"));
    CHECK_EQ(r.pop(out, sizeof out), 15);
    CHECK(!strcmp(out, "balance ABORT\r\n"));
    CHECK(r.empty());
    CHECK(r.push(""));                           // an empty string is not stored, not a drop
    CHECK(r.empty());
    CHECK_EQ(r.dropped(), 1);
    // longer than the whole ring: dropped, the ring untouched
    CHECK(!r.push("0123456789012345678901234567890123456789"));
    CHECK_EQ(r.dropped(), 2);
    CHECK(r.empty());
    // a small out buffer cuts the string, but the whole string is consumed
    CHECK(r.push("abcdefgh"));
    CHECK(r.push("next"));
    char tiny[4];
    CHECK_EQ(r.pop(tiny, sizeof tiny), 8);
    CHECK(!strcmp(tiny, "abc"));
    CHECK_EQ(r.pop(out, sizeof out), 4);
    CHECK(!strcmp(out, "next"));
}

// One producer thread (the loop) and one consumer thread (housekeeping),
// many wraps: every string arrives once, whole, in order, or is counted dropped.
void testTextRingTwoThreads() {
    static benchloop::TextRing<256> r;
    constexpr int kN = 20000;
    std::atomic<bool> done{false};
    std::thread prod([&] {
        char s[48];
        for (int i = 0; i < kN; ++i) {
            snprintf(s, sizeof s, "line %d of the loop %s\r\n", i, (i % 3) ? "x" : "xxxxxxxxxx");
            r.push(s);                           // never waits: a full ring drops
            if ((i & 255) == 0) std::this_thread::yield();
        }
        done.store(true);
    });
    int got = 0, last = -1, bad = 0;
    char out[64];
    for (;;) {
        const size_t n = r.pop(out, sizeof out);
        if (n == 0) {
            if (done.load() && r.empty()) break;
            std::this_thread::yield();
            continue;
        }
        int i = -1;
        char tail[16] = {};
        if (sscanf(out, "line %d of the loop %15s", &i, tail) != 2) ++bad;
        if (i <= last) ++bad;                    // order
        const char* want = (i % 3) ? "x" : "xxxxxxxxxx";
        if (strcmp(tail, want) != 0) ++bad;      // whole, not torn
        last = i;
        ++got;
    }
    prod.join();
    CHECK_EQ(bad, 0);
    CHECK_EQ(static_cast<uint32_t>(got) + r.dropped(), static_cast<uint32_t>(kN));
    CHECK(got > 0);
}

// -- the reason: a slow reply must not stall the loop ---------------------------------
//
// The bench lock as the firmware uses it, plus how long the loop waited for it.
struct TestLock {
    std::mutex mu;
    void take() { mu.lock(); }
    void give() { mu.unlock(); }
};

TestLock g_lock;
benchloop::HeldReply g_held;
std::atomic<bool> g_playing{true};
std::atomic<int> g_sink_calls{0};
std::atomic<int> g_sink_ms{400};

// The line's channel sink: a client whose window is full (wifiSay waits).
void slowSink(const char*) {
    ++g_sink_calls;
    std::this_thread::sleep_for(std::chrono::milliseconds(g_sink_ms.load()));
}
// The line's sink as main/bench_loop.cpp makes it: through the hold, which
// asks the loop's state (cli::benchLoopPlaying) under the lock.
void heldSay(const char* s) { g_held.write(s, g_playing.load()); }
// The same line WITHOUT the hold: the reply goes out under the lock, as it did
// while the loop and the CLI shared one task.
void directSay(const char* s) { slowSink(s); }

// Runs the "loop" on its own thread at a 10 ms period, every iteration under
// the lock, while the "CLI" runs `lines` lines whose replies each wait
// g_sink_ms. Returns the longest time the loop waited for the lock, ms.
double longestLockWait(bool hold, int lines) {
    std::atomic<bool> stop{false};
    std::atomic<long long> worst_us{0};
    std::atomic<int> iterations{0};
    std::thread loop([&] {
        while (!stop.load()) {
            const auto t0 = Clock::now();
            g_lock.take();
            const auto t1 = Clock::now();
            ++iterations;          // the tick: poseTick and friends
            g_lock.give();
            const long long w = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
            if (w > worst_us.load()) worst_us.store(w);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
    char buf[256];
    g_held.attach(buf, sizeof buf);
    for (int i = 0; i < lines; ++i) {
        benchloop::runHeld(g_lock, g_held, &slowSink, nullptr, [&] {
            // a command the gate allows while a track plays: RAM work, one reply line
            (hold ? heldSay : directSay)("track: playing, 12 frames queued\r\n");
        });
    }
    // let the loop run a few more iterations after the last line
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    stop.store(true);
    loop.join();
    CHECK(iterations.load() > 0);
    return static_cast<double>(worst_us.load()) / 1000.0;
}

void testASlowReplyDoesNotStallTheLoop() {
    g_sink_ms.store(400);
    g_playing.store(true);
    g_sink_calls.store(0);
    // The control: the reply sent under the lock stalls the loop for the
    // whole wait -- the 2026-11-25 stall's shape, with wifiSay's wait.
    const double direct = longestLockWait(false, 2);
    CHECK(direct >= 350.0);
    CHECK_EQ(g_sink_calls.load(), 2);
    // The change: held under the lock, sent after it. The loop waits only for
    // the command's own work (here: microseconds). 150 ms is generous for a
    // loaded machine running the other gates; the control is 400.
    g_sink_calls.store(0);
    const double held = longestLockWait(true, 2);
    CHECK(held < 150.0);
    CHECK_EQ(g_sink_calls.load(), 2);            // every reply still sent, once
    printf("  slow reply (400 ms): loop's longest lock wait %.1f ms held vs %.1f ms sent under the lock\n",
           held, direct);
    // Idle loop: the reply passes straight through, under the lock, as before
    // (nothing plays, so nothing is stalled; progress of a long command shows).
    g_playing.store(false);
    g_sink_ms.store(200);
    g_sink_calls.store(0);
    const double idle = longestLockWait(true, 1);
    CHECK(idle >= 50.0);
    CHECK_EQ(g_sink_calls.load(), 1);
    g_playing.store(true);
}

// -- the no-wait sink (#297 review) ----------------------------------------------
std::vector<std::string> g_quick;
void quickSink(const char* s) { g_quick.emplace_back(s); }

void testHeldLineGoesTheNoWaitWay() {
    char buf[16];
    benchloop::HeldReply h;
    h.attach(buf, sizeof buf);
    g_calls.clear();
    g_quick.clear();
    // idle line: the real sink, live; not a held line
    h.begin(&recordSink, &quickSink);
    h.write("live\r\n", false);
    h.end();
    CHECK_EQ(g_calls.size(), 1);
    CHECK_EQ(g_quick.size(), 0);
    CHECK(!h.heldThisLine());
    // held line: everything through the no-wait sink, overflow included
    h.begin(&recordSink, &quickSink);
    h.write("0123456789\r\n", true);
    h.write("abcd\r\n", true);              // overflow: the first goes now, no-wait
    h.write("a line longer than sixteen\r\n", true);
    h.end();
    CHECK(h.heldThisLine());
    CHECK_EQ(g_calls.size(), 1);             // only the idle line's
    std::string all;
    for (const auto& c : g_quick) all += c;
    CHECK(all == "0123456789\r\nabcd\r\na line longer than sixteen\r\n");
    // no no-wait sink (the tether): a held line still reaches the real one
    g_calls.clear();
    h.begin(&recordSink, nullptr);
    h.write("x\r\n", true);
    h.end();
    CHECK_EQ(g_calls.size(), 1);
    CHECK(h.heldThisLine());
}

// A Wi-Fi line runs while the loop is busy and its client has stopped ACKing
// (wifiSay would wait 2 s); a tether `track stop` arrives right behind it on
// the same task. With the no-wait sink the stop runs at once.
std::atomic<int> g_slow_hits{0};
void stalledWifi(const char*) {
    ++g_slow_hits;
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
}
void laggingWifi(const char*) {}             // overwrite, never wait
void tetherSink(const char*) {}

double stopDelayMs(bool use_nowait) {
    char buf[256];
    benchloop::HeldReply h;
    h.attach(buf, sizeof buf);
    TestLock lk;
    const auto t0 = Clock::now();
    const bool held = benchloop::runHeld(lk, h, &stalledWifi, use_nowait ? &laggingWifi : nullptr, [&] {
        h.write("track: playing, 12 frames queued\r\n", true);
    });
    CHECK(held);
    double stop_ms = -1;
    benchloop::runHeld(lk, h, &tetherSink, nullptr, [&] {
        stop_ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();   // `track stop` runs
    });
    return stop_ms;
}

void testATetherStopIsNotQueuedBehindAStalledWifiClient() {
    g_slow_hits.store(0);
    const double blocked = stopDelayMs(false);
    CHECK(blocked >= 350.0);                 // the control: the stop waited on the client
    CHECK_EQ(g_slow_hits.load(), 1);
    g_slow_hits.store(0);
    const double quick = stopDelayMs(true);
    CHECK(quick < 150.0);
    CHECK_EQ(g_slow_hits.load(), 0);         // the stalled sink was never called
    printf("  tether stop behind a stalled Wi-Fi reply: runs after %.1f ms (no-wait) vs %.1f ms\n", quick, blocked);
}

// -- PacedTx -------------------------------------------------------------------
// The UART driver's TX ring as ESP-IDF 5.4.4 has it on the ESP32: 512 B, no-split,
// 4 B alignment, 8 B item headers (esp_ringbuf/ringbuf.c), each write a 12 B
// descriptor and then its data (uart.c uart_tx_all). Offsets only, no bytes.
struct TxRing {
    static constexpr size_t kSize = 512, kHdr = 8, kMaxItem = kSize / 2 - kHdr, kDesc = 12;
    size_t acq = 0, fre = 0;   // the next byte to fill; the end of the free space
    bool full = false;

    static size_t align(size_t n) { return (n + 3) & ~static_cast<size_t>(3); }
    static size_t usable(size_t seg) {
        return seg <= kHdr ? 0 : std::min((seg - kHdr) & ~static_cast<size_t>(3), kMaxItem);
    }
    // xRingbufferGetCurFreeSize: the largest item that fits now
    size_t curFree() const {
        if (full) return 0;
        return usable(acq < fre ? fre - acq : std::max(kSize - acq, fre));
    }
    bool put(size_t n) {
        const size_t t = align(n) + kHdr;
        if (full) return false;
        if (acq < fre && t > fre - acq) return false;
        if (acq > fre && t > kSize - acq && t > fre) return false;
        if (t > kSize - acq) acq = 0;        // a dummy item to the end: that space is lost
        acq += t;
        if (kSize - acq < kHdr) acq = 0;
        full = acq == fre;
        return true;
    }
    // uart_tx_all; false = it would have waited, holding the TX lock
    bool write(size_t n) {
        if (!put(kDesc)) return false;
        while (n > 0) {
            const size_t k = std::min(n, curFree());
            if (k == 0 || !put(k)) return false;
            n -= k;
        }
        return true;
    }
    // uart_get_tx_buffer_free_size
    size_t reported() const {
        if (curFree() == 0) return 0;
        const size_t tail = (2 * (kMaxItem + kHdr - 3)) & ~static_cast<size_t>(3);
        size_t tot = 0;
        if (acq == fre) {
            tot = kSize - kHdr;
        } else if (acq < fre) {
            tot = usable(fre - acq);
        } else {
            tot = (tail > acq ? usable(tail - acq) : 0) + usable(fre);
        }
        const size_t cost = kHdr + kDesc;
        return tot > cost ? tot - cost : 0;
    }
};

void testPacedRoomMeansNoWaitInEveryRingState() {
    constexpr size_t kBeacon = 75;           // linkproto::kTlmLenMax (link_task.cpp asserts it)
    int states = 0, passed = 0, waits = 0;
    for (size_t a = 0; a + TxRing::kHdr <= TxRing::kSize; a += 4) {
        for (size_t f = 0; f < TxRing::kSize; f += 4) {
            for (int full = 0; full <= (a == f ? 1 : 0); ++full) {
                TxRing r;
                r.acq = a;
                r.fre = f;
                r.full = full != 0;
                ++states;
                if (r.reported() < benchloop::kTxRoom) continue;
                ++passed;
                for (size_t n = 1; n <= benchloop::kTxPiece; ++n) {
                    TxRing w = r;
                    if (!w.write(n) || !w.write(kBeacon)) ++waits;
                }
            }
        }
    }
    CHECK_EQ(waits, 0);
    CHECK(states > 16000 && passed > 1000);
    // An empty ring passes wherever its pointers stand: the wait always ends.
    for (size_t a = 0; a + TxRing::kHdr <= TxRing::kSize; a += 4) {
        TxRing r;
        r.acq = r.fre = a;
        CHECK(r.reported() >= benchloop::kTxRoom);
    }
    // Why the reported size itself is no measure: empty, it can be twice what goes in.
    TxRing mid;
    mid.acq = mid.fre = 248;
    CHECK_EQ(mid.reported(), 484);
    TxRing w = mid;
    CHECK(w.write(240));
    w = mid;
    CHECK(!w.write(241));
}

// A port with `room` as set; every write is kept.
struct FakeUart {
    size_t room = 0;
    int sleeps = 0;
    int room_after = -1;                     // room comes back after this many sleeps
    std::vector<std::string> writes;
};
FakeUart g_uart;
struct FakePort {
    static size_t room() { return g_uart.room; }
    static void write(const char* s, size_t n) { g_uart.writes.emplace_back(s, n); }
    static void sleepMs() {
        ++g_uart.sleeps;
        if (g_uart.room_after >= 0 && g_uart.sleeps >= g_uart.room_after) g_uart.room = benchloop::kTxRoom;
    }
};

// The second frame behind the beacon (link_task.cpp tetherBeacon): at kTxRoomFrame2 it never waits, nor does a
// text piece after it, and an empty ring has that room left after a beacon.
void testSecondFrameNeverWaitsInAnyRingState() {
    constexpr size_t kBeacon = 75, kFrame2 = 32;
    int sent = 0, waits = 0, unguarded = 0;
    for (size_t a = 0; a + TxRing::kHdr <= TxRing::kSize; a += 4) {
        for (size_t f = 0; f < TxRing::kSize; f += 4) {
            TxRing r;
            r.acq = a;
            r.fre = f;
            for (size_t n = 1; n <= benchloop::kTxPiece; ++n) {
                TxRing w = r;
                const bool fits = w.write(kFrame2) && w.write(n);
                if (r.reported() < benchloop::kTxRoomFrame2) {
                    unguarded += fits ? 0 : 1;
                    continue;
                }
                ++sent;
                waits += fits ? 0 : 1;
            }
        }
        TxRing empty;
        empty.acq = empty.fre = a;
        CHECK(empty.write(kBeacon));
        CHECK(empty.reported() >= benchloop::kTxRoomFrame2);
    }
    CHECK_EQ(waits, 0);
    CHECK(sent > 0 && unguarded > 0);   // the guard is needed: with less room there are states that wait
}

void testPacedPieces() {
    g_uart = FakeUart{};
    g_uart.room = benchloop::kTxRoom;
    benchloop::PacedTx<FakePort> tx;
    const std::string exact(benchloop::kTxPiece - 1, 'e');
    const std::string text = "ab\r\n\r\n" + exact + "\n" + std::string(1500, 'o') + "\r\nend";
    tx.say(text.c_str());
    std::string all;
    for (const std::string& w : g_uart.writes) {
        CHECK(!w.empty() && w.size() <= benchloop::kTxPiece);
        const size_t nl = w.find('\n');
        CHECK(nl == std::string::npos || nl + 1 == w.size());
        all += w;
    }
    CHECK(all == text);                      // nothing lost, nothing reordered
    CHECK(g_uart.writes[0] == "ab\r\n" && g_uart.writes[1] == "\r\n" && g_uart.writes[2] == exact + "\n");
    CHECK_EQ(g_uart.sleeps, 0);
    const size_t n = g_uart.writes.size();
    tx.say("");
    CHECK_EQ(g_uart.writes.size(), n);
}

void testPacedWaitsForRoomAndGivesUpOnAStuckUart() {
    g_uart = FakeUart{};
    g_uart.room = benchloop::kTxRoom - 1;
    g_uart.room_after = 30;
    benchloop::PacedTx<FakePort> tx;
    tx.say("one\r\n");
    CHECK_EQ(g_uart.sleeps, 30);             // asleep, not in the driver
    CHECK_EQ(g_uart.writes.size(), 1);

    g_uart = FakeUart{};                     // the UART stops sending: one bounded wait ...
    tx.say("lost\r\nlost too\r\n");
    CHECK_EQ(g_uart.sleeps, static_cast<int>(benchloop::kTxStuckMs));
    for (int i = 0; i < 80; ++i) tx.say("a line of help\r\n");
    CHECK_EQ(g_uart.sleeps, static_cast<int>(benchloop::kTxStuckMs));   // ... not one per line
    CHECK_EQ(g_uart.writes.size(), 0);

    g_uart.room = benchloop::kTxRoom;        // sending again
    tx.say("back\r\n");
    CHECK_EQ(g_uart.writes.size(), 1);
    g_uart.room = 0;                         // and the full wait is back too
    g_uart.sleeps = 0;
    g_uart.room_after = 5;
    tx.say("again\r\n");
    CHECK_EQ(g_uart.sleeps, 5);
    CHECK_EQ(g_uart.writes.size(), 2);
}

void testMaxGauge() {
    benchloop::MaxGauge g;
    CHECK_EQ(g.take(), 0);
    g.note(5);
    g.note(3);
    CHECK_EQ(g.peek(), 5);
    g.note(9);
    CHECK_EQ(g.take(), 9);
    CHECK_EQ(g.take(), 0);                       // reset by the read
    g.note(2);
    CHECK_EQ(g.take(), 2);
}

}  // namespace

int main() {
    testHeldReplyPassesThroughWhileIdle();
    testHeldReplyHoldsWhilePlayingAndSendsInOrder();
    testHeldReplyOverflowIsSentAndCounted();
    testHeldReplyOutsideALineDrops();
    testTextRingOrderWrapAndDrops();
    testTextRingTwoThreads();
    testASlowReplyDoesNotStallTheLoop();
    testHeldLineGoesTheNoWaitWay();
    testATetherStopIsNotQueuedBehindAStalledWifiClient();
    testPacedRoomMeansNoWaitInEveryRingState();
    testSecondFrameNeverWaitsInAnyRingState();
    testPacedPieces();
    testPacedWaitsForRoomAndGivesUpOnAStuckUart();
    testMaxGauge();
    return testutil::report("benchloop");
}
