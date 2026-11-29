// The bench loop's own task (#297, 2026-11-29): the pure half of what the CLI's
// task (housekeeping) and the bench-loop task hand each other. main/bench_loop.h
// is the ESP32 glue and the ownership rules; docs/firmware-design.md section 4
// the task table; docs/design-v6/2026-11-29-posetick-task.md the record.
//
// WHY. The track player, the pose stream, the stance trim and `balance` run in
// cli::poseTick at ~50 Hz. Until this change that ran on the housekeeping task,
// between CLI lines, so any line -- and any reply waiting on a full Wi-Fi
// client window (up to 2 s in wifiSay) or a full tether buffer -- stopped the
// loop for as long as it took. Now the loop runs on its own task, and one
// FreeRTOS mutex (the BENCH LOCK) serialises it with the CLI: a CLI line runs
// with the lock held, a loop iteration runs with the lock held, so everything
// in cli.cpp that was "housekeeping task only" still has exactly one task in it
// at a time. What the lock must never cover is a wait on I/O. Two pieces here
// make sure of that:
//
//   HeldReply  a CLI line's reply, held in RAM while the loop plays, and sent
//              to the line's real sink after the lock is released.
//   TextRing   what the loop itself prints (pose done, TS lines, balance
//              verdicts), handed to housekeeping without a wait; housekeeping
//              writes it to the tether and the Wi-Fi client.
//
// No ESP-IDF here: firmware/host/test_benchloop.cpp runs it under ASan/UBSan,
// with threads standing in for the two tasks.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <atomic>

namespace benchloop {

// Where text goes: cli::Sink's shape.
using Sink = void (*)(const char* text);

// One CLI line's reply while the line runs under the bench lock.
//
//   begin(real, nowait)  a line starts; `real` is its channel's sink (tether,
//                        Wi-Fi), `nowait` (may be null) the same channel's
//                        sink that never waits: on a full Wi-Fi window it
//                        marks the client lagging and overwrites
//   write(s, h)          the command printed `s`; h = hold: the bench loop
//                        plays, or bench motion is pending (cli.h
//                        benchHoldsReplies)
//   end()                the lock is released: send what is held, in order
//
// A line that held anything is sent through `nowait` when there is one: while
// the bench loop is busy, housekeeping must not sit 2 s on a stalled Wi-Fi
// client either, with a tether `track stop` queued behind it (#297 review).
// The text is never lost on the tether (it has no nowait sink); a lagging
// Wi-Fi client loses its oldest chunks, counted, as for async output.
//
// While the loop is idle a write goes straight to `real`, as before this
// change, so a long command (`scan`, `help`) still shows its progress live; a
// held write is sent first, so the order is the order printed. While it plays
// a write is held. If the held text would overflow the buffer it is sent there
// and then -- with the lock still held, which can stall the loop -- and counted
// (sentLocked): the bench-loop gate (wcli::benchLoopRefusal) refuses the long
// prints, so a count above 0 means a command the gate lets through printed
// more than the buffer. A single write larger than the whole buffer goes
// straight out the same way. Both go through `nowait` when there is one.
// Outside begin()/end() writes are dropped.
//
// One task only (the one that runs CLI lines). Not thread-safe by design.
class HeldReply {
  public:
    // The storage, once, before the first line (`cap` >= 2).
    void attach(char* buf, size_t cap) {
        buf_ = buf;
        cap_ = cap;
        len_ = 0;
        if (buf_ && cap_) buf_[0] = 0;
    }
    void begin(Sink real, Sink nowait = nullptr) {
        real_ = real;
        nowait_ = nowait;
        held_line_ = false;
        len_ = 0;
        if (buf_ && cap_) buf_[0] = 0;
    }
    void write(const char* s, bool hold);
    void end();

    bool inLine() const { return real_ != nullptr; }
    // The last (or current) line held at least one write: it was sent the
    // no-wait way, and so should its end marker be (wifi_cli.cpp).
    bool heldThisLine() const { return held_line_; }
    size_t pending() const { return len_; }
    // Writes held (and sent at end()) since boot.
    uint32_t heldWrites() const { return held_; }
    // Writes sent with the lock held WHILE the loop played (overflow, oversize).
    uint32_t sentLocked() const { return sent_locked_; }

  private:
    void flush(Sink to);
    Sink quick() const { return nowait_ != nullptr ? nowait_ : real_; }

    char* buf_ = nullptr;
    size_t cap_ = 0;
    size_t len_ = 0;
    Sink real_ = nullptr;
    Sink nowait_ = nullptr;
    bool held_line_ = false;
    uint32_t held_ = 0;
    uint32_t sent_locked_ = 0;
};

// Text from one producer task to one consumer task: NUL-terminated strings in
// a byte ring of N (a power of two). Lock-free, and neither side ever waits:
// push() stores the whole string or nothing (and counts it dropped), pop()
// returns 0 when there is nothing. head_/tail_ are free-running byte counters.
template <size_t N>
class TextRing {
    static_assert(N >= 16 && (N & (N - 1)) == 0, "N must be a power of two >= 16");

  public:
    // Producer. An empty string is not stored (and is not a drop).
    bool push(const char* s) {
        const size_t len = strlen(s);
        if (len == 0) return true;
        const uint32_t n = static_cast<uint32_t>(len + 1);   // with its NUL
        const uint32_t h = head_.load(std::memory_order_relaxed);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        if (len + 1 > N || n > static_cast<uint32_t>(N) - (h - t)) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        for (uint32_t i = 0; i < n; ++i) {
            buf_[(h + i) & (N - 1)] = i + 1 < n ? s[i] : '\0';
        }
        head_.store(h + n, std::memory_order_release);
        return true;
    }
    // Consumer. The oldest string into `out` (cut to cap - 1 chars, always
    // terminated); its length as stored, or 0 when the ring is empty.
    size_t pop(char* out, size_t cap) {
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        const uint32_t h = head_.load(std::memory_order_acquire);
        if (t == h || cap == 0) return 0;
        size_t k = 0;
        for (;;) {
            const char c = buf_[(t + k) & (N - 1)];
            if (k < cap - 1) out[k] = c;
            ++k;
            if (c == '\0') break;
        }
        out[k - 1 < cap - 1 ? k - 1 : cap - 1] = '\0';
        tail_.store(t + static_cast<uint32_t>(k), std::memory_order_release);
        return k - 1;
    }
    bool empty() const {
        return tail_.load(std::memory_order_acquire) == head_.load(std::memory_order_acquire);
    }
    uint32_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

  private:
    char buf_[N] = {};
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
    std::atomic<uint32_t> dropped_{0};
};

// One CLI line on the CLI's task: take the bench lock, run it with its reply
// going through `held` (the body's sink must call held.write), release the
// lock, THEN send what was held -- so a reply that waits on I/O waits with the
// lock free. Lock: take() / give(). The firmware's is the FreeRTOS mutex
// (main/bench_loop.cpp), the host test's a std::mutex.
// Returns heldThisLine(). `nowait`: as HeldReply::begin.
template <class Lock, class Body>
bool runHeld(Lock& lock, HeldReply& held, Sink real, Sink nowait, Body&& body) {
    lock.take();
    held.begin(real, nowait);
    body();
    lock.give();
    held.end();
    return held.heldThisLine();
}

// The largest of a running set of values, reset by whoever reads it: the
// loop's period and its lock wait (main/bench_loop.cpp, `stat`). One writer
// (note) and any readers (take); a note racing a take is either counted in
// the value taken or in the next one, never lost.
class MaxGauge {
  public:
    void note(uint32_t v) {
        uint32_t cur = max_.load(std::memory_order_relaxed);
        while (v > cur && !max_.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {
        }
    }
    uint32_t take() { return max_.exchange(0, std::memory_order_relaxed); }
    uint32_t peek() const { return max_.load(std::memory_order_relaxed); }

  private:
    std::atomic<uint32_t> max_{0};
};

}  // namespace benchloop
