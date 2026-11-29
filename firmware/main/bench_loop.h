// The bench loop's own task (#297, 2026-11-29): the track player, the pose
// stream, the stance trim, `balance`, the bench guards and the bench flight
// record, off the task that runs CLI lines. The pure half is
// components/benchloop (host-tested); the record is
// docs/design-v6/2026-11-29-posetick-task.md.
//
// TWO TASKS, ONE LOCK.
//
//   "benchloop"     core 1, priority 3, 8 KB stack. Every 10 ms (the sleep the
//                   housekeeping loop had, less the recorder's bus time) it
//                   runs, in this order and with the BENCH LOCK held:
//                   railTick, fallTick, servoRamTick, benchVbatTick,
//                   packSenseTick, flailTick, homeVerify, poseTick,
//                   recorderTick -- exactly what housekeeping ran after its
//                   CLI lines until this change.
//   "housekeeping"  core 0, priority 2 (link_task.cpp). Runs every CLI line,
//                   tether or Wi-Fi, and the link's arm and home edges, each
//                   with the BENCH LOCK held (runLine, runLinkMode,
//                   runLinkHome); then the UART beacon, the observation dump,
//                   and the loop's printed text (drainOutput).
//
// The bench lock is a FreeRTOS mutex (priority inheritance). It is what keeps
// cli.cpp's single-task state single-task: the stream's targets and its
// trajectory, the track queue, the trim and balance state, the home and trace
// state, the bus calibration, the shared say() buffer -- and the SERVO BUS
// while benched. Whoever holds it is the one task in cli.cpp; nobody else may
// drive the bus while benched. (Armed, ctrl owns the bus by the mode handover,
// shared.h, and never takes this lock: no mutex in the control path.) The
// `stream` identification task (cli.cpp streamTask) takes it per tick too.
//
// What the lock never covers is a wait on I/O, which is what stalled the walk:
//   - a CLI line's reply is held while the loop plays, or bench motion is
//     pending (cli.h benchHoldsReplies), and sent after the lock is released
//     (benchloop::HeldReply): wifiSay's wait on a full client window (up to
//     2 s) and the tether's 512 B UART buffer wait outside it. A held Wi-Fi
//     reply is sent without waiting at all (the client is marked lagging), so
//     a tether line queued behind it is not kept waiting either. While nothing
//     is pending the reply goes out live, as before.
//   - the loop's own prints go to the flight recorder at once (its own ring,
//     flight_rec.h) and to a 2 KB text ring that housekeeping writes to the
//     tether and the Wi-Fi client: the loop never touches the UART or the
//     Wi-Fi CLI's lock.
// What still holds the lock: a command's own work. The bench-loop gate
// (wcli::benchLoopRefusal, PR #355) refuses every command that can take more
// than ~10 ms while the loop plays, and stays.
#pragma once
#include <stdint.h>

#include "cli.h"

namespace robot {
namespace bench {

// app_main, after flight::start() and before the policy's heap placement: the
// lock, and the task's stack and buffers from the heap (static DRAM is full).
// Aborts if the heap cannot give them: a board without its bench loop must not
// look like one that works.
void init();
// app_main, beside startHousekeepingTask(): start the loop.
void startTask();

// -- housekeeping task only -----------------------------------------------------
// One CLI line, under the bench lock, its reply through the hold to `out`.
// `out_nowait` (may be null): the channel's sink that never waits (Wi-Fi:
// lag and overwrite); a held reply goes through it, so a stalled client
// cannot keep housekeeping -- and a tether `track stop` behind it -- waiting.
// Returns true when the reply was held (send the line's end marker the
// no-wait way too).
bool runLine(const char* line, cli::Sink out, bool remote, cli::Sink out_nowait = nullptr);
// The link's ARM edge and "reset the servos" edge, the same way.
void runLinkMode(bool run, cli::Sink out);
void runLinkHome(cli::Sink out);
// Write what the loop printed since the last call to `out` (the tether and the
// Wi-Fi client), and say so if the text ring dropped any of it.
void drainOutput(cli::Sink out);

// Any task: the bench loop was busy at its last iteration (cli.h
// benchHoldsReplies). For decisions outside the lock; may be 10 ms stale.
bool busy();

// -- any other task that drives the servo bus while benched ----------------------
void lock();
void unlock();

// -- `stat` ---------------------------------------------------------------------
struct Stats {
    uint32_t iterations;          // since boot
    uint32_t period_max_us;       // longest iteration start-to-start since the last take
    uint32_t wait_max_us;         // longest wait for the lock since the last take
    uint32_t waits_over_5ms;      // since boot
    uint32_t held_writes;         // reply writes held while the loop was busy, since boot
    uint32_t sent_locked;         // reply writes that went out under the lock while it was busy
    uint32_t text_dropped;        // loop text lines the ring dropped (housekeeping busy)
    uint32_t stack_free_bytes;    // the loop task's stack high-water mark, bytes never used
};
// Housekeeping: the counters, and reset the two maxima.
void takeStats(Stats& out);

}  // namespace bench
}  // namespace robot
