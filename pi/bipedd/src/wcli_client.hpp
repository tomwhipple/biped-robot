// The board's Wi-Fi CLI from bipedd's side (robo-control#132): CLI lines for a board on UDP go to its authenticated
// Wi-Fi CLI (UDP 4213, firmware/main/wifi_cli.h, docs/wifi-cli.md), and its output comes back to the bus.
//
// The session is link/wcliproto.py's Client, the reference, rule for rule, turned into a state machine that never
// blocks bipedd's loop: no sockets, no clock, no RNG. The caller passes the time and a fresh nonce, hands in each
// datagram from the board's CLI port, calls tick() at least every kTickMs while active(), and sends the datagrams
// and publishes the lines and notes each call leaves in its Io. The wire is the firmware's own codec
// (firmware/components/wcli), byte for byte. tests/test_units.cpp drives it against the firmware's own Server.
//
// What it keeps from the reference client:
//   * HELLO -> CHALLENGE (its nonce echoed) -> POLL -> STATUS: a fresh session; output from before it is not ours.
//   * A command is sent with a seq one above the last the board consumed, re-sent every kRetryMs until a STATUS says
//     the board has it (queued, running or done) or its DONE chunk arrives; never re-sent into another session. Not
//     taken within kAcceptMs: CANCEL, which burns the seq and tells the truth (not run, or it got in after all).
//   * Output chunks are delivered in the board's order, acknowledged by POLL, a gap re-requested after kResendAfterMs;
//     chunks the board no longer holds are counted as lost and said so in the text.
//   * The session is kept alive with a POLL every kKeepaliveMs, here only for kListenMs after the last line, so the
//     board's asynchronous lines after a command reach the bus; then it is let go.
// One line at a time; at most kMaxQueue more wait behind it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "wcli/wcli.h"

namespace bipedd {

class WcliClient {
public:
    static constexpr int64_t kRetryMs = 250;         // CMD / CANCEL / HELLO / pairing POLL re-sent
    static constexpr int64_t kPollMs = 100;          // POLL while a command runs
    static constexpr int64_t kKeepaliveMs = 2000;    // POLL while listening, idle
    static constexpr int64_t kResendAfterMs = 150;   // a known gap this old is re-requested
    static constexpr int64_t kSessionMs = 3000;      // no session within this: the line is not sent
    static constexpr int64_t kAcceptMs = 3000;       // not taken within this: CANCEL
    static constexpr int64_t kCancelMs = 3000;       // CANCEL unanswered this long: outcome unknown
    static constexpr int64_t kIdleOutMs = 30000;     // no output from a running command this long: move on
    static constexpr int64_t kListenMs = 30000;      // keep the session this long after the last line
    static constexpr int64_t kTickMs = 50;
    static constexpr size_t kMaxQueue = 8;
    static constexpr size_t kMaxPartial = 400;       // a line longer than this comes out in pieces

    struct Line {
        std::string text;
        std::string controller_id;
        uint64_t line_seq = 0;
    };
    // What went wrong with a line: `code` "CLI_DENIED" (it did not run) or "CLI_LOST" (it may have run).
    struct Note {
        std::string code;
        Line line;
        std::string text;
    };
    // A line of the board's output and the line it answers: the command its chunk names, else (asynchronous
    // output) the line sent last.
    struct Out {
        std::string text;
        Line line;
    };
    struct Io {
        std::vector<std::vector<uint8_t>> send;   // datagrams for the board's Wi-Fi CLI port, in order
        std::vector<Out> lines;                    // the board's output, line by line, in its order
        std::vector<Note> notes;
    };

    explicit WcliClient(const uint8_t key[wcli::kKeyLen]);

    // Queue a line; false when kMaxQueue lines already wait.
    bool submit(const Line& line, int64_t now_ms, uint64_t nonce, Io& io);
    // One datagram from the board's Wi-Fi CLI port. One that fails its tag is counted and dropped.
    void onDatagram(const uint8_t* buf, size_t n, int64_t now_ms, Io& io);
    // Retransmits, polls, timeouts.
    void tick(int64_t now_ms, uint64_t nonce, Io& io);

    // Something to send or wait for: tick() every kTickMs.
    bool active() const { return phase_ != Phase::kIdle; }
    bool paired() const { return phase_ == Phase::kReady; }
    size_t waiting() const { return queue_.size() + (cur_.on ? 1u : 0u); }
    uint64_t badDatagrams() const { return bad_; }
    uint64_t lostChunks() const { return lost_; }

private:
    enum class Phase { kIdle, kHello, kPair, kReady };
    enum class Step { kAccept, kCancel, kCollect };
    struct Chunk {
        uint32_t cmd = 0;
        uint16_t flags = 0;
        std::string text;
    };
    struct Status {
        bool have = false;
        uint32_t seq = 0, aux = 0, oldest = 0;
        uint16_t flags = 0;
    };
    struct Cur {
        bool on = false;
        Line line;
        uint32_t seq = 0;
        Step step = Step::kAccept;
        int64_t t0 = 0, last_tx = 0, progress = 0;
        bool busy_seen = false, done = false, refused = false;
    };

    void send(Io& io, wcli::Type type, uint32_t seq = 0, uint32_t aux = 0, uint16_t flags = 0,
              const std::string& payload = "", const uint64_t* sid = nullptr);
    void poll(int64_t now, Io& io, bool resend = false);
    void startHello(int64_t now, uint64_t nonce, Io& io);
    void resetSession();
    void failQueue(const std::string& code, const std::string& why, Io& io);
    void startNext(int64_t now, Io& io);
    void finish(int64_t now);
    void progress(int64_t now, uint64_t nonce, Io& io);
    void deliver(int64_t now, Io& io);
    void text(const std::string& s, Io& io);
    void flushPartial(Io& io);
    void noteGap(int64_t now);

    wcli::Keys keys_{};
    Phase phase_ = Phase::kIdle;
    uint64_t hello_nonce_ = 0;
    uint64_t sid_ = 0;
    int64_t phase_t0_ = 0, last_tx_ = 0;
    uint32_t cmd_seq_ = 0;          // the last command seq of this session
    uint32_t out_next_ = 1, robot_out_next_ = 1;
    std::map<uint32_t, Chunk> buffer_;
    Status status_;
    int64_t gap_since_ = -1, last_resend_ = -1000000, last_poll_ = -1000000;
    int delivered_since_ack_ = 0;
    int64_t last_activity_ = 0;
    Cur cur_;
    std::deque<Line> queue_;
    std::string partial_;
    std::map<uint32_t, Line> sent_;   // this session's command seqs, the latest kMaxQueue + 1
    Line tag_;                        // the line output is attributed to
    uint64_t bad_ = 0, lost_ = 0;
};

}  // namespace bipedd
