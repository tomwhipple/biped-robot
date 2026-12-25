#include "bipedd.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include "bipedd_version.h"   // generated at build: BIPEDD_GIT
#include "cli_rules.hpp"
#include "flight.hpp"
#include "instance_lock.hpp"
#include "linkproto/leg_pose.h"
#include "robo/bus_env.hpp"
#include "robo/control_lease.hpp"
#include "robo_v1.pb.h"
#include "transport.hpp"
#include "wcli_client.hpp"

namespace bipedd {

const char* version() {
    static const std::string v =
        std::string(BIPEDD_GIT) + " (link v" + std::to_string(linkproto::kVersion) + ")";
    return v.c_str();
}

namespace {

namespace pb = robo::v1;

constexpr int64_t kNoLinkPeriodMs = 500;
constexpr int64_t kInfoPeriodMs = 2000;
constexpr int64_t kControlPeriodMs = 500;
constexpr int64_t kStatsLogMs = 10000;
// READY waits for a subscriber on the event topic: an event put before a peer has linked is lost.
constexpr int64_t kReadyPollMs = 100;
constexpr int64_t kReadyWaitMs = 10000;

std::atomic<int> g_wake_fd{-1};
volatile std::sig_atomic_t g_quit = 0;

void onSignal(int) {
    g_quit = 1;
    const int fd = g_wake_fd.load();
    if (fd >= 0) {
        const char b = 'q';
        [[maybe_unused]] const ssize_t n = ::write(fd, &b, 1);
    }
}

int64_t monoMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

int64_t wallNs() { return static_cast<int64_t>(robo::bus::now_ns()); }

void log(const std::string& s) { std::fprintf(stderr, "bipedd: %s\n", s.c_str()); }

enum class Inbound { Request, Intent, Stop, Home, Cli };

// What a frame was sent for: the counts in the log.
enum FrameKind : size_t { kFrameIntent, kFrameStand, kFrameRegister, kFrameStop, kFrameHome, kFrameKinds };
constexpr const char* kFrameKindNames[kFrameKinds] = {"intent", "stand", "register", "stop", "home"};

class Adapter {
public:
    // `wcli_port` and `wcli_key`: the board's Wi-Fi CLI, for CLI lines to a board on UDP; without them
    // `wcli_unavailable` says why there is none.
    // `flight`: the board's flight records' socket (nullptr: none, `flight_off` says why).
    Adapter(const Options& opts, std::unique_ptr<Transport> transport, robo::bus::AdapterSession bus,
            std::unique_ptr<Transport> wcli_port, const uint8_t* wcli_key, std::string wcli_unavailable,
            std::unique_ptr<FlightSocket> flight, std::string flight_off)
        : opts_(opts),
          transport_(std::move(transport)),
          wcli_port_(std::move(wcli_port)),
          wcli_unavailable_(std::move(wcli_unavailable)),
          flight_(std::move(flight)),
          flight_off_(std::move(flight_off)),
          session_(std::move(bus.session)),
          listen_(std::move(bus.listen)),
          hostname_(robo::bus::host_name()) {
        if (::pipe(wake_) != 0) throw std::runtime_error(std::string("pipe: ") + std::strerror(errno));
        for (const int fd : wake_) {
            ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) | O_NONBLOCK);
            ::fcntl(fd, F_SETFD, FD_CLOEXEC);
        }
        const auto& id = opts_.robot_id;
        pub_info_.emplace(robo::bus::declare_robot_publisher(session_, id, "info"));
        pub_state_.emplace(robo::bus::declare_robot_publisher(session_, id, "state"));
        pub_event_.emplace(robo::bus::declare_robot_publisher(session_, id, "event"));
        pub_control_.emplace(robo::bus::declare_robot_publisher(session_, id, "control/state"));
        pub_cli_out_.emplace(robo::bus::declare_robot_publisher(session_, id, robo::bus::TOPIC_CLI_OUT));
        if (flight_) pub_flight_.emplace(robo::bus::declare_robot_publisher(session_, id, robo::bus::TOPIC_FLIGHT));
        subscribe("control/request", Inbound::Request);
        subscribe("cmd/intent", Inbound::Intent);
        subscribe("cmd/stop", Inbound::Stop);
        subscribe("cmd/home", Inbound::Home);
        subscribe(robo::bus::TOPIC_CLI_IN, Inbound::Cli);
        // A sequence number that rises across restarts (tools/estop.py's choice): the robot's
        // watchdog drops a frame whose seq is within 1000 below the last one it applied, so a
        // bipedd restarted at 0 under a running robot would be ignored until it caught up.
        seq_ = static_cast<uint32_t>((wallNs() / 1000000) & 0x3FFFFFFF);
        if (wcli_port_ && wcli_key != nullptr) wcli_.emplace(wcli_key);
    }

    Adapter(const Adapter&) = delete;
    Adapter& operator=(const Adapter&) = delete;

    ~Adapter() {
        g_wake_fd.store(-1);
        for (const int fd : wake_) ::close(fd);
    }

    int run() {
        g_wake_fd.store(wake_[1]);
        struct sigaction sa {};
        sa.sa_handler = onSignal;
        sigemptyset(&sa.sa_mask);
        ::sigaction(SIGINT, &sa, nullptr);
        ::sigaction(SIGTERM, &sa, nullptr);
        ::signal(SIGPIPE, SIG_IGN);

        start_ms_ = monoMs();
        log(std::string("version ") + version() + ", robot " + opts_.robot_id + ", board " +
            (transport_ ? transport_->describe() : std::string("none (nothing is sent)")) + ", ns " +
            robo::bus::ns() + ", listening on " + listen_);
        log("flight records: " + flightPath());
        if (!opts_.pi_halt) {
            log("the Pi's low-battery halt is off (pi_halt = off in the conf file)");
        } else if (serviceRuntimeDir().empty()) {
            log("no $RUNTIME_DIRECTORY (not run as the service): a low-battery halt is only logged and "
                "published, nothing is written");
        }
        publishInfo();
        publishControl();
        next_info_ms_ = start_ms_ + kInfoPeriodMs;
        next_stats_ms_ = start_ms_ + kStatsLogMs;

        std::array<uint8_t, 256> buf{};
        while (g_quit == 0) {
            int64_t now = monoMs();
            pollfd fds[4] = {{wake_[0], POLLIN, 0},
                             {transport_ ? transport_->fd() : -1, POLLIN, 0},
                             {wcli_ ? wcli_port_->fd() : -1, POLLIN, 0},
                             {flight_ ? flight_->fd() : -1, POLLIN, 0}};
            const nfds_t nfds = 4;   // a negative fd is ignored
            int64_t wait = nextDeadline(now) - now;
            // A serial transport's frame waiting for its stream to settle, or its device to reopen.
            const int64_t pending = transport_ ? transport_->pendingMs() : -1;
            if (pending >= 0) wait = std::min(wait, pending);
            const int timeout = static_cast<int>(std::clamp<int64_t>(wait, 0, 500));
            const int pr = ::poll(fds, nfds, timeout);
            if (pr < 0 && errno != EINTR) {
                log(std::string("poll: ") + std::strerror(errno));
                break;
            }
            if (pr > 0 && (fds[0].revents & POLLIN) != 0) {
                char sink[64];
                while (::read(wake_[0], sink, sizeof sink) > 0) {
                }
            }
            if (transport_ && ((pr > 0 && fds[1].revents != 0) || transport_->pendingMs() == 0)) {
                for (int i = 0; i < 64; ++i) {
                    bool from_board = false;
                    const ssize_t n = transport_->receive(buf.data(), buf.size(), from_board);
                    if (n < 0) break;
                    onDatagram(buf.data(), static_cast<size_t>(n), from_board, monoMs());
                }
                for (const std::string& line : transport_->takeText()) publishCliOut(line, false);
            }
            if (wcli_ && pr > 0 && fds[2].revents != 0) {
                std::array<uint8_t, 2048> wbuf{};
                WcliClient::Io io;
                for (int i = 0; i < 64; ++i) {
                    bool from_board = false;
                    const ssize_t n = wcli_port_->receive(wbuf.data(), wbuf.size(), from_board);
                    if (n < 0) break;
                    if (from_board) wcli_->onDatagram(wbuf.data(), static_cast<size_t>(n), monoMs(), io);
                }
                flushWcli(io);
            }
            if (flight_ && pr > 0 && fds[3].revents != 0) receiveFlight();
            now = monoMs();
            processInbox(now);
            if (wcli_ && wcli_->active()) {
                WcliClient::Io io;
                wcli_->tick(now, nonce(), io);
                flushWcli(io);
            }
            if (lease_.tick(now)) onExpired(now);
            sequence(now);
            periodic(now);
        }

        log("shutting down");
        if (lease_.held() && !seqr_.busy()) standOnce(monoMs());
        // A stop burst or a home hold under way goes out whole (at most a second).
        while (seqr_.busy()) {
            const int64_t wait = seqr_.deadline() - monoMs();
            if (wait > 0) std::this_thread::sleep_for(std::chrono::milliseconds(wait));
            sequence(monoMs());
        }
        event(pb::SEVERITY_WARNING, "SHUTDOWN", "bipedd on " + hostname_ + " is stopping");
        logStats();
        session_.close();
        return 0;
    }

private:
    struct Item {
        Inbound kind;
        std::string bytes;
    };

    void subscribe(const std::string& topic, Inbound kind) {
        session_.declare_background_subscriber(
            zenoh::KeyExpr(robo::bus::robot_key(opts_.robot_id, topic)),
            [this, kind](zenoh::Sample& sample) {
                {
                    std::lock_guard<std::mutex> lock(inbox_mu_);
                    inbox_.push_back({kind, sample.get_payload().as_string()});
                }
                const char b = 'm';
                [[maybe_unused]] const ssize_t n = ::write(wake_[1], &b, 1);
            },
            zenoh::closures::none);
    }

    // ---- bus out ----

    static void stamp(pb::Header* h, uint64_t& seq, int64_t t_ns) {
        h->set_source_time_ns(static_cast<uint64_t>(t_ns));
        h->set_synced(robo::bus::clock_synced());   // per message: the clock may sync later
        h->set_seq(++seq);
        h->set_sim_time_ns(0);
    }

    template <class M>
    static void put(zenoh::Publisher& pub, const M& msg) {
        std::string bytes;
        if (!msg.SerializeToString(&bytes)) {
            log("serialize failed");
            return;
        }
        zenoh::ZResult err = 0;
        pub.put(zenoh::Bytes(std::move(bytes)), zenoh::Publisher::PutOptions::create_default(), &err);
        if (err != 0) log("publish failed: " + std::to_string(err));
    }

    void event(pb::Severity sev, const std::string& code, const std::string& text) {
        pb::Event e;
        stamp(e.mutable_header(), seq_event_, wallNs());
        e.set_severity(sev);
        e.set_code(code);
        e.set_text(text);
        put(need(pub_event_), e);
        log("event " + code + ": " + text);
    }

    void publishInfo() {
        pb::Info m;
        stamp(m.mutable_header(), seq_info_, wallNs());
        m.set_robot_id(opts_.robot_id);
        m.set_kind("biped");
        // The beacon carries the protocol version and no build id.
        m.set_firmware_version(have_t_ ? "link v" + std::to_string(linkproto::kVersion) : "");
        m.set_adapter_version(std::string("bipedd ") + version());
        m.set_description_commit(opts_.description_commit);
        m.set_simulated(opts_.simulated);
        auto& lim = *m.mutable_limits();
        for (const Channel& c : kChannels) {
            lim[std::string(c.name) + "_min"] = fmt(c.min);
            lim[std::string(c.name) + "_max"] = fmt(c.max);
        }
        // The envelope's holes: a speed under its band's minimum is snapped to a stand.
        lim["vx_fwd_min"] = fmt(linkproto::kVFwdMin);
        lim["vx_back_min"] = fmt(linkproto::kVBackMin);
        lim["vy_abs_min"] = fmt(linkproto::kVyMin);
        lim["envelope_run"] = linkproto::kEnvelopeRun;
        lim["stale_ms"] = fmt(linkproto::kStaleMs);
        lim["relax_ms"] = fmt(linkproto::kRelaxMs);
        lim["home_timeout_ms"] = std::to_string(opts_.home_timeout_ms);
        lim["arm_silent_ms"] = std::to_string(opts_.arm_silent_ms);
        lim["link_version"] = std::to_string(linkproto::kVersion);
        lim["board"] = transport_ ? opts_.board.str() : "none";
        lim["pi_halt"] = opts_.pi_halt ? "on" : "off";
        lim["halt_hold_ms"] = std::to_string(opts_.halt_hold_ms);
        // The board's command line on the bus (cli/in, cli/out): over the header UART only.
        lim["cli"] = cliPath();
        lim["cli_max_line"] = std::to_string(kCliMaxLine);
        // The board's flight records on the bus (flight): where they are taken from, and the counts.
        lim["flight"] = flightPath();
        lim["flight_port"] = std::to_string(opts_.flight.port);
        lim["flight_received"] = std::to_string(flight_received_);
        lim["flight_published"] = std::to_string(flight_published_);
        lim["flight_dropped_size"] = std::to_string(flight_bad_size_);
        lim["flight_dropped_sender"] = std::to_string(flight_bad_sender_);
        lim["flight_publish_failed"] = std::to_string(flight_publish_failed_);
        lim["flight_sender"] = flight_last_sender_;
        m.set_hostname(hostname_);
        for (const auto& e : robo::bus::advertised_endpoints(listen_, robo::bus::local_ipv4_addresses())) {
            m.add_endpoints(e);
        }
        put(need(pub_info_), m);
    }

    static std::string fmt(float v) {
        char b[32];
        std::snprintf(b, sizeof b, "%g", static_cast<double>(v));
        return b;
    }

    void publishControl() {
        pb::ControlState m;
        stamp(m.mutable_header(), seq_control_, wallNs());
        m.set_holder_id(lease_.holder_id());
        m.set_holder_role(static_cast<pb::Role>(static_cast<int>(lease_.holder_role())));
        m.set_holder_label(lease_.holder_label());
        m.set_held_since_ns(lease_.held() ? static_cast<uint64_t>(held_since_ns_) : 0);
        m.set_stopped(lease_.stopped());
        put(need(pub_control_), m);
        control_version_ = lease_.version();
        next_control_ms_ = monoMs() + kControlPeriodMs;
    }

    // How a CLI line reaches the board: "uart", "wifi", or "none" and why not.
    std::string cliPath() const {
        if (!transport_) return "none (no board)";
        if (opts_.board.serial()) return "uart";
        return wcli_ ? "wifi" : "none (udp: " + wcli_unavailable_ + ")";
    }

    uint64_t nonce() { return (static_cast<uint64_t>(rng_()) << 32) | rng_(); }

    // What the Wi-Fi CLI session produced: its datagrams to the board, the board's lines to the bus, and a
    // CLI_DENIED or CLI_LOST for a line that did not run or may have.
    void flushWcli(WcliClient::Io& io) {
        for (const auto& d : io.send) {
            std::string err;
            if (!wcli_port_->send(d.data(), d.size(), err)) {
                if (err != last_wcli_error_) log("wifi cli: " + err);
                last_wcli_error_ = err;
            } else {
                last_wcli_error_.clear();
            }
        }
        for (const auto& out : io.lines) {
            publishCliOut(out.text, false, out.line.controller_id, out.line.line_seq);
            logWifiText(out.text);
        }
        for (const auto& n : io.notes) {
            if (n.code == "CLI_DENIED") ++cli_denied_;
            event(pb::SEVERITY_WARNING, n.code,
                  (n.line.controller_id.empty() ? std::string("anonymous") : n.line.controller_id) + " line " +
                      std::to_string(n.line.line_seq) + ": " + n.text);
        }
    }

    // A line the board's Wi-Fi CLI printed, to the log as a serial board's text is: at most kSerialTextLogMax lines in
    // any 10 s window.
    void logWifiText(const std::string& line) {
        const int64_t now = monoMs();
        if (now - wifi_log_window_ms_ >= 10000) {
            if (wifi_log_dropped_ > 0) {
                log(std::to_string(wifi_log_dropped_) + " more lines from the board's Wi-Fi CLI were not logged");
            }
            wifi_log_window_ms_ = now;
            wifi_logged_ = 0;
            wifi_log_dropped_ = 0;
        }
        if (wifi_logged_ < kSerialTextLogMax) {
            ++wifi_logged_;
            log("board (wifi): " + line);
        } else {
            ++wifi_log_dropped_;
        }
    }

    // One line of the board's command line on the bus: one it printed, or (input) one just relayed to it.
    void publishCliOut(const std::string& text, bool input) {
        publishCliOut(text, input, cli_last_controller_, cli_last_seq_);
    }
    void publishCliOut(const std::string& text, bool input, const std::string& controller_id, uint64_t line_seq) {
        pb::CliOutput m;
        stamp(m.mutable_header(), seq_cli_out_, wallNs());
        m.set_text(text);
        m.set_input(input);
        m.set_controller_id(controller_id);
        m.set_line_seq(line_seq);
        put(need(pub_cli_out_), m);
        ++cli_out_;
    }

    // Where the board's flight records are taken from: Info.limits `flight` and the log.
    std::string flightPath() const {
        if (!flight_) return flight_off_;
        const std::string from = flight_->allowed();
        std::string s = opts_.flight_plan.describe();
        if (!from.empty() && from != opts_.flight_plan.from_host) s += " = " + from;
        return s;
    }

    // Every datagram waiting on the flight socket: each one the rules take goes on the bus unparsed, stamped with
    // this host's clock at receipt (the time tools/flight_collector.py would have written).
    void receiveFlight() {
        std::array<uint8_t, 2048> fbuf{};
        for (int i = 0; i < 64; ++i) {
            FlightSocket::Datagram d;
            if (!flight_->receive(fbuf.data(), fbuf.size(), d)) break;
            const int64_t rx_ns = wallNs();
            const int64_t now = monoMs();
            ++flight_received_;
            const std::string sender = flightAddr(d.ip, d.port);
            if (d.wire_len == 0 || d.wire_len > flightMaxDatagram()) {
                if (flight_bad_size_++ == 0) {
                    log("flight records: a datagram of " + std::to_string(d.wire_len) + " bytes from " + sender +
                        " dropped (a record is 1.." + std::to_string(flightMaxDatagram()) + ")");
                }
                continue;
            }
            if (!flight_->accepts(d.ip, now)) {
                ++flight_bad_sender_;
                if (flight_refused_.note(d.ip) != FlightSenders::Seen::kKnown) {
                    event(pb::SEVERITY_WARNING, "FLIGHT_REFUSED",
                          "flight records from " + sender + " refused: they are taken from " + flight_->allowed() +
                              " only");
                }
                continue;
            }
            switch (flight_senders_.note(d.ip)) {
                case FlightSenders::Seen::kFirst:
                    event(pb::SEVERITY_INFO, "FLIGHT_SENDER", "flight records from " + sender);
                    break;
                case FlightSenders::Seen::kNew:
                    event(pb::SEVERITY_WARNING, "FLIGHT_SENDER",
                          "flight records from " + sender + ", a sender not heard from before (the last was " +
                              flight_last_sender_ + ")");
                    break;
                case FlightSenders::Seen::kOverflow:
                    event(pb::SEVERITY_WARNING, "FLIGHT_SENDER",
                          "flight records from " + sender + ": more than " + std::to_string(FlightSenders::kMax) +
                              " senders, no more are announced");
                    break;
                case FlightSenders::Seen::kKnown:
                    break;
            }
            flight_last_sender_ = sender;
            pb::FlightRecord m;
            stamp(m.mutable_header(), seq_flight_, rx_ns);
            m.set_data(fbuf.data(), d.len);
            m.set_sender(sender);
            std::string bytes;
            zenoh::ZResult err = 0;
            if (m.SerializeToString(&bytes)) {
                need(pub_flight_).put(zenoh::Bytes(std::move(bytes)), zenoh::Publisher::PutOptions::create_default(),
                                      &err);
            } else {
                err = -1;
            }
            if (err == 0) {
                ++flight_published_;
            } else if (flight_publish_failed_++ == 0) {
                log("flight records: publish failed (" + std::to_string(err) + "); counted, not logged again");
            }
        }
    }

    static void addSensor(pb::State& m, const char* name, float value, bool valid) {
        pb::Sensor* s = m.add_sensors();
        s->set_name(name);
        s->set_value(value);
        s->set_valid(valid);
    }

    void publishState(int64_t now, bool link) {
        pb::State m;
        // The Pi's clock at receipt (or now): the robot's t_us is 0 until its SNTP syncs, and a
        // beacon is at most a tick old when it arrives.
        stamp(m.mutable_header(), seq_state_, wallNs());
        const Telemetry& t = last_t_;
        const bool bench = link && t.state == LinkState::kBench;
        const uint8_t diag = linkproto::telemetryDiag(t);
        m.set_mode(link ? stateName(t.state) : "NO_LINK");
        const bool pose = link && t.n_joints == linkproto::kNumJoints;
        for (size_t i = 0; i < linkproto::kNumJoints; ++i) {
            pb::Actuator* a = m.add_actuators();
            a->set_name(kJointNames[i]);
            a->set_has_measured(pose);
            a->set_measured(pose ? t.joints[i] : 0.0f);
            a->set_active(link && ((t.servo_err >> i) & 1u) == 0);
        }
        const bool att = link && t.have_att != 0;
        const bool pwr = link && t.have_pwr != 0;
        const bool pack_ok = pwr && t.pack_mv != 0;
        const bool rail_ok = pwr && (t.pwr_flags & linkproto::kPwrLite) != 0 &&
                             (t.pwr_flags & linkproto::kPwrRailValid) != 0;
        const float pack_v = static_cast<float>(t.pack_mv) / 1000.0f;
        addSensor(m, "up_x", t.up_x, att);
        addSensor(m, "up_y", t.up_y, att);
        addSensor(m, "up_z", t.up_z, link);
        addSensor(m, "vbat", t.vbat_v, link);
        addSensor(m, "pack", pack_v, pack_ok);
        addSensor(m, "rail", static_cast<float>(t.rail_mv) / 1000.0f, rail_ok);
        addSensor(m, "batt_level", static_cast<float>(t.batt), pwr);
        addSensor(m, "loop_late_pct", static_cast<float>(t.loop_late_pct), link);
        m.set_pack_v(pack_ok ? pack_v : link ? t.vbat_v : 0.0f);
        if (!transport_) m.add_flags("NO_BOARD");
        if (bench) {
            for (const auto& f : diagFlagNames(diag)) m.add_flags(f);
        }
        if (pwr) {
            for (const auto& f : powerFlagNames(t.pwr_flags)) m.add_flags(f);
            if (t.batt != 0) m.add_flags(std::string("BATT_") + battLevelName(t.batt));
        }
        if (link && t.servo_err != 0) m.add_flags("SERVO_ERR");
        if (armed_) m.add_flags("ARMED");
        if (estop_) m.add_flags("ESTOP");
        if (lease_.stopped()) m.add_flags("STOPPED");
        if (home_.active()) m.add_flags("HOMING");
        m.set_loop_time_ms(0.0f);
        m.set_deadline_misses(0);
        m.set_firmware_link_age_ms(have_t_ ? static_cast<float>(now - last_beacon_ms_) : -1.0f);
        m.set_last_intent_seq(last_intent_seq_);
        m.set_at_home(bench && linkproto::diagArmResult(diag) == ArmResult::kDisarmedHome);
        put(need(pub_state_), m);
    }

    // ---- the link ----

    bool fresh(int64_t now) const { return have_t_ && now - last_beacon_ms_ < kFreshMs; }

    // Until the first frame goes out, the ARM and E-stop levels follow the beacon (the adopt
    // rule); from then on only the rules move them.
    void adoptNow(int64_t now) {
        const Adopted a = adopt(fresh(now), last_t_.state);
        if (a.armed && !armed_) armed_since_ms_ = now;
        armed_ = a.armed;
        estop_ = a.estop;
    }

    void commit(int64_t now) {
        if (committed_) return;
        adoptNow(now);
        committed_ = true;
        log(std::string("adopted ARM=") + (armed_ ? "1" : "0") + (estop_ ? " ESTOP" : "") + " from " +
            (fresh(now) ? std::string("a ") + stateName(last_t_.state) + " beacon" : "no fresh beacon"));
    }

    // The ARM level; true when it changed. The frame that carries it goes out before the event
    // says so (announceArmed): the wire first.
    bool levelTo(bool v, int64_t now) {
        if (v == armed_) return false;
        armed_ = v;
        if (v) armed_since_ms_ = now;
        return true;
    }

    void announceArmed(const std::string& why) {
        event(armed_ ? pb::SEVERITY_INFO : pb::SEVERITY_WARNING, armed_ ? "ARMED" : "BENCHED", why);
    }

    void setArmed(bool v, int64_t now, const std::string& why) {
        if (levelTo(v, now)) announceArmed(why);
    }

    void sendFrame(FrameKind kind, const Frame& f, int64_t now) {
        if (!transport_) return;   // no board configured: nothing is ever sent
        uint8_t wire[linkproto::kCmdLenExt];
        const size_t n = encodeFrameNext(wire, seq_, f);
        std::string err;
        if (!transport_->send(wire, n, err)) {
            ++send_errors_;
            if (err != last_send_error_) log(err);
            last_send_error_ = err;
            return;
        }
        last_send_error_.clear();
        ++sent_[kind];
        last_frame_ms_ = now;
    }

    // One stand frame: release, expiry, pre-emption, shutdown. Not over a stop burst or a home
    // hold, which already put frames on the wire.
    void standOnce(int64_t now) {
        if (seqr_.busy()) return;
        commit(now);
        sendFrame(kFrameStand, standFrame(armed_, estop_, false), now);
    }

    // The stop burst's and the home hold's frames that are due.
    void sequence(int64_t now) {
        for (;;) {
            const Sequencer::Kind k = seqr_.due(now);
            if (k == Sequencer::Kind::None) return;
            if (k == Sequencer::Kind::Stop) {
                sendFrame(kFrameStop, stopFrame(), now);
            } else {
                sendFrame(kFrameHome, standFrame(armed_, estop_, k == Sequencer::Kind::Home), now);
            }
        }
    }

    void onDatagram(const uint8_t* buf, size_t n, bool from_board, int64_t now) {
        if (!from_board) {
            ++bad_sender_;
            return;
        }
        // The leg odometry's pose (LEG_ODOM=1 images): counted, and its epochs logged. It is no beacon, so it
        // says nothing about the link. Not published yet (docs/design-v6/2026-12-20-leg-odometry-on-board.md).
        linkproto::LegPose pose;
        if (linkproto::decodeLegPose(buf, n, pose) == linkproto::Err::kOk) {
            if (leg_poses_ == 0 || pose.epoch != leg_epoch_) {
                log("leg odometry: the board sends its pose, epoch " + std::to_string(pose.epoch));
            }
            leg_epoch_ = pose.epoch;
            ++leg_poses_;
            return;
        }
        Telemetry t;
        const linkproto::Err e = linkproto::decodeTelemetry(buf, n, t);
        if (e != linkproto::Err::kOk) {
            ++bad_[std::min<size_t>(static_cast<size_t>(e), bad_.size() - 1)];
            return;
        }
        onBeacon(t, now);
    }

    void onBeacon(const Telemetry& t, int64_t now) {
        ++beacons_;
        const bool first = !have_t_;
        last_t_ = t;
        have_t_ = true;
        last_beacon_ms_ = now;
        if (first) publishInfo();   // the firmware version is known now
        if (no_link_reported_) {
            no_link_reported_ = false;
            event(pb::SEVERITY_INFO, "LINK_OK", "beacons from " + opts_.board.str() + " again");
        }
        std::vector<LinkEvent> evs;
        tracker_.onBeacon(t, evs);
        for (const auto& e : evs) event(e.warning ? pb::SEVERITY_WARNING : pb::SEVERITY_INFO, e.code, e.text);
        if (!committed_) adoptNow(now);
        const uint8_t diag = linkproto::telemetryDiag(t);
        if (armLost(armed_, armed_since_ms_, true, t.state, now)) {
            estop_ = false;
            setArmed(false, now,
                     std::string("the robot is BENCH with ARM held: ") + armResultName(linkproto::diagArmResult(diag)) +
                         ": " + linkproto::diagReason(diag));
        }
        switch (home_.onBeacon(now, t.state, diag)) {
            case HomeWatch::Outcome::Homed:
                event(pb::SEVERITY_INFO, "HOMED", std::string("DISARMED_HOME: ") + linkproto::diagReason(diag) +
                                                      " (" + std::to_string(now - home_.startMs()) + " ms)");
                break;
            case HomeWatch::Outcome::Failed:
                event(pb::SEVERITY_WARNING, "HOME_TIMEOUT",
                      std::string(armResultName(home_.lastVerdict())) + ": " + linkproto::diagReason(diag));
                break;
            default:
                break;
        }
        // The Pi's low-battery halt: only from beacons (each is fresh as it arrives), only with a
        // board, at most once per process. It changes nothing on the link.
        if (transport_ && halt_.onBeacon(now, t.have_pwr != 0, t.batt, opts_.halt_hold_ms)) raiseHalt(t);
        publishState(now, true);
    }

    static std::string utcNow() {
        const std::time_t s = std::time(nullptr);
        std::tm tm{};
        char b[32] = "unknown time";
        if (::gmtime_r(&s, &tm) != nullptr) std::strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%SZ", &tm);
        return b;
    }

    // The guard has stood at LANDING or SAFE for the hold time: ask for the Pi's halt. The request
    // is a file in the service's RuntimeDirectory (/run/bipedd/halt-request), which the root path
    // unit biped-halt.path watches; bipedd itself has no privileges. Without $RUNTIME_DIRECTORY (a
    // test, a desk run) nothing is written.
    void raiseHalt(const Telemetry& t) {
        const std::string line = haltLine(t.batt, t.pack_mv, opts_.halt_hold_ms, utcNow());
        if (!opts_.pi_halt) {
            log("the Pi would halt now (" + line + "), but pi_halt = off: nothing written, no event");
            return;
        }
        const std::string dir = serviceRuntimeDir();
        std::string what;
        if (dir.empty()) {
            what = "no $RUNTIME_DIRECTORY (not run as the service): nothing written";
        } else {
            std::string err;
            what = writeFileAtomic(dir, kHaltRequestName, line, err)
                       ? "wrote " + dir + "/" + kHaltRequestName + ": the Pi halts"
                       : "the halt request was NOT written: " + err;
        }
        event(pb::SEVERITY_WARNING, "PI_HALT", line + "; " + what);
    }

    // ---- bus in ----

    void processInbox(int64_t now) {
        std::deque<Item> items;
        {
            std::lock_guard<std::mutex> lock(inbox_mu_);
            items.swap(inbox_);
        }
        for (const auto& it : items) {
            switch (it.kind) {
                case Inbound::Request: onRequest(it.bytes, now); break;
                case Inbound::Intent: onIntent(it.bytes, now); break;
                case Inbound::Stop: onStop(it.bytes, now); break;
                case Inbound::Home: onHome(it.bytes, now); break;
                case Inbound::Cli: onCli(it.bytes, now); break;
            }
        }
        if (lease_.version() != control_version_) publishControl();
    }

    void onExpired(int64_t now) {
        held_since_ns_ = 0;
        standOnce(now);
        intent_.resetHeld();
        event(pb::SEVERITY_WARNING, "CONTROL_EXPIRED",
              lease_.expired_holder() + ": no intent for " + std::to_string(lease_.timeout_ms()) + " ms");
        publishControl();
    }

    void onRequest(const std::string& bytes, int64_t now) {
        pb::ControlRequest req;
        if (!req.ParseFromString(bytes)) return;
        if (lease_.tick(now)) onExpired(now);
        const std::string who = req.controller_id() + " (" +
                                robo::to_string(static_cast<robo::Role>(req.role())) +
                                (req.label().empty() ? "" : ", " + req.label()) + ")";
        if (req.action() == pb::ControlRequest::ACTION_TAKE) {
            const auto r = lease_.take(req.controller_id(), static_cast<robo::Role>(req.role()), req.label(), now);
            switch (r.result) {
                case robo::TakeResult::Granted:
                    held_since_ns_ = wallNs();
                    intent_.resetHeld();
                    event(pb::SEVERITY_INFO, "CONTROL_TAKEN", who);
                    break;
                case robo::TakeResult::Preempted:
                    held_since_ns_ = wallNs();
                    standOnce(now);   // the previous holder's last command must not run on
                    intent_.resetHeld();
                    event(pb::SEVERITY_INFO, "CONTROL_TAKEN", who + " from " + r.previous_holder);
                    break;
                case robo::TakeResult::Retaken:
                    intent_.forgetArm();
                    event(pb::SEVERITY_INFO, "CONTROL_TAKEN", who + " again");
                    break;
                case robo::TakeResult::Denied:
                    event(pb::SEVERITY_WARNING, "CONTROL_DENIED",
                          who + ": held by " + r.previous_holder + " (" + robo::to_string(lease_.holder_role()) + ")");
                    break;
            }
        } else if (req.action() == pb::ControlRequest::ACTION_RELEASE) {
            if (lease_.release(req.controller_id(), now).result == robo::ReleaseResult::Released) {
                held_since_ns_ = 0;
                standOnce(now);
                intent_.resetHeld();
                event(pb::SEVERITY_INFO, "CONTROL_RELEASED", who);
            }
        }
    }

    void onIntent(const std::string& bytes, int64_t now) {
        pb::Intent in;
        if (!in.ParseFromString(bytes)) return;
        const auto r = lease_.accept_intent(in.controller_id(), now);
        if (r.expired) onExpired(now);
        if (r.result != robo::IntentResult::Relay) return;
        // A pending home is the robot's business: the holder's intents keep the lease, no more.
        if (home_.active()) {
            ++dropped_homing_;
            return;
        }
        last_intent_seq_ = in.header().seq();
        const std::map<std::string, float> channels(in.channels().begin(), in.channels().end());
        const IntentState::Resolved res = intent_.resolve(channels);
        if (res.unknown != 0) {
            unknown_channels_ += res.unknown;
            if (!said_unknown_) log("an intent carries channel(s) the description does not have: ignored");
            said_unknown_ = true;
        }
        commit(now);
        const ArmEdge edge = intent_.armEdge(res);
        bool changed = false;
        if (edge == ArmEdge::Rise || edge == ArmEdge::Fall) {
            estop_ = false;   // an arm or a bench is the way out of a held E-stop (client.cpp arm/disarm)
            changed = levelTo(edge == ArmEdge::Rise, now);
        }
        sendFrame(kFrameIntent, intentFrame(armed_, estop_, res.sp), now);
        ++relayed_;
        if (changed) announceArmed(in.controller_id() + ": arm " + (armed_ ? "0 -> 1" : "1 -> 0"));
    }

    void onStop(const std::string& bytes, int64_t now) {
        pb::Stop s;
        if (!s.ParseFromString(bytes)) return;
        const std::string who = (s.sender_id().empty() ? "anonymous" : s.sender_id()) +
                                (s.reason().empty() ? "" : ": " + s.reason());
        const auto r = lease_.stop(now);
        if (r.expired) onExpired(now);
        commit(now);
        seqr_.startStop(now);
        sequence(now);
        setArmed(false, now, "stop from " + who);
        if (home_.active()) {
            home_.cancel();
            event(pb::SEVERITY_WARNING, "HOME_TIMEOUT", "home abandoned: stop from " + who);
        }
        if (r.result == robo::StopResult::Latched) event(pb::SEVERITY_WARNING, "STOP", who);
    }

    void onHome(const std::string& bytes, int64_t now) {
        pb::Home h;
        if (!h.ParseFromString(bytes)) return;
        const auto r = lease_.accept_home(h.controller_id(), now);
        if (r.expired) onExpired(now);
        const std::string who = h.controller_id().empty() ? "anonymous" : h.controller_id();
        if (r.result == robo::HomeResult::DenyNotHolder) {
            event(pb::SEVERITY_WARNING, "HOME_DENIED", who + ": does not hold control");
            return;
        }
        if (r.result == robo::HomeResult::DenyStopped) {
            event(pb::SEVERITY_WARNING, "HOME_DENIED", who + ": a stop is latched");
            return;
        }
        if (seqr_.kind() == Sequencer::Kind::Stop) {
            event(pb::SEVERITY_WARNING, "HOME_DENIED", who + ": a stop is still being sent");
            return;
        }
        commit(now);
        const bool benched = levelTo(false, now);   // HOME benches, and never arms
        intent_.resetHeld();
        if (transport_) {
            const bool bench = fresh(now) && last_t_.state == LinkState::kBench;
            home_.start(now, bench, linkproto::diagArmResult(linkproto::telemetryDiag(last_t_)));
            seqr_.startHome(now);
            sequence(now);
        }
        if (benched) announceArmed(who + ": home");
        event(pb::SEVERITY_INFO, "HOME", who + ": servos to their calibrated zero");
        if (!transport_) event(pb::SEVERITY_WARNING, "HOME_TIMEOUT", "no board address is configured");
    }

    // A line for the board's command line (robo-control docs/interfaces.md section 12): only from the human
    // holding control (the lease's rule), with no stop latched, over the header UART, to a board that beacons,
    // within the line rules, the UART's mode rule (cliModeProblem) and the rate. Every refusal is a CLI_DENIED and
    // sends nothing.
    void onCli(const std::string& bytes, int64_t now) {
        pb::CliLine in;
        if (!in.ParseFromString(bytes)) return;
        const auto r = lease_.accept_cli(in.controller_id(), now);
        if (r.expired) onExpired(now);
        const std::string who = (in.controller_id().empty() ? std::string("anonymous") : in.controller_id()) +
                                " line " + std::to_string(in.line_seq());
        std::string why;
        switch (r.result) {
            case robo::CliResult::DenyNotHolder: why = "does not hold control"; break;
            case robo::CliResult::DenyNotHuman:
                why = std::string("holds control as ") + robo::to_string(lease_.holder_role()) +
                      ": only a person may use the robot's command line";
                break;
            case robo::CliResult::DenyStopped: why = "a stop is latched: take control again first"; break;
            case robo::CliResult::Accept: break;
        }
        if (why.empty() && !transport_) {
            why = "no board address is configured (NO_LINK): nothing is sent to the robot";
        } else if (why.empty() && !opts_.board.serial() && !wcli_) {
            why = "the board is on UDP and its Wi-Fi CLI is not available: " + wcli_unavailable_;
        } else if (why.empty() && (!have_t_ || now - last_beacon_ms_ >= kNoLinkMs)) {
            why = have_t_ ? "no beacon from the board for " + std::to_string(now - last_beacon_ms_) + " ms (NO_LINK)"
                          : std::string("no beacon from the board yet (NO_LINK)");
        }
        if (why.empty()) {
            const std::string problem = cliLineProblem(in.text());
            if (!problem.empty()) why = "not a line for the board's CLI: " + problem;
        }
        if (why.empty()) {
            const std::string secret = cliSecret(in.text());
            if (!secret.empty()) {
                why = "a secret (" + secret + "): type it on the USB tether; a line on the bus is recorded";
            }
        }
        if (why.empty() && opts_.board.serial()) {
            // A line on the UART is a tether line: no `run`, and while the robot runs only status reads (the
            // board's Wi-Fi CLI applies the same to its own lines). The beacon is fresh: checked above.
            const bool running = armed_ || last_t_.state != LinkState::kBench;
            const std::string problem = cliModeProblem(in.text(), running);
            if (!problem.empty()) {
                why = problem + (running ? std::string(" (L=") + (armed_ ? "1" : "0") + ", mode " +
                                               stateName(last_t_.state) + ")"
                                         : std::string());
            }
        }
        if (why.empty() && !cli_rate_.allow(now)) {
            why = "more than " + std::to_string(kCliLinesPerWindow) + " lines in " + std::to_string(kCliWindowMs) +
                  " ms";
        }
        std::string err;
        WcliClient::Io io;
        if (why.empty() && opts_.board.serial() && !transport_->sendCliLine(in.text(), err)) {
            why = "not sent: " + err;
        } else if (why.empty() && !opts_.board.serial() && wcli_ &&
                   !wcli_->submit({in.text(), in.controller_id(), in.line_seq()}, now, nonce(), io)) {
            why = std::to_string(wcli_->waiting()) + " lines are already waiting for the board's Wi-Fi CLI";
        }
        if (!why.empty()) {
            ++cli_denied_;
            event(pb::SEVERITY_WARNING, "CLI_DENIED", who + ": " + why);
            return;
        }
        ++cli_relayed_;
        cli_last_controller_ = in.controller_id();
        cli_last_seq_ = in.line_seq();
        log("cli from " + who + ": " + in.text());
        publishCliOut(in.text(), true);
        if (wcli_) flushWcli(io);
    }

    // ---- timers ----

    int64_t nextDeadline(int64_t now) const {
        int64_t d = std::min({next_info_ms_, next_control_ms_, lease_.deadline_ms(), next_stats_ms_,
                              seqr_.deadline()});
        const int64_t silent_since = have_t_ ? last_beacon_ms_ : start_ms_;
        d = std::min(d, std::max(silent_since + kNoLinkMs, next_no_link_ms_));
        if (transport_ && !armed_ && !estop_) {
            d = std::min(d, std::max(silent_since + kRegisterMs,
                                     last_frame_ms_ < 0 ? 0 : last_frame_ms_ + kRegisterMs));
        }
        if (transport_ && armed_) d = std::min(d, std::max(silent_since, last_frame_ms_) + opts_.arm_silent_ms);
        if (home_.active()) {
            d = std::min(d, home_.startMs() + opts_.home_timeout_ms);
            if (!home_.sawVerdict()) d = std::min(d, home_.startMs() + kHomeAnswerMs);
        }
        if (!ready_sent_) d = std::min(d, now + kReadyPollMs);
        if (wcli_ && wcli_->active()) d = std::min(d, now + WcliClient::kTickMs);
        return std::max(d, now);
    }

    bool eventHeard() {
        zenoh::ZResult err = 0;
        const auto status = need(pub_event_).get_matching_status(&err);
        return err == 0 && status.matching;
    }

    void periodic(int64_t now) {
        if (home_.noAnswer(now)) {
            log("no home verdict " + std::to_string(kHomeAnswerMs) +
                " ms after the request: the frames may not have arrived, or the firmware predates HOME");
        }
        if (home_.onTick(now, opts_.home_timeout_ms) == HomeWatch::Outcome::TimedOut) {
            event(pb::SEVERITY_WARNING, "HOME_TIMEOUT",
                  "not home after " + std::to_string(opts_.home_timeout_ms) + " ms: " +
                      (home_.sawVerdict() ? std::string("last verdict ") + armResultName(home_.lastVerdict())
                                          : std::string("no verdict")));
        }
        if (!ready_sent_ && (eventHeard() || now - start_ms_ >= kReadyWaitMs)) {
            ready_sent_ = true;
            event(pb::SEVERITY_INFO, "READY", std::string("bipedd ") + version() + " on " + hostname_);
            if (!transport_) {
                event(pb::SEVERITY_WARNING, "NO_BOARD",
                      "no board address is configured (--board, or board_host in /etc/biped.conf): "
                      "nothing is sent to the robot");
            }
        }
        // ARM held and nothing heard or sent for the arm-silence time: the robot, if alive, is limp
        // by its own watchdog. Drop the level and send nothing; registration (ARM low) follows.
        if (transport_ && armSilent(armed_, start_ms_, have_t_ ? last_beacon_ms_ : -1, last_frame_ms_, now,
                                    opts_.arm_silent_ms)) {
            const int64_t heard = std::max(have_t_ ? last_beacon_ms_ : start_ms_, last_frame_ms_);
            estop_ = false;
            setArmed(false, now,
                     "no beacon and no command for " + std::to_string(now - heard) +
                         " ms: the robot is taken as limp (its watchdog relaxes it after " +
                         fmt(linkproto::kRelaxMs) + " ms)");
        }
        if (registrationDue(transport_ != nullptr, !armed_ && !estop_, seqr_.busy(), start_ms_,
                            have_t_ ? last_beacon_ms_ : -1, last_frame_ms_, now)) {
            commit(now);
            sendFrame(kFrameRegister, standFrame(armed_, estop_, false), now);
            last_frame_ms_ = now;   // a failed send waits its 2 s too
        }
        const int64_t silent_since = have_t_ ? last_beacon_ms_ : start_ms_;
        if (now - silent_since >= kNoLinkMs && now >= next_no_link_ms_) {
            if (transport_ && !no_link_reported_) {
                no_link_reported_ = true;
                event(pb::SEVERITY_WARNING, "NO_LINK",
                      have_t_ ? "no beacon from " + opts_.board.str() + " for " + std::to_string(now - last_beacon_ms_) + " ms"
                              : "no beacon from " + opts_.board.str() + " yet");
            }
            publishState(now, false);
            next_no_link_ms_ = now + kNoLinkPeriodMs;
        }
        if (now >= next_info_ms_) {
            publishInfo();
            next_info_ms_ = now + kInfoPeriodMs;
        }
        if (lease_.version() != control_version_ || now >= next_control_ms_) publishControl();
        if (now >= next_stats_ms_) {
            next_stats_ms_ = now + kStatsLogMs;
            logStats();
        }
    }

    void logStats() {
        std::string s = "frames";
        for (size_t k = 0; k < kFrameKinds; ++k) s += std::string(" ") + kFrameKindNames[k] + " " + std::to_string(sent_[k]);
        s += ", send errors " + std::to_string(send_errors_) + "; beacons " + std::to_string(beacons_) +
             ", bad datagrams: length " + std::to_string(bad_[1]) + " magic " + std::to_string(bad_[2]) +
             " version " + std::to_string(bad_[3]) + " crc " + std::to_string(bad_[4]) + " state " +
             std::to_string(bad_[5]) + " sender " + std::to_string(bad_sender_) + "; intents relayed " +
             std::to_string(relayed_) + ", dropped " + std::to_string(lease_.dropped()) +
             ", dropped while homing " + std::to_string(dropped_homing_) + ", unknown channels " +
             std::to_string(unknown_channels_) + "; cli lines relayed " + std::to_string(cli_relayed_) +
             ", denied " + std::to_string(cli_denied_) + ", out " + std::to_string(cli_out_) +
             "; flight received " + std::to_string(flight_received_) + ", published " +
             std::to_string(flight_published_) + ", dropped size " + std::to_string(flight_bad_size_) + " sender " +
             std::to_string(flight_bad_sender_) + " publish " + std::to_string(flight_publish_failed_);
        if (leg_poses_ > 0) s += "; leg poses " + std::to_string(leg_poses_);
        if (wcli_) {
            s += "; wifi cli bad datagrams " + std::to_string(wcli_->badDatagrams()) + ", lost chunks " +
                 std::to_string(wcli_->lostChunks());
        }
        log(s);
    }

    Options opts_;
    std::unique_ptr<Transport> transport_;
    std::unique_ptr<Transport> wcli_port_;
    std::string wcli_unavailable_;
    std::optional<WcliClient> wcli_;
    std::string last_wcli_error_;
    std::unique_ptr<FlightSocket> flight_;
    std::string flight_off_;
    std::random_device rng_;
    zenoh::Session session_;
    std::string listen_;
    std::string hostname_;
    std::optional<zenoh::Publisher> pub_info_, pub_state_, pub_event_, pub_control_, pub_cli_out_, pub_flight_;

    // The publishers are declared once the session is up, before anything publishes.
    static zenoh::Publisher& need(std::optional<zenoh::Publisher>& p) {
        if (!p) throw std::logic_error("bipedd: publishing before the publishers are declared");
        return *p;
    }

    robo::ControlLease lease_;
    int wake_[2] = {-1, -1};
    std::mutex inbox_mu_;
    std::deque<Item> inbox_;

    uint64_t seq_info_ = 0, seq_state_ = 0, seq_event_ = 0, seq_control_ = 0, seq_cli_out_ = 0, seq_flight_ = 0;
    uint64_t control_version_ = ~uint64_t{0};
    int64_t held_since_ns_ = 0;

    // the link
    uint32_t seq_ = 0;
    bool committed_ = false;
    bool armed_ = false;
    bool estop_ = false;
    int64_t armed_since_ms_ = 0;
    IntentState intent_;
    Sequencer seqr_;
    HomeWatch home_;
    BeaconTracker tracker_;
    HaltWatch halt_;
    Telemetry last_t_;
    bool have_t_ = false;
    int64_t last_beacon_ms_ = -1;
    int64_t last_frame_ms_ = -1;
    bool no_link_reported_ = false;
    uint64_t last_intent_seq_ = 0;
    std::string last_send_error_;
    bool said_unknown_ = false;

    // counts
    std::array<uint64_t, kFrameKinds> sent_{};
    std::array<uint64_t, 6> bad_{};   // by linkproto::Err
    uint64_t bad_sender_ = 0, beacons_ = 0, send_errors_ = 0;
    uint64_t leg_poses_ = 0;
    uint32_t leg_epoch_ = 0;
    uint64_t relayed_ = 0, dropped_homing_ = 0, unknown_channels_ = 0;
    uint64_t cli_relayed_ = 0, cli_denied_ = 0, cli_out_ = 0;
    int64_t wifi_log_window_ms_ = -10000;
    int wifi_logged_ = 0;
    uint64_t wifi_log_dropped_ = 0;

    // the board's flight records
    uint64_t flight_received_ = 0, flight_published_ = 0, flight_bad_size_ = 0, flight_bad_sender_ = 0,
             flight_publish_failed_ = 0;
    FlightSenders flight_senders_, flight_refused_;
    std::string flight_last_sender_;

    // the board's command line
    CliRate cli_rate_;
    std::string cli_last_controller_;   // the latest line relayed: CliOutput's loose correlation
    uint64_t cli_last_seq_ = 0;

    bool ready_sent_ = false;
    int64_t start_ms_ = 0;
    int64_t next_info_ms_ = 0;
    int64_t next_control_ms_ = 0;
    int64_t next_no_link_ms_ = 0;
    int64_t next_stats_ms_ = 0;
};

}  // namespace

int run(const Options& opts) {
    try {
        InstanceLock lock;
        std::unique_ptr<Transport> transport;
        if (opts.board.configured()) {
            const std::string path =
                runtimeDir() + "/" +
                (opts.board.serial() ? serialLockName(opts.board.uart) : lockName(opts.board.host, opts.board.port));
            std::string err;
            if (!lock.acquire(path, err)) {
                log(err);
                return 1;
            }
            transport = opts.board.serial() ? openSerial(opts.board.uart, [](const std::string& s) { log(s); }, err)
                                            : openUdp(opts.board.host, opts.board.port, opts.tlm_port, err);
            if (!transport) {
                log(err);
                return 1;
            }
        }
        // CLI lines for a board on UDP go to its Wi-Fi CLI, with the key from the conf file. Without one, or
        // when the key or the port cannot be had, bipedd runs and refuses those lines, saying why.
        std::unique_ptr<Transport> wcli_port;
        std::string wcli_unavailable;
        uint8_t key[kWcliKeyLen] = {};
        if (opts.board.configured() && !opts.board.serial()) {
            std::string err;
            if (opts.wcli_key_file.empty()) {
                wcli_unavailable = "no Wi-Fi CLI key (wcli_key_file in /etc/biped.conf)";
            } else if (!readKeyFile(opts.wcli_key_file, key, err)) {
                wcli_unavailable = err;
            } else {
                wcli_port = openUdp(opts.board.host, opts.wcli_port, 0, err);
                if (!wcli_port) wcli_unavailable = "no socket for the Wi-Fi CLI: " + err;
            }
            if (!wcli_unavailable.empty()) log("CLI lines to the board are refused: " + wcli_unavailable);
        }
        const uint8_t* wcli_key = wcli_port ? key : nullptr;
        // The board's flight records: a socket of their own. One that cannot be bound (a flight collector on this
        // machine) leaves bipedd running without it, saying why.
        std::string flight_off;
        std::unique_ptr<FlightSocket> flight = FlightSocket::open(opts.flight_plan, flight_off);
        if (!flight && opts.flight_plan.on) flight_off = "off (" + flight_off + ")";
        Adapter adapter(opts, std::move(transport), robo::bus::open_adapter_session(), std::move(wcli_port), wcli_key,
                        wcli_unavailable, std::move(flight), flight_off);
        std::fill(std::begin(key), std::end(key), uint8_t{0});
        return adapter.run();
    } catch (const std::exception& e) {
        log(std::string("fatal: ") + e.what());
        return 1;
    }
}

}  // namespace bipedd
