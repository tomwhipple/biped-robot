// The leg odometry's runtime half: the one live estimator, its published pose and its cost. The contract
// is leg_odom.h. Compiled only with BIMO_LEG_ODOM (main/CMakeLists.txt).
#include "leg_odom.h"

#include <stdio.h>

#include <atomic>

#include "esp_timer.h"
#include "flight_rec.h"
#include "leg_odom_feed.h"
#include "timesync.h"

namespace robot {
namespace odom {
namespace {

// The ticking loop's own state. One writer at a time (leg_odom.h); the handover is the seq_cst store and
// load of g_ctrl_owns_bus / g_mode_request, which also makes the last writer's values visible to the next.
Feed g_feed;
uint32_t g_resets_seen = 0;
uint64_t g_sum_us[kLoops] = {};
int64_t g_next_event_us = 0;

// Published by that loop, read by the link's tasks.
SampleSlot g_sample;
// Written by the CLI, read by the tether's task.
std::atomic<bool> g_tether{false};

// Published by that loop, read by the CLI.
std::atomic<float> g_x{0.0f}, g_y{0.0f}, g_yaw{0.0f}, g_share{0.5f};
std::atomic<uint32_t> g_ticks{0}, g_held{0};
std::atomic<uint32_t> g_cost_n[kLoops], g_cost_max[kLoops];
std::atomic<float> g_cost_mean[kLoops];
// Written by the CLI only.
std::atomic<uint32_t> g_resets{0};
// Written by the ticking loop: the request it last applied.
std::atomic<uint32_t> g_resets_done{0};

constexpr int64_t kEventPeriodUs = 100000;

long scaled(float v, float k) { return lrintf(v * k); }

// 10 Hz into the flight record, next to the ticks that hold the same inputs. Integers only: newlib's
// float printf allocates, and this runs on the control tick.
void recordPose(Loop loop, const legodom::Pose& p) {
    if (!flight::enabled()) return;
    char text[80];
    snprintf(text, sizeof text, "yaw_urad %ld share_pm %ld ticks %lu held %lu", scaled(p.yaw, 1e6f),
             scaled(g_feed.odom().share(), 1e3f), static_cast<unsigned long>(g_feed.ticks()),
             static_cast<unsigned long>(g_feed.held()));
    const int32_t x_um = static_cast<int32_t>(scaled(p.x, 1e6f));
    const int32_t y_um = static_cast<int32_t>(scaled(p.y, 1e6f));
    if (loop == Loop::kCtrl) {
        flight::ctrlEvent(flightrec::Ev::kOdom, text, x_um, y_um);
    } else {
        flight::event(flightrec::Ev::kOdom, text, x_um, y_um);
    }
}

}  // namespace

void tick(Loop loop, int64_t t0_us, const Reading& r) {
    const int64_t t_in = esp_timer_get_time();
    const int l = static_cast<int>(loop);
    const uint32_t resets = g_resets.load();
    if (resets != g_resets_seen) {
        g_resets_seen = resets;
        g_feed.reset();
        for (int i = 0; i < kLoops; ++i) {
            g_sum_us[i] = 0;
            g_cost_n[i].store(0);
            g_cost_max[i].store(0);
            g_cost_mean[i].store(0.0f);
        }
        g_resets_done.store(resets);
    }
    const legodom::Pose& p = g_feed.tick(r, t0_us);
    g_sample.publish(g_feed.sample());
    g_x.store(p.x);
    g_y.store(p.y);
    g_yaw.store(p.yaw);
    g_share.store(g_feed.odom().share());
    g_ticks.store(g_feed.ticks());
    g_held.store(g_feed.held());
    if (t0_us >= g_next_event_us) {
        g_next_event_us = t0_us + kEventPeriodUs;
        recordPose(loop, p);
    }
    const uint32_t took = static_cast<uint32_t>(esp_timer_get_time() - t_in);
    const uint32_t n = g_cost_n[l].load() + 1;
    g_sum_us[l] += took;
    g_cost_n[l].store(n);
    g_cost_mean[l].store(static_cast<float>(g_sum_us[l]) / static_cast<float>(n));
    if (took > g_cost_max[l].load()) g_cost_max[l].store(took);
}

void getStatus(Status& out) {
    out.x = g_x.load();
    out.y = g_y.load();
    out.yaw = g_yaw.load();
    out.share = g_share.load();
    out.ticks = g_ticks.load();
    out.held = g_held.load();
    out.reset_pending = g_resets.load() != g_resets_done.load();
    for (int i = 0; i < kLoops; ++i) {
        out.cost[i].n = g_cost_n[i].load();
        out.cost[i].max_us = g_cost_max[i].load();
        out.cost[i].mean_us = g_cost_mean[i].load();
    }
}

void requestReset() { g_resets.fetch_add(1); }

size_t linkFrame(uint8_t* out, int64_t now_us) {
    flight::Status rec;
    flight::getStatus(rec);
    Sample s;
    // boot_id 0: the board is still starting (app_main starts the link's tasks before the recorder)
    if (rec.boot_id == 0 || !g_sample.read(s)) return 0;
    return linkproto::encodeLegPose(out, linkPose(s, rec.boot_id, now_us, timeFromBootUs(s.t_us)));
}

void setTether(bool on) { g_tether.store(on); }
bool tether() { return g_tether.load(); }

Cost timeTicks(int n) {
    Feed feed;
    const obs::Calibration cal;
    int bus[legodom::kNumJoints];
    bool ok[legodom::kNumJoints];
    scsbus::Feedback fb[legodom::kNumJoints] = {};
    for (int b = 0; b < legodom::kNumJoints; ++b) {
        bus[b] = b;
        ok[b] = true;
    }
    Reading r;
    r.nfit = legodom::kNumJoints;
    r.fit_bus = bus;
    r.fb = fb;
    r.ok = ok;
    r.cal = &cal;
    r.imu_valid = true;
    Cost c;
    uint32_t sum = 0;
    for (int k = 0; k < n; ++k) {
        // Every joint off zero and moving, the body leaning and turning: no shortcut in sinf / cosf / atan2f.
        for (int b = 0; b < legodom::kNumJoints; ++b) {
            // cppcheck-suppress unreadVariable -- read by feed.tick() through r.fb
            fb[b].position = 2048 + (b % 2 ? -1 : 1) * (60 + 11 * b + (7 * k) % 90);
            // cppcheck-suppress unreadVariable -- as above
            fb[b].load = 40 + k % 50;
        }
        const float a = 0.01f * static_cast<float>(k + 1);
        const float len = sqrtf(1.0f + 2.0f * 0.02f * 0.02f + a * a);
        const float quat[4] = {1.0f / len, 0.02f / len, 0.02f / len, a / len};
        r.quat = quat;
        const int64_t t0 = esp_timer_get_time();
        feed.tick(r);
        const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - t0);
        sum += us;
        if (us > c.max_us) c.max_us = us;
        ++c.n;
    }
    // Held ticks are cheap ones: a bench that held any would flatter the number.
    if (feed.held() != 0) return Cost{};
    if (c.n > 0) c.mean_us = static_cast<float>(sum) / static_cast<float>(c.n);
    return c;
}

}  // namespace odom
}  // namespace robot
