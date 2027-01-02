// Boot: bring up the hardware, create the three tasks, then get out of the way.
//
// Everything that will ever be allocated is allocated here, before any task
// runs (firmware-design section 2: no heap after init). The board comes up in
// bench mode with torque off -- a powered board must not move because nobody
// told it not to.
#include <string.h>

#include "bench_loop.h"
#include "board.h"
#include "cli.h"
#include "ctrl_task.h"
#include "imu_sampler.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "imu/imu.h"
#include "imu/qmi8658.h"
#include "link_task.h"
#include "nvs_flash.h"

#include "cal_store.h"
#include "flight_rec.h"
#include "pack_sense.h"
#include "policy/mlp.h"
#include "power_rail.h"
#include "scs_port_idf.h"
#include "obs/assembler.h"
#include "shared.h"
#include "walkref/deployed.h"
#include "wifi_link.h"
#include "wifi_cli.h"

namespace robot {

// -- the shared state declared in shared.h ---------------------------------
std::atomic<Mode> g_mode_request{Mode::kBench};
std::atomic<bool> g_ctrl_owns_bus{false};
std::atomic<uint32_t> g_link_arm_edges{0};
std::atomic<uint32_t> g_link_home_edges{0};
std::atomic<uint32_t> g_armed_falls{0};
std::atomic<float> g_armed_fall_tilt_deg{0.0f};
std::atomic<uint32_t> g_armed_fall_imu_ms{0};
std::atomic<uint32_t> g_getup_notes{0};
std::atomic<uint8_t> g_getup_note{0};
std::atomic<float> g_getup_off_deg{0.0f};
std::atomic<int> g_getup_joints_off{0};
WalkRefStatus g_walkref;
std::atomic<uint32_t> g_armed_holds{0};
std::atomic<uint32_t> g_flail_walk_recovers{0};
std::atomic<uint8_t> g_flail_walk_trip{0};
std::atomic<float> g_flail_walk_value{0.0f};
std::atomic<uint8_t> g_armed_hold_trip{0};
std::atomic<float> g_armed_hold_value{0.0f};
std::atomic<int> g_armed_hold_joint{-1};
std::atomic<bool> g_armed_hold_torque{false};
std::atomic<bool> g_flail_on{true};
std::atomic<uint32_t> g_flail_stop_grace_ms{0};
std::atomic<bool> g_heading_on{true};
std::atomic<bool> g_ptrim_on{false};
std::atomic<bool> g_imu_bias_online{true};
std::atomic<bool> g_imu_bias_allow{false};
std::atomic<float> g_ptrim_kp{0.25f}, g_ptrim_ki{1.0f};
std::atomic<float> g_ptrim_tl{0.0f}, g_ptrim_tr{0.0f};
std::atomic<float> g_ptrim_hike{0.0f};
std::atomic<uint8_t> g_ptrim_state{0};
std::atomic<char> g_ptrim_side{0};
std::atomic<float> g_heading_k{1.0f};
std::atomic<float> g_heading_err{0.0f};
std::atomic<float> g_heading_corr{0.0f};
std::atomic<uint32_t> g_op_stops{0};
std::atomic<uint32_t> g_op_estops{0};
std::atomic<uint16_t> g_pack_mv{0};
std::atomic<uint32_t> g_pack_reads{0};
std::atomic<bool> g_pack_guard_on{true};
std::atomic<bool> g_pack_guarding{false};
std::atomic<uint32_t> g_batt_reset_req{0};

bool takeOperatorStop(const linkproto::Command& cmd) {
    if (!cmd.stop()) return false;
    if (cmd.estop()) g_op_estops.fetch_add(1);   // before g_op_stops: shared.h
    g_op_stops.fetch_add(1);
    return true;
}
std::atomic<bool> g_link_arm_level{false};
std::atomic<uint8_t> g_arm_result{
    static_cast<uint8_t>(linkproto::ArmResult::kNone)};
std::atomic<float> g_shape_hz{walkref::kBootShaperHz};       // obs::kShaperPoleHz, or as trained
// Limiter off at boot (vmax 0); amax / jmax hold the proposed values so a
// bare `limit <vmax>` has a sane rest of the config.
std::atomic<float> g_limit_vmax{0.0f};
std::atomic<float> g_limit_amax{obs::kLimitAmaxDeg};
std::atomic<float> g_limit_jmax{obs::kLimitJmaxDeg};
std::atomic<uint8_t> g_stand_clock{static_cast<uint8_t>(walkref::kBootStandClock)};   // kRun, or as trained
// The kCoast target. pi/2, measured on the robot 2026-11-02 (walk16_act, fast servos):
// pi/2 draws 0.88-1.11 W, pi 1.49-1.65 W (the sim's ranking does not hold); see
// experiments/policy/stand-still/2026-11-02-stand-still.md.
std::atomic<float> g_stand_phase{walkref::kBootStandPhase};
std::atomic<uint32_t> g_obs_freeze{0};
std::atomic<float> g_obs_gyro_gain{1.0f};
QueueHandle_t g_cmd_mailbox = nullptr;
TelemetrySnapshot g_telemetry;
ObsDump g_obs_dump;
JointPose g_joint_pose;
scsbus::Bus* g_bus = nullptr;

namespace {
constexpr const char* kTag = "bimo";

// Statically constructed, never freed.
IdfPort g_port(board::kServoUart, board::kServoTx, board::kServoRx,
               board::kServoBaud);
scsbus::Bus g_bus_obj(g_port);

// The real part is the QMI8658C on the board itself. The stub stays as the
// fallback and is not vestigial: if the IMU does not answer -- unpopulated
// bus, a wiring fault, a board revision that moved it -- the loop still runs
// end to end reporting level and still, which is exactly what bench work
// needs. What must NOT happen is a robot that boots believing a dead sensor,
// so which one is live is logged at boot and reported by `imu`, and an arm on
// the stub is refused unless forced (`run stub force`, cli.cpp armRefused).
imu::Qmi8658Imu g_qmi(imu::Qmi8658Imu::Config{
    board::kI2cSda, board::kI2cScl, static_cast<uint32_t>(board::kI2cHz),
    board::kImuAddr, true, 8, 1024});
imu::StubImu g_stub;
imu::Imu* g_imu = nullptr;
// The online stand-still gyro bias (fusion.h StillBias), fed by the driver on every read.
imu::StillBias g_still_bias;

}  // namespace

// `imu reinit` (cli.cpp): recover + re-init the QMI at runtime. The sampler
// task and ctrl hold g_imu; if we booted on the stub, swap the pointer once
// the real sensor answers (the sampler dereferences it every 4 ms, so the
// swap is a single aligned pointer store).
// Bias, mount and per-axis gyro scale from NVS onto the live QMI. Called at
// boot when the part answered, and again from imuReinitLive(): a boot that
// fell back to the stub never applied them, and a later `imu reinit` used
// to bring the sensor back UNCALIBRATED (2026-09-03: bias 0, mount identity,
// 27 deg/s of raw x offset straight into the filter) with nothing but the
// `imu` status line to say so.
void applyImuCalFromNvs() {
    float bias[3] = {0.0f, 0.0f, 0.0f};
    float mount[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    {
        float gs[3];
        if (imuGyroScaleLoad(gs)) g_qmi.setGyroScale(gs);
    }
    g_imu_cal_from_nvs = imuCalLoad(bias, mount);
    if (g_imu_cal_from_nvs) {
        g_qmi.setBias(bias);
        imu::Mount m;
        m.w = mount[0]; m.x = mount[1]; m.y = mount[2]; m.z = mount[3];
        g_qmi.setMount(m);
    }
}

bool imuReinitLive() {
    // reinit() deletes the I2C bus; the INA219's device handle on it goes first
    // (pack_sense.h), under the bus lock. Should the driver refuse, the bus is
    // left alone: deleting it would leave that handle dangling.
    if (!packSenseDetach()) return false;
    const bool ok = g_qmi.reinit();
    if (ok) {
        applyImuCalFromNvs();      // first: the first read aligns the attitude, in the mount's frame
        g_imu = &g_qmi;
        imuSamplerSetSource(g_qmi);
    }
    return ok;
}

bool g_imu_cal_from_nvs = false;


// Exposed for the bring-up CLI; null while the loop is on the stub.
imu::Qmi8658Imu* onboardImu() {
    return (g_imu == static_cast<imu::Imu*>(&g_qmi)) ? &g_qmi : nullptr;
}

// The board's I2C bus, whether or not the IMU answered (shared.h).
imu::Qmi8658Imu& boardI2c() { return g_qmi; }

namespace {

bool initHostUart() {
    uart_config_t cfg = {};
    cfg.baud_rate = board::kHostBaud;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    if (uart_param_config(board::kHostUart, &cfg) != ESP_OK) return false;
    // TX 512: benchloop/paced_tx.h (the tether text's pacing) is worked out for it.
    return uart_driver_install(board::kHostUart, 512, 512, 0, nullptr, 0) ==
           ESP_OK;
}

}  // namespace
}  // namespace robot

extern "C" void app_main(void) {
    using namespace robot;

    // Before anything else: IO16 low (main/power_rail.h).
    if constexpr (rail::kFitted) rail::boot();

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    if (!initHostUart()) {
        ESP_LOGE(kTag, "UART0 init failed");
        return;
    }
    // The tether carries binary link frames as well as CLI text, and IDF's
    // logger writes to the same UART. Keep logs for the boot sequence, then
    // silence them so nothing interleaves with a telemetry frame.
    if (!g_port.begin()) {
        ESP_LOGE(kTag, "servo UART1 init failed");
        return;
    }
    g_bus = &g_bus_obj;

    // before the NVS bias goes on: setBias() re-seeds the online estimate from it
    g_qmi.setOnlineBias(&g_still_bias, &g_imu_bias_allow);
    const bool imu_ok = g_qmi.init();
    g_imu = imu_ok ? static_cast<imu::Imu*>(&g_qmi)
                   : static_cast<imu::Imu*>(&g_stub);
    if (!imu_ok) g_stub.init();

    // Gyro bias and the mounting rotation, both from NVS. Neither has a safe
    // default: an uncalibrated bias parks the attitude estimate tens of
    // degrees off (see cal_store.h), and an identity mount is only right if
    // the board happens to lie flat, which on this robot it does not. So a
    // missing blob is REPORTED, not papered over -- `imu` shows it too.
    if (imu_ok) applyImuCalFromNvs();

    // Restore servo calibration before anything can command a position. A
    // missing blob is the normal first-boot path -- defaults (zero 2048,
    // dir +1) are what a freshly "Set Middle Position"-ed servo gives you --
    // but `cal` reports which of the two you are running on, because the
    // difference is invisible until a leg moves the wrong way.
    g_cal_from_nvs = calLoad(calibration());
    const char* cal_how = g_cal_from_nvs ? "restored from NVS" : "DEFAULTS";
    if (!g_cal_from_nvs && calMigrateV3(calibration())) {
        // v3 -> v4, automatically: the legs and the neck exactly as stored;
        // the arms' rows were in their home frame, not the plant's, so they
        // are kept but NOT FITTED, and nothing drives them until `cal set`
        // types a plant-frame row in (cal_store.h, docs/servo-map.md 3.2).
        g_cal_from_nvs = true;
        cal_how = "migrated v3 -> v4 (arms not fitted until re-calibrated "
                  "in the plant frame, #368)";
    }
    if (!g_cal_from_nvs && calMigrateV2(calibration())) {
        // v2 -> v4, automatically and exactly: a v2 blob proves its servo
        // map, so each servo's zero and direction land on its bus joint,
        // the prototype's ten joints fitted, the rest absent (cal_store.h). Re-saved as v4.
        g_cal_from_nvs = true;
        cal_how = "migrated v2 -> v4 (the prototype's 10 joints fitted)";
    }
    if (!g_cal_from_nvs && calMigrateV1(calibration())) {
        // v1 -> v4, automatically and safely: a v1 blob that exactly matches
        // the compiled as-built table (asbuilt_cal.h, the servo-map.md
        // measurement) IS that measurement, so it migrates without an
        // operator; anything else stays rejected and `run` refuses.
        g_cal_from_nvs = true;
        cal_how = "migrated v1 -> v4 (matched as-built table)";
    }
    // Uncalibrated: the defaults (2048, +1) are no plant-frame arm row, so
    // the arms start NOT FITTED (the legs and the neck stay as before).
    if (!g_cal_from_nvs) calUnfitArms(calibration());

    // Bench mode, torque off: docs/wiring.md's bring-up order starts with a
    // released bus, and a board that wakes up holding a pose is a board that
    // cooks servos while you are still plugging things in.
    g_bus->torqueEnable(scsbus::kBroadcastId, false);

    // The boot checks print through the CLI's sink, onto the log.
    const cli::Sink warn = [](const char* line) {
        char buf[160];
        size_t n = strlen(line);
        if (n >= sizeof buf) n = sizeof buf - 1;
        memcpy(buf, line, n);
        while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r')) --n;
        buf[n] = 0;
        ESP_LOGW(kTag, "%s", buf);
    };

    // Plan B gain gate, boot half: registers 21/22 of every driven servo
    // against main/servo_gains.h. Reads only. A mismatch (or a servo that
    // does not answer -- e.g. the pack is not connected yet) is logged here
    // and put on the BENCH beacon; `run` re-reads before every arm.
    // On power lite the servos are unpowered at boot, so there is nothing to read:
    // a silent servo here would put a false kRefusedGains on the beacon. The check
    // that counts is the arm's, which runs with the rail up.
    bool gains_ok = true;
    if constexpr (!rail::kFitted) gains_ok = cli::bootGainCheck(warn);

    ESP_LOGI(kTag, "cal: %s, %d of %d bus servos fitted", cal_how,
             fittedBusJoints(calibration(), nullptr, nullptr),
             obs::kNumBusJoints);
    // A restored or migrated calibration is used as stored; one whose joint
    // crosses the encoder's seam (cal_guard.h) is named here.
    if (!cli::bootCalCheck(warn)) {
        ESP_LOGW(kTag, "cal: `home` and `run` will REFUSE until the joint(s) above are "
                 "re-zeroed (`middle`, `cal zero`, `cal save`)");
    }
    if constexpr (rail::kFitted) {
        ESP_LOGI(kTag, "power lite: rail off; gains are checked at the arm, with the rail up");
    } else {
        ESP_LOGI(kTag, "gains: %s", gains_ok ? "every servo at its expected P/D"
                                              : "NOT verified -- `run` will refuse "
                                                "until `gains` is clean");
    }
    ESP_LOGI(kTag, "imu: %s, cal %s", g_imu->name(),
             g_imu_cal_from_nvs ? "from NVS" : "MISSING (run `imu bias`)");
    if (!imu_ok) ESP_LOGW(kTag, "imu: NO IMU answered -- `run` will REFUSE: `imu reinit`");
    // cppcheck-suppress knownConditionTrueFalse -- generated per build
    ESP_LOGI(kTag, "bus %d baud on GPIO %d/%d, %d joints, obs %d, "
             "policy %s%s [%s, profile %s]",
             board::kServoBaud, static_cast<int>(board::kServoTx),
             static_cast<int>(board::kServoRx), obs::kNumJoints, obs::kObsDim,
             policy::kWeightsArePlaceholder ? "PLACEHOLDER " : "",
             obs::kRunName, obs::kPlantXml,
             obs::kPolicyProfile[0] ? obs::kPolicyProfile : "deployed");
    startLinkTask();

    // After startLinkTask (the mailbox must exist), before the log silence
    // (so a driver-init failure is visible on the tether). Association and
    // DHCP finish asynchronously; `wifi` reports the result.
    {
        char ssid[33], psk[65];
        const bool creds = wifiCredsLoad(ssid, sizeof ssid, psk, sizeof psk);
        ESP_LOGI(kTag, "wifi: %s%s",
                 creds ? "joining " : "no credentials (`wifi <ssid> <psk>`)",
                 creds ? ssid : "");
    }
    startWifiLink();
    // The authenticated Wi-Fi CLI (wifi_cli.h): after the CLI queue and the
    // network stack. Inert until `wcli key` has provisioned a key.
    startWifiCli();
    // The flight recorder (flight_rec.h): its NVS config and sender task.
    // Producers check enabled() themselves, so the order against the tasks
    // below does not matter; it only has to follow the WiFi bring-up.
    flight::start();
    // The bench loop's lock, stack and buffers (bench_loop.h), from the heap
    // before the policy takes what it may: the bench loop needs ~12 KB.
    bench::init();

    // The policy's boot half (policy/mlp.h init): an int8 net copies what it
    // can into internal RAM -- every byte there is a byte the 32 KB flash
    // cache does not stream each tick -- leaving kPolicyHeapReserve for
    // WiFi's dynamic buffers and `imu ring`'s window, then self-tests (MAC16 vs C, and the
    // generator's own case; a failure refuses `run`). A float net only
    // reports. After WiFi and the recorder have taken their heap, before the
    // control task can call forward().
    {
        constexpr size_t kPolicyHeapReserve = 64 * 1024 + kImuRingScratchBytes;
        constexpr uint32_t kCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        const size_t free_now = heap_caps_get_free_size(kCaps);
        policy::init([](size_t n) { return heap_caps_malloc(n, kCaps); },
                     free_now > kPolicyHeapReserve ? free_now - kPolicyHeapReserve : 0);
        const policy::Status& ps = policy::status();
        ESP_LOGI(kTag, "policy net: %s, %u B, %d/%d layers in RAM (%u B, heap was %u B), "
                 "kernel %s, self-test %s (err %.2g)",
                 ps.quantized ? "int8" : "float", static_cast<unsigned>(ps.weight_bytes),
                 ps.layers_in_ram, ps.num_layers, static_cast<unsigned>(ps.ram_bytes),
                 static_cast<unsigned>(free_now), policy::kernelName(ps.kernel),
                 !ps.selftest_ran ? "n/a" : (ps.selftest_ok ? "ok" : "FAILED"),
                 static_cast<double>(ps.selftest_err));
    }
    esp_log_level_set("*", ESP_LOG_NONE);

    startHousekeepingTask();
    // poseTick and the bench guards, off the CLI's task (#297).
    bench::startTask();
    startImuSampler(*g_imu);
    startCtrlTask(*g_imu);
}
