"""#297 (2026-11-29): the bench loop -- the track player, the pose stream, the stance trim, `balance`, the bench guards
and the bench flight record -- runs on its own FreeRTOS task (firmware/main/bench_loop.h), not between CLI lines on
the housekeeping task. One mutex, the bench lock, serialises the two; a CLI line's reply is held while the loop plays
and sent after the lock is released, so no reply that waits on I/O (wifiSay on a full client window, up to 2 s; the
tether's 512 B buffer) can delay a tick. The record is docs/design-v6/2026-11-29-posetick-task.md.

main/ only builds under ESP-IDF, so these are source-level guards on the structure. The hold and the text ring are
host-tested with threads in firmware/host/test_benchloop.cpp (`make host`)."""
import os
import re

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MAIN = os.path.join(ROOT, "firmware", "main")


def _read(name):
    with open(os.path.join(MAIN, name)) as f:
        return f.read()


def _code(src):
    """The source without its // comments (the comments may tell the history)."""
    return re.sub(r"//[^\n]*", "", src)


def _body(src, signature):
    i = src.index(signature)
    return src[i:src.index("\n}\n", i)]


LOOP = _read("bench_loop.cpp")
LOOP_H = _read("bench_loop.h")
HOUSE = _read("link_task.cpp")
CLI = _read("cli.cpp")
WCLI = _read("wifi_cli.cpp")
FREC = _read("flight_rec.cpp")
APP = _read("app_main.cpp")

# What housekeeping ran after its CLI lines until 2026-11-29, in that order (link_task.cpp at bc68b514).
TICKS = ["cli::railTick(", "cli::fallTick(", "cli::servoRamTick(", "cli::benchVbatTick(", "packSenseTick(",
         "cli::flailTick(", "cli::homeVerify(", "cli::poseTick(", "cli::recorderTick("]


def test_the_loop_task_runs_the_ticks_in_the_old_order_under_the_lock():
    task = _code(_body(LOOP, "void benchTask(void*) {"))
    take = task.index("xSemaphoreTake(g_mu, portMAX_DELAY);")
    give = task.index("xSemaphoreGive(g_mu);")
    at = [task.index(t) for t in TICKS]
    assert at == sorted(at), "the tick order changed"
    assert take < at[0] and at[-1] < give, "a tick runs outside the bench lock"
    # the cadence: work, then 10 ms less the recorder's bus time (flight_rec.h TIMING)
    assert "const uint32_t rec_us = cli::recorderTick();" in task
    assert "vTaskDelay(give_back < kSleep ? kSleep - give_back : 1);" in task
    assert give < task.index("vTaskDelay(")
    assert "constexpr TickType_t kSleep = pdMS_TO_TICKS(10);" in LOOP


def test_housekeeping_no_longer_runs_a_tick_and_runs_every_line_under_the_lock():
    house = _code(_body(HOUSE, "void houseTask(void*) {"))
    for t in TICKS:
        assert t not in house, f"{t} is back on the CLI's task"
    for direct in ("cli::execute(", "cli::linkMode(", "cli::linkHome("):
        assert direct not in house, f"{direct} runs without the bench lock"
    assert "bench::runLine(line.text, &tetherSay, /*remote=*/false);" in house
    assert "bench::runLinkMode(" in house and "bench::runLinkHome(" in house
    assert "bench::drainOutput(&loopTextSay);" in house
    wexec = _code(_body(WCLI, "void wcliExecute(const char* line, uint32_t seq) {"))
    assert "cli::execute(" not in wexec and "bench::runLine(line, &wifiSay, /*remote=*/true, &wifiSayNoWait);" in wexec


def test_every_call_into_the_cli_from_another_file_holds_the_lock_or_runs_before_the_tasks():
    """cli.cpp's "housekeeping task only" state is safe because each entry takes the bench lock."""
    allowed = {
        "bench_loop.cpp": {"execute", "linkMode", "linkHome", "benchHoldsReplies", "railTick", "fallTick",
                           "servoRamTick", "benchVbatTick", "flailTick", "homeVerify", "poseTick", "recorderTick"},
        "app_main.cpp": {"bootGainCheck", "bootCalCheck"},   # boot, before any task runs (asserted below)
        "link_task.cpp": {"banner"},                 # out() only, no state
    }
    for name in sorted(os.listdir(MAIN)):
        if not name.endswith(".cpp") or name == "cli.cpp":
            continue
        calls = set(re.findall(r"\bcli::(\w+)\(", _code(_read(name))))
        calls.discard("Sink")
        extra = calls - allowed.get(name, set())
        assert not extra, f"{name} calls cli::{sorted(extra)} outside the bench lock's entry points"
    boot = _code(APP)
    assert max(boot.rindex("cli::bootGainCheck("), boot.rindex("cli::bootCalCheck(")) < boot.index(
        "startHousekeepingTask();")
    # the bodies the lock wraps
    for fn, call in (("runLine", "cli::execute(line, &heldSay, remote)"),
                     ("runLinkMode", "cli::linkMode(run, &heldSay)"),
                     ("runLinkHome", "cli::linkHome(&heldSay)")):
        body = _body(LOOP, f" {fn}(")
        assert "benchloop::runHeld(g_lock, g_held, out," in body and call in body, fn
    assert "void heldSay(const char* s) { g_held.write(s, cli::benchHoldsReplies()); }" in LOOP


def test_the_loop_never_waits_on_the_tether_or_the_wifi_client():
    code = _code(LOOP)
    for io in ("uart_write_bytes", "uartSay", "tetherSay", "houseSay", "wifiSay", "wcliAsyncOutput",
               "wcliHouseTick", "lwip_"):
        assert io not in code, f"the bench loop task calls {io}"
    say = _body(LOOP, "void loopSay(const char* s) {")
    assert "flight::outputText(s, flightrec::kChanTether);" in say and "g_text->push(s);" in say
    # housekeeping writes the loop's text where houseSay wrote it, less the recorder (the loop recorded it)
    lts = _body(HOUSE, "void loopTextSay(const char* s) {")
    assert "uartSay(s);" in lts and "wcliAsyncOutput(s);" in lts and "outputText" not in lts


def test_the_leg_odometry_ticks_inside_the_lock_and_the_cli_only_asks():
    """LEG_ODOM=1 (#88): the estimator has one writer at a time. Benched it is the loop, in recordBench (recorderTick,
    inside the lock); arming needs the lock, so ctrl cannot take over in the middle of a bench tick."""
    rb = _code(_body(FREC, "uint32_t recordBench(scsbus::Bus* bus, const BenchView& v) {"))
    assert "odom::tick(odom::Loop::kBench," in rb
    rec = _code(_body(CLI, "uint32_t recorderTick() {"))
    armed = rec.index("robot::g_ctrl_owns_bus.load()")
    assert armed < rec.index("return 0;", armed) < rec.index("robot::flight::recordBench(")
    for name in sorted(os.listdir(MAIN)):
        if name.endswith(".cpp") and name not in ("flight_rec.cpp", "ctrl_task.cpp", "leg_odom.cpp"):
            assert "odom::tick(" not in _code(_read(name)), name
    reset = _code(_read("leg_odom.cpp"))
    assert "void requestReset() { g_resets.fetch_add(1); }" in reset
    ctrl_ev = _code(_body(FREC, "void ctrlEvent(Ev code, const char* text, int32_t a, int32_t b) {"))
    assert "pushEvent(g_ring_ctrl, e);" in ctrl_ev


def test_the_stream_task_takes_the_lock_around_its_bus_transactions():
    task = _code(_body(CLI, "void streamTask(void*) {"))
    lock, unlock = task.index("robot::bench::lock();"), task.rindex("robot::bench::unlock();")
    # ctrl takes no lock: once the robot is armed the stream ends, asked inside the lock (arming holds it)
    armed = task.index("if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) {")
    left = task.index("robot::bench::unlock();")
    assert lock < armed < left < task.index("break;", left) < task.index("bus->readFeedback(")
    assert task.index("bus->readFeedback(") < task.index("bus->syncWritePositions(") < unlock
    assert task.index("vTaskDelayUntil(") > unlock, "the stream sleeps holding the bench lock"


def test_each_recorder_producer_has_its_own_ring():
    assert "void bindBenchTask() { g_bench_task = xTaskGetCurrentTaskHandle(); }" in FREC
    rb = _code(_body(FREC, "uint32_t recordBench(scsbus::Bus* bus, const BenchView& v) {"))
    assert "onBenchTask()" in rb and "pushTick(*g_ring_bench," in rb and "g_ring_house" not in rb
    ev = _code(_body(FREC, "void event(Ev code, const char* text, int32_t a, int32_t b) {"))
    assert "producer()" in ev and "pushEvent(*pr->ring, e);" in ev and "static " not in ev
    out = _code(_body(FREC, "void outputText(const char* text, int32_t chan) {"))
    assert "producer()" in out and "static " not in out
    # a long reply is let out of housekeeping's 16 slots; the bench loop never sleeps here
    assert "if (++lines % 8 == 0 && pr == &g_prod_house) {" in out and out.count("vTaskDelay(") == 1
    sender = _code(_body(FREC, "void senderTask(void*) {"))
    assert "drain(*g_ring_bench, sock)" in sender
    assert "flight::bindBenchTask();" in _body(LOOP, "void benchTask(void*) {")


def test_core_priority_and_stack_are_the_documented_ones():
    assert "constexpr UBaseType_t kPriority = 3;" in LOOP and "constexpr BaseType_t kCore = 1;" in LOOP
    assert "constexpr uint32_t kStackBytes = 8192;" in LOOP
    assert 'xTaskCreateStaticPinnedToCore(benchTask, "benchloop", kStackBytes, nullptr,' in LOOP
    # below ctrl (core 1, configMAX_PRIORITIES - 2); above housekeeping (2). Every task that waits on the bench lock
    # is at 3 at most, so housekeeping (the holder, core 0) never inherits more than 3: below the IMU sampler (4)
    # and the link tasks (5).
    ctrl = _read("ctrl_task.cpp")
    assert "configMAX_PRIORITIES - 2" in ctrl and '"stream", 4096, nullptr, 3, nullptr, 1)' in CLI
    assert '"housekeeping", kHouseStackWords,\n                                  nullptr, 2,' in HOUSE
    doc = open(os.path.join(ROOT, "docs", "firmware-design.md")).read()
    assert "| `benchloop` | 1 | 3 |" in doc
    assert "core 1, priority 3, 8 KB stack" in LOOP_H
    # created at boot: buffers before the policy's heap placement, the task beside housekeeping
    assert APP.index("bench::init();") < APP.index("policy::init(")
    assert APP.index("startHousekeepingTask();") < APP.index("bench::startTask();") < APP.index("startCtrlTask(")


def test_stat_reports_the_loops_timing_and_headroom():
    stat = _body(CLI, "void cmdStat(Sink out) {")
    for s in ("robot::bench::takeStats(b);", "period max", "lock wait max", "sent under the lock",
              "stack free: bench loop", "heap free"):
        assert s in stat, s


def test_the_reply_hold_fits_the_longest_reply_the_walk_polls():
    """`track steps` (sent once per step by track_host) hands its whole reply over in one write; a write larger than
    the hold would go out under the lock, i.e. stall the loop. `stat` is ~1 KB."""
    held = int(re.search(r"constexpr size_t kHeldBytes = (\d+);", LOOP).group(1))
    log = int(re.search(r"constexpr int kTrackStepLog = (\d+);", CLI).group(1))
    assert "static char buf[kTrackStepLog * 96 + 96];" in CLI
    assert held > log * 96 + 96


def test_replies_are_held_whenever_a_bench_tick_must_run_on_time():
    """#297 review: not only while a pose/track/trace plays -- also through a home's take-up and readback, a
    flail/stop hold waiting to autohome, a latched fall waiting for its pick-up, and an armed loop."""
    holds = _code(_body(CLI, "bool benchHoldsReplies() {"))
    for s in ("benchLoopPlaying()", "s_home_pending", "s_hold_pending", "s_fall.fallen()", "robot::Mode::kRun",
              "robot::g_ctrl_owns_bus.load()"):
        assert s in holds, s
    assert "g_busy.store(cli::benchHoldsReplies()" in _body(LOOP, "void benchTask(void*) {")


def test_a_held_wifi_reply_never_waits_on_the_client():
    """#297 review: housekeeping must not sit up to 2 s on a stalled Wi-Fi client while the loop is busy -- a tether
    `track stop` would queue behind it. A held reply and its end marker go the no-wait way (lag and overwrite)."""
    nowait = _code(_body(WCLI, "void wifiSayNoWait(const char* s) {"))
    assert "vTaskDelay" not in nowait and "g_srv.setLagging();" in nowait
    endnw = _code(_body(WCLI, "void endCommandNoWait(uint32_t seq, uint16_t flags) {"))
    assert "vTaskDelay" not in endnw and "g_srv.setLagging();" in endnw
    wexec = _code(_body(WCLI, "void wcliExecute(const char* line, uint32_t seq) {"))
    assert "const bool held = bench::runLine(line, &wifiSay, /*remote=*/true, &wifiSayNoWait);" in wexec
    assert wexec.index("if (held) {") < wexec.index("endCommandNoWait(seq, 0);")
    v = wexec.index("if (d.verdict != wcli::Verdict::kAllow) {")
    refusal = wexec[v:wexec.index("return;", v)]
    assert "bench::busy()" in refusal and "wifiSayNoWait(msg);" in refusal
