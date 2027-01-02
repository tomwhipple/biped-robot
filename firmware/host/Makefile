# Host build of the firmware's pure modules -- the acceptance gate.
#
#   make -C firmware/host test
#
# No ESP-IDF, no hardware, no serial port. Everything compiled here is the
# same source the board runs; the hardware-touching files (main/, the IDF Port
# and I2C implementations) are excluded by construction, which is the point of
# keeping the seams where they are.
#
# There is a CMakeLists.txt beside this Makefile for CI/`ctest`; this Makefile
# exists because a stock macOS has clang++ but not cmake.

CXX      ?= c++
ROOT      = ..
COMPONENTS= $(ROOT)/components

# -- policy set (tools/policy_profile.py) ------------------------------------
# The policy headers and test vectors are GENERATED into the repo's build/
# (`make policy` and `make vectors` at the repo root; `make host` runs both):
#   ../../build/policy/<set>/   obs spec, weights, command envelope, their
#                               vectors and SIL golden files, per policy set
#   ../../build/host/vectors/   the protocol, flight-recorder, Wi-Fi CLI vectors
# Empty POLICY: the DEPLOYED set. POLICY=<name>: that policy profile's set,
# with the profile defines, built into build/policy-<name>/. `make test` with
# no POLICY runs every profile after the deployed build; the headers' #error
# guards make a wrong include order a compile error rather than the wrong
# policy. The sets are the lines of ../deployed/policies.txt.
REPO      = ../..
POLICY   ?=
PROFILES  = $(filter-out deployed,$(shell awk 'NF && substr($$1, 1, 1) != "\043" {print $$1}' $(ROOT)/deployed/policies.txt))
GEN_POLICY= $(REPO)/build/policy
GEN_HOST  = $(REPO)/build/host
ifeq ($(POLICY),)
  SET_DIR      = $(GEN_POLICY)/deployed
  POLICY_FLAGS = -I$(SET_DIR)
  BUILD        = build
else
  ifeq ($(filter $(POLICY),$(PROFILES)),)
    $(error POLICY=$(POLICY): not a policy profile in firmware/deployed/policies.txt (profiles: $(PROFILES)))
  endif
  SET_DIR      = $(GEN_POLICY)/$(POLICY)
  POLICY_FLAGS = -I$(SET_DIR) -DBIMO_POLICY_OVERLAY \
                 -DBIMO_POLICY_PROFILE_$(shell echo $(POLICY) | tr a-z A-Z)
  BUILD        = build/policy-$(POLICY)
endif
SPEC_H       = $(SET_DIR)/obs/obs_spec.h
WEIGHTS_H    = $(SET_DIR)/policy/weights.h
OBS_VEC_H    = $(SET_DIR)/vectors/obs_vectors.h
POL_VEC_H    = $(SET_DIR)/vectors/policy_vectors.h
ENV_H        = $(SET_DIR)/linkproto/cmd_envelope.h
ENV_VEC_H    = $(SET_DIR)/vectors/cmd_envelope_vectors.h
# test_sil_golden reads the set's own golden files (and finds its exported
# .silw beside them, in ../weights/)
GOLDEN_ENV   = SIL_GOLDEN_DIR=$(SET_DIR)/golden
PROTO_VEC_H  = $(GEN_HOST)/vectors/protocol_vectors.h
FREC_VEC_H   = $(GEN_HOST)/vectors/flightrec_vectors.h
WCLI_VEC_H   = $(GEN_HOST)/vectors/wcli_vectors.h

# Nothing here makes them: say what does.
$(GEN_POLICY)/% $(GEN_HOST)/%:
	@echo "$@ is missing: it is generated -- run \`make policy vectors\` (or \`make host\`) at the repo root" >&2
	@false

CXXFLAGS  = -std=c++17 -O1 -g -ffp-contract=off \
            -Wall -Wextra -Werror -Wshadow -Wconversion -Wsign-conversion \
            -fno-exceptions -fno-rtti \
            $(POLICY_FLAGS) \
            -I. -I$(GEN_HOST) -I$(COMPONENTS)/scsbus/include \
            -I$(COMPONENTS)/linkproto/include \
            -I$(COMPONENTS)/obs/include \
            -I$(COMPONENTS)/policy/include \
            -I$(COMPONENTS)/imu/include \
            -I$(COMPONENTS)/battguard/include \
            -I$(COMPONENTS)/balance/include \
            -I$(COMPONENTS)/gaitplay/include \
            -I$(COMPONENTS)/fallguard/include \
            -I$(COMPONENTS)/flailguard/include \
            -I$(COMPONENTS)/getup/include \
            -I$(COMPONENTS)/railguard/include \
            -I$(COMPONENTS)/cmdslew/include \
            -I$(COMPONENTS)/benchloop/include \
            -I$(COMPONENTS)/legodom/include \
            -I$(COMPONENTS)/walkref/include \
            -I$(COMPONENTS)/flightrec/include \
            -I$(COMPONENTS)/wcli/include

# Kept before the sanitizers are folded in: the SIL shared library cannot use
# them (see the `sil` target below).
CXXFLAGS_NOSAN := $(CXXFLAGS)

SAN      ?= -fsanitize=address,undefined -fno-omit-frame-pointer
CXXFLAGS += $(SAN)
LDFLAGS  += $(SAN)

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SIL_EXT    = dylib
  SIL_SHARED = -dynamiclib
else
  SIL_EXT    = so
  SIL_SHARED = -shared
endif

SRC_SCS   = $(COMPONENTS)/scsbus/packet.cpp $(COMPONENTS)/scsbus/bus.cpp \
            $(COMPONENTS)/scsbus/gains.cpp
SRC_LINK  = $(COMPONENTS)/linkproto/protocol.cpp \
            $(COMPONENTS)/linkproto/watchdog.cpp \
            $(COMPONENTS)/linkproto/framing.cpp \
            $(COMPONENTS)/linkproto/leg_pose.cpp
SRC_OBS   = $(COMPONENTS)/obs/assembler.cpp $(COMPONENTS)/obs/actuation.cpp \
            $(COMPONENTS)/imu/imu.cpp
SRC_POL   = $(COMPONENTS)/policy/mlp.cpp $(COMPONENTS)/policy/q8.cpp
SRC_BATT  = $(COMPONENTS)/battguard/guard.cpp $(COMPONENTS)/battguard/pack.cpp
SRC_BAL   = $(COMPONENTS)/balance/roll_pi.cpp
SRC_TRIM  = $(COMPONENTS)/balance/stance_trim.cpp
SRC_GAIT  = $(COMPONENTS)/gaitplay/track.cpp
SRC_GATE  = $(COMPONENTS)/gaitplay/lift_gate.cpp
SRC_FALL  = $(COMPONENTS)/fallguard/fallguard.cpp
SRC_FLAIL = $(COMPONENTS)/flailguard/flailguard.cpp
SRC_GETUP = $(COMPONENTS)/getup/getup.cpp
SRC_RAIL  = $(COMPONENTS)/railguard/railguard.cpp
SRC_SLEW  = $(COMPONENTS)/cmdslew/cmdslew.cpp
SRC_BLOOP = $(COMPONENTS)/benchloop/benchloop.cpp
SRC_WREF  = $(COMPONENTS)/walkref/walkref.cpp $(COMPONENTS)/walkref/player.cpp
SRC_FREC  = $(COMPONENTS)/flightrec/record.cpp
SRC_WCLI  = $(COMPONENTS)/wcli/sha256.cpp $(COMPONENTS)/wcli/wcli.cpp \
            $(COMPONENTS)/wcli/policy.cpp

SRC_FUSION= $(COMPONENTS)/imu/imu.cpp $(COMPONENTS)/imu/fusion.cpp

TESTS = test_protocol test_scsbus test_obs test_policy test_battguard test_roll_pi test_stance_trim test_gaitplay test_lift_gate test_fallguard test_flailguard test_getup test_railguard test_cmdslew test_legodom test_walkref \
        test_fusion test_obsdump test_sil test_sil_golden test_client test_flightrec \
        test_wcli test_benchloop
BINS  = $(addprefix $(BUILD)/,$(TESTS))
# Not a test: the Wi-Fi CLI's robot half on a host UDP socket, which
# tests/test_wcli.py drives with the real Python client (wcli_twin.cpp).
WCLI_TWIN = $(BUILD)/wcli_twin

# The software-in-the-loop library (docs/sil-harness.md): the same component
# sources the tests use, plus the C boundary python loads with ctypes.
SIL_LIB   = $(BUILD)/libctrl_sil.$(SIL_EXT)
SRC_SIL   = sil_lib.cpp sil_net.cpp sil_gait.cpp sil_odom.cpp
SRC_SILDEP= $(COMPONENTS)/obs/assembler.cpp $(COMPONENTS)/obs/actuation.cpp \
            $(COMPONENTS)/policy/mlp.cpp $(COMPONENTS)/policy/q8.cpp \
            $(COMPONENTS)/balance/stance_trim.cpp $(COMPONENTS)/balance/roll_pi.cpp \
            $(COMPONENTS)/gaitplay/track.cpp $(COMPONENTS)/gaitplay/lift_gate.cpp \
            $(COMPONENTS)/linkproto/protocol.cpp $(COMPONENTS)/linkproto/leg_pose.cpp \
            $(COMPONENTS)/imu/imu.cpp $(SRC_GETUP) $(SRC_WREF) $(SRC_FALL) $(SRC_FLAIL)

.PHONY: all test test-profiles clean sil walkref-sil tui gui deps check check-gui
all: $(BINS) $(SIL_LIB) $(WCLI_TWIN)

# The two operator clients share one core (link/client.cpp): the sockets, the
# 7-wide intent, the arm-sync rule and the short-vs-long frame decision. Only
# the front end differs -- ncurses in tui.cpp, Dear ImGui in gui.cpp -- so the
# two consoles cannot drift about what a keypress puts on the wire.
SRC_CLIENT = ../../link/client.cpp
CLIENT_HDRS= ../../link/client.h
GUI_HDRS   = $(CLIENT_HDRS) ../../link/keymap.h ../../link/recorder.h \
             ../../link/mjpeg.h ../../link/simproc.h ../../link/bench.h

# The operator's console (link/tui.cpp): the firmware's own linkproto
# sources plus ncurses, no sanitizers (it is a tool, not a test), exceptions
# off like the firmware. `make -C firmware/host tui`.
TUI = $(BUILD)/bimo_tui
tui: $(TUI)
$(TUI): ../../link/tui.cpp $(SRC_CLIENT) $(SRC_LINK) $(CLIENT_HDRS) \
        $(COMP_HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS_NOSAN) $(filter %.cpp,$^) -o $@ -lncurses

# -- the window (link/gui.cpp) ---------------------------------------------
# Dear ImGui is not vendored: `make deps` fetches a PINNED tarball into a
# gitignored third_party/, the way sim/runs and the .silw weights are fetched
# or regenerated rather than committed. The repo stays first-party source.
THIRD     = ../../third_party
IMGUI     = $(THIRD)/imgui
IMGUI_VER = v1.92.9b
IMGUI_SHA = 21d8a0a565e85dce943e375db00812c2f3f0ab21f3f0f7964e364a63422d7f99
# stb_image decodes the sim's MJPEG frames, stb_image_write writes the
# console's own --screenshot. Pinned by commit, not by branch.
STB_REV   = 2c980bb59875b0d32144a71867fbdebb2f77cd20
STB_SHA   = 594c2fe35d49488b4382dbfaec8f98366defca819d916ac95becf3e75f4200b3
STBW_SHA  = cbd5f0ad7a9cf4468affb36354a1d2338034f2c12473cf1a8e32053cb6914a05

# A recipe that fails must not leave its target behind. Without this, a failed
# sha256 leaves the BAD download on disk as an up-to-date target, and every
# later `make deps`/`make gui` compiles it into the operator's console without
# re-checking. --fail likewise, so an HTTP error page is never mistaken for a
# library. (Percy, PR #53.)
.DELETE_ON_ERROR:

# ... and the digests are re-checked on EVERY `make deps`, not just on the
# fetch. .DELETE_ON_ERROR only fires when a recipe RUNS; a file already on
# disk is simply "up to date", so a tree poisoned by an earlier failure (or by
# hand) would never be looked at again. Found by trying it.
deps: $(IMGUI)/imgui.cpp $(THIRD)/stb_image.h $(THIRD)/stb_image_write.h
	@echo "$(STB_SHA)  $(THIRD)/stb_image.h" | shasum -a 256 -c - >/dev/null \
	  || { echo "third_party/stb_image.h FAILS its pin -- delete it and re-run"; false; }
	@echo "$(STBW_SHA)  $(THIRD)/stb_image_write.h" | shasum -a 256 -c - >/dev/null \
	  || { echo "third_party/stb_image_write.h FAILS its pin -- delete it and re-run"; false; }
	@echo "deps: imgui $(IMGUI_VER) + stb $(STB_REV) verified against their pins"

$(IMGUI)/imgui.cpp:
	@mkdir -p $(THIRD)
	curl -sSL --fail -o $(THIRD)/imgui.tgz \
	  https://github.com/ocornut/imgui/archive/refs/tags/$(IMGUI_VER).tar.gz
	@echo "$(IMGUI_SHA)  $(THIRD)/imgui.tgz" | shasum -a 256 -c - || \
	  { rm -f $(THIRD)/imgui.tgz; false; }
	tar xzf $(THIRD)/imgui.tgz -C $(THIRD)
	rm -rf $(IMGUI) && mv $(THIRD)/imgui-$(IMGUI_VER:v%=%) $(IMGUI)
	rm -f $(THIRD)/imgui.tgz

$(THIRD)/stb_image.h:
	@mkdir -p $(THIRD)
	curl -sSL --fail -o $@ \
	  https://raw.githubusercontent.com/nothings/stb/$(STB_REV)/stb_image.h
	@echo "$(STB_SHA)  $@" | shasum -a 256 -c -

$(THIRD)/stb_image_write.h:
	@mkdir -p $(THIRD)
	curl -sSL --fail -o $@ \
	  https://raw.githubusercontent.com/nothings/stb/$(STB_REV)/stb_image_write.h
	@echo "$(STBW_SHA)  $@" | shasum -a 256 -c -

# GLFW + OpenGL, split by platform. macOS still ships OpenGL.framework
# (deprecated since 10.14, hence the silence flag); ImGui's GL3 backend only
# needs 3.2 core. On Linux, GLFW is a system package (libglfw3-dev) and the
# OpenGL symbols come from imgui's own loader (imgui_impl_opengl3_loader.h),
# reached through the gl-shim that stands in for <OpenGL/gl3.h> -- the same
# shim clang-tidy uses, now compiled into the real binary.
ifeq ($(UNAME_S),Darwin)
  BREW      = $(shell brew --prefix 2>/dev/null || echo /opt/homebrew)
  GUI_LIBS  = -L$(BREW)/lib -lglfw -lpthread -framework OpenGL \
              -framework Cocoa -framework IOKit -framework CoreVideo
  GUI_INC   = -I$(BREW)/include -I$(IMGUI) -I$(IMGUI)/backends -I$(THIRD)
  GUI_DEFS  = -DGL_SILENCE_DEPRECATION
else
  GUI_LIBS  = -lglfw -lGL -lpthread
  GUI_INC   = -Igl-shim -I$(IMGUI) -I$(IMGUI)/backends -I$(THIRD)
  GUI_DEFS  =
endif

# Third-party sources cannot survive -Werror -Wconversion -Wshadow, so they
# are compiled to objects of their own with warnings off. Ours are not.
IMGUI_SRC = $(IMGUI)/imgui.cpp $(IMGUI)/imgui_draw.cpp \
            $(IMGUI)/imgui_tables.cpp $(IMGUI)/imgui_widgets.cpp \
            $(IMGUI)/backends/imgui_impl_glfw.cpp \
            $(IMGUI)/backends/imgui_impl_opengl3.cpp
IMGUI_OBJ = $(patsubst $(IMGUI)/%.cpp,$(BUILD)/imgui/%.o,$(IMGUI_SRC)) \
            $(BUILD)/imgui/stb_impl.o

# The fetch that makes imgui.cpp unpacks the rest too. Saying so lets a fresh
# clone's first `make gui` find a rule for imgui_draw.o and the others; without
# it make gives up before the fetch has run. Order-only, so it never rebuilds.
$(filter-out $(IMGUI)/imgui.cpp,$(IMGUI_SRC)): | $(IMGUI)/imgui.cpp ;

$(BUILD)/imgui/%.o: $(IMGUI)/%.cpp | $(IMGUI)/imgui.cpp
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 -O1 -w -fno-exceptions -fno-rtti $(GUI_INC) $(GUI_DEFS) \
	       -c $< -o $@

# link/stb_impl.cpp is the single instantiation of stb_image; it is ours, but
# it #includes a vendored single-header library, so it is built like one.
$(BUILD)/imgui/stb_impl.o: ../../link/stb_impl.cpp ../../link/jpeg.h \
                           $(THIRD)/stb_image.h $(THIRD)/stb_image_write.h
	@mkdir -p $(dir $@)
	$(CXX) -std=c++17 -O1 -w -fno-exceptions -fno-rtti $(GUI_INC) $(GUI_DEFS) \
	       -c $< -o $@

GUI = $(BUILD)/bimo_gui
gui: $(GUI)
$(GUI): ../../link/gui.cpp $(SRC_CLIENT) ../../link/keymap.cpp \
        ../../link/recorder.cpp ../../link/mjpeg.cpp ../../link/simproc.cpp \
        ../../link/bench.cpp \
        $(SRC_LINK) $(GUI_HDRS) ../../link/jpeg.h $(COMP_HDRS) \
        $(IMGUI_OBJ) | $(BUILD)
	$(CXX) $(CXXFLAGS_NOSAN) $(GUI_INC) $(GUI_DEFS) \
	       $(filter %.cpp,$^) $(IMGUI_OBJ) -o $@ $(GUI_LIBS)

# The test sources use std::vector (FakePort's script), so exceptions are left
# on for the test translation units only -- the firmware sources themselves are
# still compiled -fno-exceptions above.
TESTFLAGS = $(filter-out -fno-exceptions,$(CXXFLAGS))

# Generated headers are prerequisites, not just includes: regenerating the
# golden vectors must relink the tests (this bit us once already). SPEC_H,
# WEIGHTS_H, OBS_VEC_H, POL_VEC_H, ENV_H and ENV_VEC_H are the selected policy's (POLICY, top).
# ... and so is every component header (2026-08-02: editing a constant in
# obs/actuation.h left libctrl_sil.dylib stale and the gate green against the
# OLD value -- a false pass this line makes impossible).
# The selected set's generated headers count as component headers too.
COMP_HDRS = $(wildcard $(COMPONENTS)/*/include/*/*.h) $(SPEC_H) $(WEIGHTS_H) $(ENV_H)
ODOM_HDRS = ../main/leg_odom.h ../main/leg_odom_feed.h

$(BUILD)/test_protocol: test_protocol.cpp $(SRC_LINK) \
                        $(PROTO_VEC_H) $(ENV_H) $(ENV_VEC_H) \
                        test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The console core: link/client.cpp's intent and frame-length rule, the
# keymap file format, and the MJPEG stream parser -- the parts of an
# operator's console that have no screen in them. Sanitizers ON here, unlike
# the tools that link the same sources.
$(BUILD)/test_client: test_client.cpp $(SRC_CLIENT) ../../link/keymap.cpp \
                      ../../link/mjpeg.cpp ../../link/recorder.cpp \
                      ../../link/bench.cpp $(SRC_LINK) $(GUI_HDRS) \
                      $(ENV_H) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) -I../../link $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_scsbus: test_scsbus.cpp $(SRC_SCS) ../main/servo_gains.h $(SPEC_H) \
                     test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# cal_store.cpp lives in main/ but its pack/unpack half is plain data and
# compiles off-target (the NVS half is behind #ifdef ESP_PLATFORM), so the
# calibration blob is covered by the hardware-free gate like everything else.
$(BUILD)/test_obs: test_obs.cpp $(SRC_OBS) ../main/cal_store.cpp \
                   ../main/cal_store.h ../main/asbuilt_cal.h \
                   ../main/cal_guard.h ../main/home_pose.h ../main/mech_envelope.h $(SPEC_H) \
                   $(OBS_VEC_H) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_policy: test_policy.cpp $(SRC_POL) $(SPEC_H) $(WEIGHTS_H) \
                      $(POL_VEC_H) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_battguard: test_battguard.cpp $(SRC_BATT) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_roll_pi: test_roll_pi.cpp $(SRC_BAL) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_stance_trim: test_stance_trim.cpp $(SRC_TRIM) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_gaitplay: test_gaitplay.cpp $(SRC_GAIT) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_lift_gate: test_lift_gate.cpp $(SRC_GATE) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_fallguard: test_fallguard.cpp $(SRC_FALL) $(COMPONENTS)/imu/imu.cpp ../main/run_args.h test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_getup: test_getup.cpp $(SRC_GETUP) $(COMPONENTS)/imu/imu.cpp test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_railguard: test_railguard.cpp $(SRC_RAIL) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The operator command slew, pinned bit for bit to sim/cmd_kernel.golden() (#266)
$(BUILD)/test_cmdslew: test_cmdslew.cpp $(SRC_SLEW) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The leg odometry (header only), pinned to link/leg_odom.golden() (#88); and what
# the firmware's loops feed it (main/leg_odom_feed.h, IDF-free on purpose).
$(BUILD)/test_legodom: test_legodom.cpp $(COMPONENTS)/obs/actuation.cpp $(SRC_FUSION) \
                       $(COMPONENTS)/linkproto/protocol.cpp $(COMPONENTS)/linkproto/leg_pose.cpp \
                       $(ODOM_HDRS) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The analytic walking reference analytic9 (analytic7 without the range) and the rules ctrl_task runs it by
# (walkref/player.h), replayed against the Python controller's golden traces (vectors/walkref_golden.bin: v7,
# vectors/walkref_golden_v9.bin: v9 with the range sensor; tools/gen_walkref_golden.py; its constants:
# walkref/params.h, tools/gen_walkref_params.py). The files are read at run time, so they are
# prerequisites only to rerun the build when they change.
WALKREF_GOLDEN = $(abspath vectors/walkref_golden.bin)
WALKREF_GOLDEN_V9 = $(abspath vectors/walkref_golden_v9.bin)
$(BUILD)/test_walkref: test_walkref.cpp walkref_sil.cpp $(SRC_WREF) vectors/walkref_golden.bin \
                       vectors/walkref_golden_v9.bin test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) -DWALKREF_GOLDEN='"$(WALKREF_GOLDEN)"' -DWALKREF_GOLDEN_V9='"$(WALKREF_GOLDEN_V9)"' \
	    $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The flail guard, replayed against the 2026-11-01 policy-stand failure
# (vectors/flail_vectors.h, tools/gen_flail_vectors.py).
$(BUILD)/test_flailguard: test_flailguard.cpp $(SRC_FLAIL) vectors/flail_vectors.h \
                          test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The flight recorder's wire format against vectors from tools/flightrec.py
# (`make vectors` at the repo root generates them into build/host/vectors/).
$(BUILD)/test_flightrec: test_flightrec.cpp $(SRC_FREC) $(FREC_VEC_H) \
                         test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The Wi-Fi CLI's pure half: SHA-256/HMAC against the published vectors,
# the wire format against link/wcliproto.py (`make vectors`), the session's
# auth/replay/at-most-once logic and the Wi-Fi allowlist.
$(BUILD)/test_wcli: test_wcli.cpp $(SRC_WCLI) $(WCLI_VEC_H) \
                    test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The bench loop's own task (#297): the reply hold and the loop's text ring,
# with threads standing in for the housekeeping and bench-loop tasks.
$(BUILD)/test_benchloop: test_benchloop.cpp $(SRC_BLOOP) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS) -lpthread

# The same session logic on a real UDP socket (sanitizers ON: it parses
# untrusted datagrams), for the end-to-end client tests in tests/.
$(WCLI_TWIN): wcli_twin.cpp $(SRC_WCLI) $(COMP_HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS) -lpthread

# The fusion filter is the half of the IMU driver that has no hardware in it,
# which is exactly why it lives in components/imu/ next to the pure maths
# rather than beside the I2C code. Its attitude assertions are cross-checked
# against MuJoCo's framezaxis on the real plant -- see the header of
# test_fusion.cpp.
$(BUILD)/test_fusion: test_fusion.cpp $(SRC_FUSION) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# The observation dump (main/obs_dump.cpp). Like cal_store it lives in main/
# but touches no ESP-IDF, precisely so the double buffer and the CSV writer
# are covered by the hardware-free gate rather than by a flash-and-squint.
$(BUILD)/test_obsdump: test_obsdump.cpp ../main/obs_dump.cpp \
                       ../main/obs_dump.h ../main/joint_pose.h $(SPEC_H) \
                       test_util.h \
                       $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# -- software in the loop ---------------------------------------------------
#
# The SIL sources are linked straight into the test binaries, so the ctests DO
# run under -fsanitize=address,undefined even though the shipped dylib below
# does not. That is the important half of the coverage: the JSON reader and the
# .silw parser are the only new code that touches untrusted bytes.
SIL_HDRS = sil.h sil_net.h sil_json.h $(ODOM_HDRS)

$(BUILD)/test_sil: test_sil.cpp $(SRC_SIL) $(SRC_SILDEP) $(SIL_HDRS) \
                   $(SPEC_H) $(WEIGHTS_H) test_util.h $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

$(BUILD)/test_sil_golden: test_sil_golden.cpp sil_net.cpp $(SRC_SILDEP) \
                          $(SIL_HDRS) $(SPEC_H) $(WEIGHTS_H) test_util.h \
                          $(COMP_HDRS) | $(BUILD)
	$(CXX) $(TESTFLAGS) $(filter %.cpp,$^) -o $@ $(LDFLAGS)

# libctrl_sil is built WITHOUT the sanitizers, on purpose.
#
# ASan on macOS installs its interceptors from the main executable's runtime;
# a dylib built with -fsanitize=address that is dlopen()ed into a stock
# `python3` aborts with "interceptors not installed" unless the whole
# interpreter is launched under DYLD_INSERT_LIBRARIES=<asan runtime>, which is
# not a thing a pytest suite can reasonably require. UBSan alone would load,
# but splitting the two buys little. The sanitizer coverage is not lost: the
# same translation units are compiled with both in $(BUILD)/test_sil above,
# and that is where the parsers are exercised on adversarial input.
#
# -fno-exceptions is also dropped for the two SIL translation units: they use
# std::string/std::vector for file parsing and are host-only glue that is never
# flashed. The component sources they link stay exactly as the firmware builds
# them.
SILFLAGS = $(filter-out -fno-exceptions,$(CXXFLAGS_NOSAN)) -fPIC \
           -fvisibility=default

sil: $(SIL_LIB)

$(SIL_LIB): $(SRC_SIL) $(SRC_SILDEP) $(SIL_HDRS) $(SPEC_H) $(WEIGHTS_H) \
            $(COMP_HDRS) | $(BUILD)
	$(CXX) $(SILFLAGS) $(SIL_SHARED) $(filter %.cpp,$^) -o $@

# The walking reference alone behind a C ABI (walkref_sil.cpp): tools/walkref_sil_compare.py runs the
# CPU referee's walk_ref through it. Not part of `test`; no sanitizers, for the reason above.
WALKREF_SIL = $(BUILD)/libwalkref_sil.$(SIL_EXT)
walkref-sil: $(WALKREF_SIL)
$(WALKREF_SIL): walkref_sil.cpp $(SRC_WREF) $(COMP_HDRS) | $(BUILD)
	$(CXX) $(SILFLAGS) $(SIL_SHARED) $(filter %.cpp,$^) -o $@

$(BUILD):
	mkdir -p $(BUILD)

test: $(BINS) $(SIL_LIB) $(WCLI_TWIN)
	@rc=0; for t in $(BINS); do $(GOLDEN_ENV) ./$$t || rc=1; done; \
	 if [ $$rc -eq 0 ]; then echo "ALL GREEN$(if $(POLICY), (policy profile $(POLICY)))"; \
	 else echo "FAILURES$(if $(POLICY), (policy profile $(POLICY)))"; fi; \
	 exit $$rc
ifeq ($(POLICY),)
	@$(MAKE) --no-print-directory test-profiles
endif

# Every policy profile's build of the same suites (POLICY, top of file).
test-profiles:
	@for p in $(PROFILES); do \
	   echo "== policy profile $$p =="; \
	   $(MAKE) --no-print-directory test POLICY=$$p || exit 1; \
	 done

# -- the fast local gate (single source of truth with CI) -------------------
#
# `make check` is what the .githooks/pre-push hook runs before a push, and it
# is the SAME set of gates CI's host-tests / link-tests / console jobs run.
# Do NOT fork the command list between the hook and CI (no gate-set drift),
# but a local pass can still go red in CI via the Linux gui tolerance or
# platform differences.
#
#   test + tui  -- HARD, always. These are the mjpeg.cpp gate that works on
#                  both macOS and Linux today (ASan/UBSan host gate + the
#                  ncurses console compile).
#   deps + gui  -- the windowed console. Tolerant on Linux ONLY until the
#                  Linux GUI port (PR #61) lands on main: before that, a Linux
#                  dev without libglfw3-dev cannot link bimo_gui, and blocking
#                  their push would be the opposite of the point. On macOS the
#                  GUI builds today, so a gui failure there IS a hard block.
#
# The tolerance is expressed as a separate `check-gui` phony that `check`
# invokes with `-` (ignore its exit status) on Linux only. After the port
# merges, fold `deps gui` back into `check` as hard prerequisites and delete
# `check-gui` -- that is a follow-up, not this change.
check: test tui
ifeq ($(UNAME_S),Darwin)
	@$(MAKE) --no-print-directory deps gui
else
	@echo "check: gui/deps tolerant on Linux until the GUI port lands (PR #61)"
	@echo "  (install with: sudo apt-get install libglfw3-dev)"
	@-$(MAKE) --no-print-directory check-gui
endif

check-gui: deps gui


# The generated headers and vectors are made at the repo root: `make policy`
# (from the deployed runs' inputs in ../deployed/) and `make vectors`. To
# change the deployed policy: `make deploy RUN=<run> [POLICY=<set>]` there.

clean:
	rm -rf $(BUILD)
