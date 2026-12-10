##@ bipedd: the Pi's commander of the link, the biped on the lab's bus (pi/bipedd)
# Built with CMake against robo-control's core/ and schemas/ and the firmware's own codec
# (firmware/components/linkproto), clamped to the deployed command envelope (`make envelope`).
# ROBO_CONTROL_DIR is the robo-control checkout; ROBO_CONTROL_BUILD where what builds against that
# checkout goes (default build): bipedd into $(ROBO_CONTROL_BUILD)/bipedd. robo-control passes a
# directory of its own checkout, so each of its checkouts has its own bipedd (docs/interfaces.md
# section 3 there). BIPEDD_SANITIZE=1 builds with ASan/UBSan into $(ROBO_CONTROL_BUILD)/bipedd-asan.
# Both are RelWithDebInfo: protobuf's generated code must agree with the installed (release)
# libprotobuf on NDEBUG. The tests run on robo-control's reviewed interpreter (ROBO_PY: it has
# eclipse-zenoh, protobuf, pytest and pytest-xdist; nothing is installed into it).
.PHONY: robo-control bipedd bipedd-test bipedd-gate bipedd-prereq tidy-bipedd _bipedd_force

ROBO_CONTROL_DIR   ?= ../robo-control
ROBO_CONTROL_BUILD ?= build
BIPEDD_SANITIZE    ?= 0
ROBO_PY            ?= $(abspath $(ROBO_CONTROL_DIR))/.venv/bin/python
# pytest-xdist workers for bipedd-test (each test runs a bipedd and a twin)
BIPEDD_WORKERS     ?= 6

# zenoh-c, zenoh-cpp and protobuf are installed under ~/.local/opt/robo-native on the lab's
# machines (robo-control's docs). When nothing says where they are, look there: the pre-push
# hook runs make without a wrapper that would set CMAKE_PREFIX_PATH.
ifeq ($(origin CMAKE_PREFIX_PATH),undefined)
ifneq ($(wildcard $(HOME)/.local/opt/robo-native),)
export CMAKE_PREFIX_PATH := $(HOME)/.local/opt/robo-native
endif
endif

_bipedd_asan  := $(filter 1,$(BIPEDD_SANITIZE))
BIPEDD_BUILD  := $(ROBO_CONTROL_BUILD)/bipedd$(if $(_bipedd_asan),-asan)
BIPEDD_BIN    := $(BIPEDD_BUILD)/bipedd
_bipedd_rc    := $(abspath $(ROBO_CONTROL_DIR))
_bipedd_flags := -DROBO_CONTROL_DIR=$(_bipedd_rc) -DROBO_SANITIZE=$(if $(_bipedd_asan),ON,OFF) \
                 -DBIPEDD_ENVELOPE_DIR=$(CURDIR)/build/policy/deployed \
                 -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
_bipedd_src   := $(CURDIR)/pi/bipedd
_bipedd_proto := $(_bipedd_rc)/schemas/robo_v1.proto
_bipedd_py    := $(BIPEDD_BUILD)/py
_bipedd_env   := build/policy/deployed/.envelope

# Rewritten only when the CMake flags or the checkout building it change, so changing them
# reconfigures. A ROBO_CONTROL_BUILD in a robo-control checkout may be built from another biped
# checkout next time (a worktree): then the build starts afresh (cmake --fresh), as CMake keeps one
# source directory per build directory.
$(BIPEDD_BUILD)/.vars: _bipedd_force
	@mkdir -p $(@D)
	@echo '$(_bipedd_src) $(_bipedd_flags) $(CMAKE_PREFIX_PATH)' | cmp -s - $@ || \
	  echo '$(_bipedd_src) $(_bipedd_flags) $(CMAKE_PREFIX_PATH)' > $@

$(BIPEDD_BUILD)/CMakeCache.txt: $(BIPEDD_BUILD)/.vars pi/bipedd/CMakeLists.txt $(_bipedd_env)
	@fresh=; grep -qsxF 'CMAKE_HOME_DIRECTORY:INTERNAL=$(_bipedd_src)' $@ || fresh=--fresh; \
	cmake $$fresh -S pi/bipedd -B $(BIPEDD_BUILD) $(_bipedd_flags) >/dev/null
	@touch $@

# Always handed to cmake, whose own check is quick: the binary carries the build's `git describe`,
# which changes with no source file changing.
$(BIPEDD_BIN): $(BIPEDD_BUILD)/CMakeCache.txt _bipedd_force
	cmake --build $(BIPEDD_BUILD) --parallel 8 --target bipedd bipedd_units wcli_twin frec_sender

bipedd: $(BIPEDD_BIN) ## build pi/bipedd and its unit tests into build/bipedd (ROBO_CONTROL_BUILD=dir: dir/bipedd; BIPEDD_SANITIZE=1: bipedd-asan)

robo-control: bipedd $(_bipedd_env) ## what the robo-control console needs: bipedd and the envelope link/link_twin.py clamps to

$(_bipedd_py)/robo_v1_pb2.py: $(_bipedd_proto)
	@mkdir -p $(@D)
	protoc -I$(_bipedd_rc)/schemas --python_out=$(@D) $<

# One loud line for each thing the bus half needs and cannot find; exit 1 if any. The pre-push
# hook runs it before bipedd-test (docs/hooks.md).
bipedd-prereq: ## check that robo-control, its interpreter and zenoh-cpp are where bipedd's build and tests look
	@miss=0; \
	if [ ! -f "$(ROBO_CONTROL_DIR)/core/CMakeLists.txt" ]; then \
	  echo "bipedd: no robo-control checkout at ROBO_CONTROL_DIR=$(ROBO_CONTROL_DIR): clone it beside this repo or pass ROBO_CONTROL_DIR=<checkout>" >&2; miss=1; fi; \
	if [ ! -x "$(ROBO_PY)" ]; then \
	  echo "bipedd: no interpreter at ROBO_PY=$(ROBO_PY): run robo-control's own 'make venv' there (its reviewed packages), or pass ROBO_PY=<python with eclipse-zenoh, protobuf, pytest, pytest-xdist>" >&2; miss=1; \
	elif ! "$(ROBO_PY)" -c 'import zenoh, google.protobuf, pytest, xdist' 2>/dev/null; then \
	  echo "bipedd: $(ROBO_PY) lacks one of eclipse-zenoh, protobuf, pytest, pytest-xdist: rebuild robo-control's venv there" >&2; miss=1; fi; \
	found=; for p in $$(echo "$(CMAKE_PREFIX_PATH)" | tr ':;' '  ') /usr/local /usr /opt/homebrew; do \
	  for c in $$p/lib/cmake/zenohcxx $$p/lib/*/cmake/zenohcxx $$p/share/zenohcxx; do \
	    [ -f $$c/zenohcxxConfig.cmake ] && found=$$c; done; done; \
	if [ -z "$$found" ]; then \
	  echo "bipedd: no zenoh-cpp (zenohcxxConfig.cmake) under CMAKE_PREFIX_PATH='$(CMAKE_PREFIX_PATH)', /usr/local, /usr or /opt/homebrew: install zenoh-c and zenoh-cpp as robo-control's README says and set CMAKE_PREFIX_PATH" >&2; miss=1; fi; \
	if ! command -v protoc >/dev/null; then \
	  echo "bipedd: no protoc on PATH (protobuf's compiler, for the tests' robo_v1_pb2.py)" >&2; miss=1; fi; \
	exit $$miss

# clang-tidy (.clang-tidy, warnings as errors) over pi/bipedd's own sources, from a
# compile_commands.json of its own build directory (bipedd-tidy: the pre-push hook runs tidy beside
# bipedd-gate, which builds in bipedd), with the repo's warning flags (-Wall -Wextra -Werror
# -Wshadow -Wconversion -Wsign-conversion). `make tidy` runs it. Without robo-control or zenoh-cpp
# only the bus-free half can be configured, and it says so.
_bipedd_tidy := $(ROBO_CONTROL_BUILD)/bipedd-tidy
tidy-bipedd: $(_bipedd_env) ## clang-tidy over pi/bipedd (make tidy runs it)
	@PATH="$(TIDY_PATH)"; export PATH; \
	if ! command -v run-clang-tidy > /dev/null; then echo "SKIP: clang-tidy not installed" >&2; exit 0; fi; \
	if ! command -v cmake > /dev/null; then echo "SKIP: cmake not installed (needed for compile_commands.json)" >&2; exit 0; fi; \
	if $(MAKE) --no-print-directory -s bipedd-prereq; then \
	  cmake -S pi/bipedd -B $(_bipedd_tidy) $(_bipedd_flags) -DBIPEDD_UNITS_ONLY=OFF >/dev/null && \
	  cmake --build $(_bipedd_tidy) --target robo_v1_gen bipedd_version >/dev/null; \
	else \
	  echo "tidy-bipedd: ONLY the bus-free half of pi/bipedd is checked (not src/bipedd.cpp, src/main.cpp): see the lines above" >&2; \
	  cmake -S pi/bipedd -B $(_bipedd_tidy) -DBIPEDD_UNITS_ONLY=ON \
	    -DBIPEDD_ENVELOPE_DIR=$(CURDIR)/build/policy/deployed -DCMAKE_EXPORT_COMPILE_COMMANDS=ON >/dev/null; \
	fi && run-clang-tidy -p $(_bipedd_tidy) -quiet $(TIDY_EXTRA) '$(CURDIR)/pi/bipedd/'

# The pre-push hook's bipedd gate (docs/hooks.md): the prerequisites, then bipedd-test. Missing
# prerequisites fail it, as a missing ESP-IDF fails the firmware gate: a gate that skips because a
# toolchain is absent is a gate nobody runs. SKIP_BIPEDD=1 makes that a loud SKIP instead, for a
# machine that cannot have them; on mira, where they are installed, it never skips.
bipedd-gate: ## the pre-push hook's bipedd gate: bipedd-prereq, then bipedd-test (SKIP_BIPEDD=1: SKIP when the prerequisites are missing, except on mira)
	@if ! $(MAKE) --no-print-directory -s bipedd-prereq; then \
	  if [ "$(SKIP_BIPEDD)" = 1 ] && [ "$$(hostname -s 2>/dev/null)" != mira ]; then \
	    echo "SKIP: bipedd-test (SKIP_BIPEDD=1): its prerequisites are missing, see above" >&2; exit 0; fi; \
	  echo "FAIL: bipedd-test cannot run: its prerequisites are missing, see above$$( [ "$$(hostname -s 2>/dev/null)" = mira ] && echo ' (on mira it never skips)' || echo '; SKIP_BIPEDD=1 skips it on a machine that cannot have them')" >&2; \
	  exit 1; \
	fi
	@$(MAKE) --no-print-directory bipedd-test

bipedd-test: $(BIPEDD_BIN) $(_bipedd_py)/robo_v1_pb2.py ## bipedd's unit tests, then the real binary against link/link_twin.py on loopback, on a bus namespace of its own (BIPEDD_SANITIZE=1: under ASan/UBSan)
	$(BIPEDD_BUILD)/bipedd_units
	BIPEDD_BIN=$(abspath $(BIPEDD_BIN)) PYTHONPATH=$(abspath $(_bipedd_py)) ROBO_CONTROL_DIR=$(_bipedd_rc) \
	  $(ROBO_PY) -m pytest -q -p no:cacheprovider -n $(BIPEDD_WORKERS) pi/bipedd/tests
