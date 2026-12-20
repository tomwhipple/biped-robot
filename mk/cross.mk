##@ Cross-build for the Pi (pi/cross): bipedd compiled here, in the rover's reviewed cross image, with no network
## CROSS_OUT=dir     where cross-build and pi-deploy put bipedd and its manifest (default build/pi)
## CROSS_JOBS=n      compile jobs in the container, 1..8 (default 8; the gate uses 4)
# Nothing is ever downloaded and no image is built or pulled (pi/cross/cross.sh says how): the image is
# rover-bot's, pinned by ID in pi/cross/image.pin (built there by `make cross-image`); the zenoh-c and
# zenoh-cpp 1.10.2 zips are rover-bot's pinned ones, in ~/.cache/rover-bot/cross-dl (its `make
# cross-fetch`), checked against pi/cross/zenoh.pins before every use. Every run is `docker run
# --network none`, the checkout and robo-control's core/ and schemas/ read-only.
.PHONY: cross-build cross-gate cross-test

CROSS_OUT  ?= build/pi
CROSS_JOBS ?= 8

cross-build: $(_bipedd_env) ## cross-compile bipedd for the Pi into CROSS_OUT with a manifest (both commits, dirty or not, its sha256 and version); refuses any image but the pinned one and any zip whose sha256 is not pinned
	CROSS_OUT='$(CROSS_OUT)' ROBO_CONTROL_DIR='$(ROBO_CONTROL_DIR)' JOBS='$(CROSS_JOBS)' sh pi/cross/cross.sh build

# The pre-push hook's step beside bipedd-gate (docs/hooks.md). Its own output and work directories, so it
# can run beside `make pi-deploy`. Where the pinned image is not on this machine it builds nothing, not even
# the envelope, and passes.
cross-gate: ## the pre-push hook's cross step: bipedd cross-built into build/pi-gate and checked (check-binaries.sh); "skipped: no cross image" and success where the pinned image is not on this machine
	@if sh pi/cross/cross.sh have-image; then \
	  $(MAKE) --no-print-directory $(_bipedd_env) && \
	  CROSS_OUT=build/pi-gate CROSS_WORK=build/cross/work-gate ROBO_CONTROL_DIR='$(ROBO_CONTROL_DIR)' JOBS=4 sh pi/cross/cross.sh gate; \
	else sh pi/cross/cross.sh gate; fi

cross-test: ## the cross-build's and the deploy's logic that needs no Docker and no Pi (tests/test_pi_deploy.py, with stubs)
	$(PY) -m pytest -q -p no:cacheprovider tests/test_pi_deploy.py
