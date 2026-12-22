##@ Housekeeping
.PHONY: help all clean distclean venv-check

help: ## list the targets and variables
	@awk 'BEGIN {FS = ":.*## "} \
	  /^##@ / {printf "\n%s\n", substr($$0, 5); next} \
	  /^## / {printf "  %s\n", substr($$0, 4); next} \
	  /^[a-z][a-z0-9-]*:.*## / {printf "  make %-14s %s\n", $$1, $$2}' $(MAKEFILE_LIST)

all: cad plant host ## the v6 parts, the sim plant and the host build

# Never results: sim/runs, hw_sessions, captures, experiments' dated data.
# The second line is the old output folders, which nothing writes now.
clean: ## delete everything generated that git does not track
	rm -rf build firmware/build firmware/host/build
	rm -rf cad/gcode cad/v6/gcode cad/step cad/v6/step cad/renders cad/v6/renders sim/renders \
	  experiments/plan-b-bench/stl experiments/plan-b-bench/_v3_step
	find . -name __pycache__ -type d -not -path './.venv/*' -not -path './.claude/*' -prune -exec rm -rf {} +

distclean: clean ## clean, plus the fetched C++ dependencies and the venv
	rm -rf third_party .venv

# In `make prepush` and, when the Python gates run, the pre-push hook (biped-robot#409).
# Exit 1 on a file that differs from its wheel RECORD or that two distributions both own.
venv-check: ## the GPU stack's installed files against their wheel RECORDs, and overlaps between distributions (read-only)
	$(PY) tools/venv_check.py --only '^nvidia-|^torch$$|^jax|^flax$$|^triton$$|^cuda-'
