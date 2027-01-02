##@ Tests: the pre-push hook runs these, one gate per target
.PHONY: test test-py sil-lib pytest sil-suite generated prepush common-rules hooks

test: ## every test: the host checks, then the pytest suites
	$(MAKE) host
	$(MAKE) pytest
	$(MAKE) sil-suite

test-py: ## the Python suites, with the SIL library they load
	$(MAKE) sil-lib
	$(MAKE) pytest
	$(MAKE) sil-suite

sil-lib: $(POLICY_DATA) ## firmware/host's libctrl_sil, which the SIL suite loads (the deployed policy's, and each policy profile's)
	$(MAKE) -C firmware/host -j1 sil
	@for p in $(filter-out deployed,$(POLICY_SETS)); do \
	  $(MAKE) -C firmware/host -j1 sil POLICY=$$p || exit 1; \
	done

# pytest-xdist workers: a capped count, never `-n auto` (the gates run niced
# beside other work). PYTEST_WORKERS=0 runs one process, as plain pytest does.
# --dist loadgroup keeps each @pytest.mark.xdist_group on one worker. A venv
# without pytest-xdist (not yet `pip install -r requirements.txt`) runs one
# process, with a warning.
PYTEST_WORKERS ?= 8
PYTEST_PAR = $(if $(filter 0,$(PYTEST_WORKERS)),-p no:xdist,-n $(PYTEST_WORKERS) --dist loadgroup)
# Two glibc arenas, subprocesses too: 18 % less memory in an env-building worker, 3 % slower (#458).
MALLOC_ARENA_MAX ?= 2

pytest: plant-data $(V6_ROLLUP) $(POLICY_DATA) $(HOST_VECTORS) ## tests/ (sim physics parity, the link protocol, ROM, the referee, the design gates, the power-lite simulation); PYTEST_WORKERS=<n> sets the xdist workers (default 8, 0 = one process)
	@par='$(PYTEST_PAR)'; \
	if [ '$(PYTEST_WORKERS)' != 0 ] && ! $(PY) -c 'import xdist' 2>/dev/null; then \
	  echo "WARNING: pytest-xdist is not installed for $(PY) (pip install -r requirements.txt); running tests/ in one process" >&2; \
	  par=''; \
	fi; \
	echo "MALLOC_ARENA_MAX=$(MALLOC_ARENA_MAX) $(PY) -m pytest tests/ -q $$par"; \
	MALLOC_ARENA_MAX=$(MALLOC_ARENA_MAX) $(PY) -m pytest tests/ -q $$par

sil-suite: plant-data $(POLICY_DATA) ## sim/sil: the firmware's control code against the CPU plant (after sil-lib)
	$(PY) -m pytest sim/sil -q

generated: plant-data $(POLICY_DATA) $(HOST_VECTORS) ## everything the gates build from: the plant, the policy sets, the test vectors (the pre-push hook makes it first)

prepush: ## every gate the pre-push hook can run, in its order
	$(MAKE) common-rules
	$(MAKE) venv-check
	$(MAKE) test
	$(MAKE) lint
	$(MAKE) firmware
	$(MAKE) firmware-v6arkneel-powerlite
	$(MAKE) bipedd-gate

common-rules: ## AGENTS.md's common rules are the ones all three robot repos share (tools/check_common_rules.sh; the hook runs it on every push)
	@sh tools/check_common_rules.sh

# core.hooksPath is relative, so it holds in every worktree of the clone.
hooks: ## enable the versioned pre-push hook (.githooks/pre-push) for every worktree of this clone
	git config core.hooksPath .githooks
	@echo "pre-push hook enabled (core.hooksPath = .githooks); make prepush runs its gates by hand"
