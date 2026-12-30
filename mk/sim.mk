##@ Sim: build its inputs, then run it
.PHONY: plant plant-data sim-data sim puppet eval train report

V6_PLANT := build/v6/sim/bimo_biped_v6ar.xml
V6_LEGS_PLANT := build/v6/sim/bimo_biped_v6legs.xml
# the same two bodies with the joint stops MEASURED on the robot 2026-11-02 (policy ranges unchanged)
V6_MEAS_PLANTS := build/v6/sim/bimo_biped_v6ar_meas.xml build/v6/sim/bimo_biped_v6legs_meas.xml
# the legs-only measured-stops body with the sole friction MEASURED on the robot 2026-11-04,
# and the armed (v9) body on the same sole: the walking plant for the full robot (2026-12-18, #417)
V6_SOLE_PLANTS := build/v6/sim/bimo_biped_v6legs_meas_sole.xml build/v6/sim/bimo_biped_v6ar_meas_sole.xml
# the same with the best-estimate mass split, 1621 g (#364; opt-in: nothing selects it by default)
V6_SPLIT_PLANT := build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml
# the legs-only body with its torso welded above stand height: sil_twin --hang, the test stand
V6_HANG_PLANT := build/v6/sim/bimo_biped_v6legs_hang.xml
# add_cad_meshes.SERVOS' mock keys; --export-servos writes them all in one run
SERVO_MESHES := $(foreach k,yaw_L yaw_R yaw9_L yaw9_R neck shoulder_L shoulder_R roll pitch foot_L foot_R elbow_L elbow_R,build/v6/sim/meshes/servo_$(k).stl)
TERRAIN := build/v6/sim/terrain_mosaic.npz
GETUP_REFS := sim/getup_ref_v6ar.npz sim/getup_ref_v6ar_prone.npz sim/getup_ref_v6ar_roll.npz

plant: $(V6_PLANT) $(V6_LEGS_PLANT) $(V6_MEAS_PLANTS) $(V6_SOLE_PLANTS) $(V6_SPLIT_PLANT) $(V6_HANG_PLANT) ## what the simulator loads: the dressed v6 plant (and the legs-only as-built one, both with the measured joint stops, the legs one with the measured sole friction, that one with the estimated mass split, and the legs one hanging) and their CAD meshes
	$(v6_parts_listed)
# What the night harness builds (#144): the plant, its meshes and the terrain
# mosaic. The get-up references are NOT here: they are physics recordings, not
# rebuildable artifacts -- a re-record on a different toolchain can diverge
# from the trained input. `sim-data` builds them, by hand.
plant-data: plant $(TERRAIN) ## what the night harness builds before each job: plant + meshes + the seeded terrain mosaic
sim-data: $(TERRAIN) $(GETUP_REFS) ## the terrain and get-up references the trainer loads (slow; changes what trains -- run by hand, not from the harness)

$(V6_PLANT): $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --write | tail -1
$(V6_LEGS_PLANT): $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --asbuilt-legs --write | tail -1
build/v6/sim/bimo_biped_v6ar_meas.xml: $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --measured-stops --write | tail -1
build/v6/sim/bimo_biped_v6legs_meas.xml: $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --measured-stops --asbuilt-legs --write | tail -1
build/v6/sim/bimo_biped_v6legs_meas_sole.xml: $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --write | tail -1
build/v6/sim/bimo_biped_v6ar_meas_sole.xml: $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --measured-stops --measured-sole --write | tail -1
$(V6_SPLIT_PLANT): $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split --write | tail -1
$(V6_HANG_PLANT): $(PYDEPS_sim/build_v6_inertia.py) $(V6_ALL_PARTS:%=build/v6/stl/%.stl) $(SERVO_MESHES)
	set -o pipefail; $(PY) sim/build_v6_inertia.py --hang --asbuilt-legs --write | tail -1
# one run writes all the servo meshes: a pattern rule (stem "es") so make runs it once
$(subst /meshes/,/mesh%/,$(SERVO_MESHES)): $(PYDEPS_sim/add_cad_meshes.py)
	$(PY) sim/add_cad_meshes.py --export-servos

$(TERRAIN): $(PYDEPS_sim/mjx/gen_terrain_mosaic.py)
	cd sim/mjx && $(PY) gen_terrain_mosaic.py
sim/getup_ref_v6ar.npz: START = supine
sim/getup_ref_v6ar_prone.npz: START = prone
sim/getup_ref_v6ar_roll.npz: START = roll
$(GETUP_REFS): $(PYDEPS_sim/record_getup_ref.py) $(V6_PLANT)
	$(PY) sim/record_getup_ref.py $(abspath $@) $(START)

sim: plant ## open the v6 plant in MuJoCo's viewer; RUN=name plays that policy through the firmware's control code
ifdef RUN
	$(PY) sim/sil_twin.py --viewer --run-name $(RUN) $(ARGS)
else
	$(PY) -m mujoco.viewer --mjcf=$(V6_PLANT) $(ARGS)
endif

puppet: plant ## pose the v6 plant by hand in the joint puppet (Qt)
	$(PY) sim/joint_puppet.py $(ARGS)

eval: ## the CPU referee's scorecard for RUN=name, written into sim/runs/RUN
	@test -n "$(RUN)" || { echo "name the run: make eval RUN=<run under sim/runs>" >&2; exit 2; }
	cd sim/mjx && JAX_PLATFORMS=cpu $(PY) eval_precision.py --run-name $(RUN) $(ARGS)

train: plant ## start a training run now: ARGS="<train_mjx.py arguments>"
	cd sim/mjx && $(PY) train_mjx.py $(ARGS)

report: ## refresh the results page, sim/runs/night_summary.html
	$(PY) sim/build_report.py
