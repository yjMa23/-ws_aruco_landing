# Simulator GT Velocity Top-Level Model Resolution Repair Plan

## Goal

Repair only the opt-in PX4 top-level model resolution for simulator Ground-Truth velocity capture so that `--record-uav-gt-velocity` actually instantiates the project-owned `x500_mono_cam_down` overlay containing `gz::sim::systems::OdometryPublisher`.

This stage is implementation/static qualification only. It must not generate a new formal Bag, access rigid held-out data, score runtime velocity sources, or change landing/descent authority.

## Frozen root cause

The committed diagnosis `8afec4d` established:

```text
PX4 px4-rc.gzsim
→ file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf
→ upstream /home/j/PX4-Autopilot/Tools/simulation/gz/models/x500_mono_cam_down/model.sdf
```

The existing opt-in path only prepends `models_gt_velocity` to `GZ_SIM_RESOURCE_PATH`; that affects nested Gazebo resource lookup but not the PX4 top-level explicit `file://` URI. Therefore the project overlay is never instantiated and `/simulation/uav/ground_truth_odometry` has no producer.

## Minimal implementation

Modify only project-owned files required to repair this resolution contract.

### `scripts/start_sitl.sh`

Preserve the value loaded from PX4 `gz_env.sh` as the upstream model root before any opt-in override.

Default path:

```text
record_uav_gt_velocity=false
→ PX4_GZ_MODELS remains the upstream PX4 model directory
→ normal x500_mono_cam_down spawn is unchanged
```

Opt-in path:

```text
record_uav_gt_velocity=true
→ validate installed project models_gt_velocity/x500_mono_cam_down/model.sdf
→ preserve upstream PX4 model root in GZ_SIM_RESOURCE_PATH for nested x500 lookup
→ preserve project camera model path for nested mono_cam lookup
→ set PX4_GZ_MODELS to installed project models_gt_velocity
→ PX4 explicit top-level file URI resolves project overlay
```

Do not modify the external PX4 checkout.

### Tests

Extend the existing simulator GT velocity capture contract regression instead of creating a new abstraction.

The static contract must fail before implementation and pass afterward for all of the following:

1. the startup script captures/preserves the upstream PX4 model root;
2. default startup never overrides `PX4_GZ_MODELS` with `models_gt_velocity`;
3. the opt-in branch explicitly exports `PX4_GZ_MODELS="$gt_velocity_models_dir"`;
4. the opt-in resource path still contains the upstream PX4 model root so nested `x500` remains resolvable;
5. the project overlay still includes `model://mono_cam`, and project camera models remain on the resource path for close-range camera resolution;
6. the production landing node still contains no `/simulation/uav/ground_truth_odometry` subscription.

## Validation sequence

Run in this order:

```text
A. expected-fail targeted regression after adding the new static assertions
B. implement the minimal startup fix
C. bash -n scripts/start_sitl.sh
D. targeted simulator GT velocity capture contract regression
E. existing recorder/runner regressions touching start_sitl
F. dry-run command generation for marine combined seed1; verify no descent/contact/NAV_LAND/auto-Disarm authority change
G. colcon build/test or the repository's fresh full-workspace regression
H. git diff --check
```

No SITL capture is authorized in this implementation stage.

## Documentation synchronization

At implementation closeout, update in the same commit:

- `docs/reference/SYSTEM_OVERVIEW.md` with the implemented top-level resolution behavior and static qualification result;
- `docs/plans/NEXT_DEVELOPMENT_PLAN.md` to remove this completed implementation task and set the next task to a separately committed clean capture qualification plan;
- `docs/results/` with an implementation checkpoint recording exact tests and safety boundaries;
- root/package README only if the public opt-in behavior description becomes inaccurate.

## Success criteria

The stage passes only if all are true:

```text
default PX4_GZ_MODELS behavior unchanged                  PASS
opt-in PX4 top-level SDF resolves project overlay         PASS
nested upstream x500 resolution retained                  PASS
nested project mono_cam resolution retained               PASS
production GT subscription count                          0
shell syntax / targeted regression / full regression      PASS
formal Bag generation                                     0
rigid held-out access                                      0
landing/descent/contact authority change                  0
```

Passing this stage freezes only:

```text
SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR_READY_FOR_CLEAN_CAPTURE_PLAN
```

It does not prove that the OdometryPublisher produces valid samples. A new formal capture requires a new plan committed before execution.
