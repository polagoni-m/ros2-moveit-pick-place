# ros2-moveit-pick-place

[![CI](https://github.com/polagoni-m/ros2-moveit-pick-place/actions/workflows/ci.yml/badge.svg)](https://github.com/polagoni-m/ros2-moveit-pick-place/actions/workflows/ci.yml)

Perception-driven pick-and-place in ROS 2 Jazzy: an overhead RGB-D camera, a RANSAC/HSV point-cloud segmenter that estimates object poses, an analytic top-down grasp planner, MoveIt 2 motion planning and a BehaviorTree.CPP v4 task tree that sorts objects into colour-coded bins with a Franka Panda simulated in Gazebo Harmonic (ros2_control via `gz_ros2_control`), evaluated on 50 randomised scenes per condition against Gazebo ground truth.

![Demo: one seeded scene sorted by the perception pipeline](results/demo.gif)

*Seed 3, perception condition. Recorded with `record_demo` from an oblique camera sensor inside the Gazebo simulation (ogre2, CPU rendering; it is not re-rendered from logs), shown at 4x speed. The bottom line counts objects in their correct bin from Gazebo ground-truth poses. Everything in this repository is simulation only.*

> **Grasp physics disclosure.** The fingers really close on the object (position-controlled `joint_trajectory_controller`, box-shaped finger pads) and the task verifies the measured finger opening against the detected object width. Only *after* that check passes, a Gazebo `DetachableJoint` (fixed joint between hand and object) is created for transport and removed on release (`sim_attach_node`, `DetachableJoint` in `panda_pnp.urdf.xacro`). This is a simulation workaround that removes slip, so the main success rates are optimistic about transport. The **friction-only** condition below runs the same stack without the fixed joint.

## Results

50 seeded scenes per condition, 4 objects each (200 objects per condition), one `/pnp/run_task` call per scene. Success means the object ends in its colour bin, judged from Gazebo ground truth. Full tables: [`results/metrics.md`](results/metrics.md); raw data: [`results/raw/`](results/raw/); per-attempt rows: [`results/attempts.csv`](results/attempts.csv).

| | perception | oracle (ground-truth poses) | friction-only (no grasp assist) |
|---|---|---|---|
| Objects sorted into the correct bin | **196/200** (98.0 %, 95 % CI 95.0-99.2 %) | **199/200** (99.5 %, 95 % CI 97.2-99.9 %) | **199/200** (99.5 %, 95 % CI 97.2-99.9 %) |
| Sorted on the first attempt | 98.0 % | 99.5 % | 99.5 % |
| Pick success (grasp verified) per attempt | 196/198 | 199/201 | 199/201 |
| Place success per picked attempt | 196/196 | 199/199 | 199/199 |
| Cycle time per object, sim s (median / p90) | 13.3 / 14.0 | 12.6 / 13.3 | 13.2 / 14.0 |
| Planning time per planner call, ms (median / p90) | 16 / 19 | 15 / 19 | 15 / 19 |
| Perception service time, ms (median) | 1014 | 3 | 974 |
| Position error x-y, mm (median / p90 / max) | 1.3 / 1.7 / 3.0 | 0.0 / 0.0 / 0.0 | 1.2 / 1.7 / 2.5 |
| Yaw error (boxes), deg (median / max) | 0.3 / 1.7 | 0.0 / 0.0 | 0.3 / 2.0 |
| Escape moves / scenes with an infrastructure fault | 0 / 1 | 0 / 0 | 0 / 0 |

![Objects sorted per condition](results/plots/success_rate.png) ![Failure causes per condition](results/plots/failure_taxonomy.png)

What the numbers say:

- **Perception is not the bottleneck at this difficulty.** Pose error is about 1 mm in position and well under 1 degree in yaw for boxes. All 200 objects were detected with the right shape in every condition, and no failure is attributed to perception. Plots: [`pose_error.png`](results/plots/pose_error.png), [`cycle_time.png`](results/plots/cycle_time.png).
- **The perception vs oracle gap (196 vs 199) comes from one infrastructure fault, not from perception.** In perception seed 29, `ros_gz_bridge`'s `parameter_bridge` segfaulted mid-scene. That cut the camera images, so the remaining 3 objects were never detected. The scene is kept in every rate. An annotation ([`results/raw/annotations.json`](results/raw/annotations.json)) only relabels its cause from "not attempted" to "stack fault". See [`results/diagnostics/run3_seed29_bridge_crash.txt`](results/diagnostics/run3_seed29_bridge_crash.txt) for the log evidence and for why the per-scene health check missed it at the time. The task also reported this scene as SUCCESS, a bug that is now fixed (see Limitations). Re-run on the fixed code, seed 29 sorted 4/4 ([`results/reruns/`](results/reruns/)). The headline 196/200 still counts the faulted scene as recorded.
- **The one failure common to all three conditions is a grasp-planner gap.** In seed 37, the red box fails twice at the 10 cm Cartesian approach (fraction 0.95), with ground-truth poses too. A replay with `scripts/diagnose_cartesian_failure.py` shows the palm touching the top of the taller neighbouring cylinder. The planner checks only the *finger* footprints against neighbours, and a failed approach replans the same top-ranked candidate ([`results/diagnostics/seed37_approach_failure.txt`](results/diagnostics/seed37_approach_failure.txt)).
- **Friction-only grasps sorted as many objects as the fixed-joint assist (199/200).** These objects are light, rigid primitives, carried slowly over short distances. Earlier runs with the original bin slots did fail at the place descent without the assist, because the uncoupled fingers let the object drift off-centre ([`results/diagnostics/friction_place_failure.txt`](results/diagnostics/friction_place_failure.txt)). The corner slots removed that failure in this run, but the drift itself is not fixed (see Next steps). The result does not show that friction grasping is solved in general.
- **Timing.** Planning is cheap: each planner call has a median of about 15 ms, and the median per pick-and-place cycle is 0.09 s. One detection takes about 1 s, because of the on-demand camera with CPU rendering. Most of the remaining ~13 s cycle (sim time) is motion execution at the configured velocity scaling (0.5 for free-space moves, 0.15 for Cartesian moves, `task.yaml`) plus the gripper actions.

Evaluation history: this is the third full run, on the code at commit `464055a`. The analysis code had only reporting changes after it. Run 1 was discarded after one stack wedged in a start-state collision ([`run1_wedged_oracle_stack.txt`](results/diagnostics/run1_wedged_oracle_stack.txt)). Run 2 was discarded after detector crashes and a lost Gazebo detach ([`run2_process_faults.txt`](results/diagnostics/run2_process_faults.txt)). Both led to the fixes described under Design decisions, and every seed was re-run. No numbers from runs 1 and 2 appear here.

Reproduction check: from a fresh clone, 17 scenes were re-run (perception and oracle seeds 0, 3, 17, 29, 37, 44; friction seeds 3, 12, 25, 37, 44). Every per-object outcome matched the recorded run, except perception seed 29, which sorted 4/4 without the bridge crash. Seed 37 failed the same way (red box, two `approach` failures) in all three conditions. Leaving out perception seed 29, per-scene median cycle times were within 0.3 s and median pose errors within 0.6 mm of the recorded scenes. A fault-injection run (detector killed mid-scene) checks the new FAILURE status end to end. Data and comparison: [`results/reruns/`](results/reruns/).

## Architecture

```mermaid
flowchart LR
  subgraph gz["Gazebo Harmonic (gz-sim 8)"]
    cam["RGB-D camera\n640x480, 5 mm depth noise"]
    arm["Panda + fingers\ngz_ros2_control"]
    gt["PosePublisher\n(ground truth)"]
    dj["DetachableJoint\n(grasp assist)"]
  end
  cam -- "ros_gz_bridge (lazy)" --> det["detector_node (Python)\nRANSAC plane, HSV,\nconnected components,\nmin-area rect + PCA"]
  det -- "/pnp/detect_objects" --> bt
  subgraph task["task_node (C++17)"]
    bt["BehaviorTree.CPP v4\nsort_objects.xml"] --> gp["grasp planner\n(candidates, finger clearance)"]
    bt --> bins["bin assignment\n+ target selection"]
    bt --> mi["MoveItTaskInterface\nMoveGroupInterface,\nplanning scene, gripper"]
  end
  mi -- "plan / execute,\n/apply_planning_scene" --> mg["move_group\nOMPL RRTConnect,\nCartesian paths"]
  mg -- "FollowJointTrajectory" --> cm["controller_manager\nJTC arm + JTC fingers"]
  cm --> arm
  mi -- "/pnp/sim/attach" --> sa["sim_attach_node"] --> dj
  gt --> sa
  gt --> ev["run_eval (evaluator)\nscene randomiser"]
  ev -- "/world/pnp/set_pose,\n/pnp/run_task" --> bt
```

| Package | Language | Contents |
|---|---|---|
| `pnp_interfaces` | msg/srv | `DetectedObject(Array)`, `PickAttempt`, `DetectObjects`, `RunTask`, `SimAttach` |
| `pnp_description` | xacro/SDF/YAML | Panda URDF with `<ros2_control>`, work-cell world, SRDF, MoveIt + controller configs, `sim.launch.py`, `moveit.launch.py` |
| `pnp_perception` | Python | `segmentation.py` (pure NumPy/OpenCV pipeline), `detector_node.py` (service + oracle mode), `synthetic.py` (ray-cast RGB-D renderer for tests) |
| `pnp_task` | C++17 | grasp planner, bin assignment/target selection, behaviour-tree nodes, MoveIt interface, `task_node`, `pick_place.launch.py` |
| `pnp_eval` | Python | scene randomiser, outcome classification, evaluator, analysis/plots, demo recorder, sim grasp-attach helper |

**One pick-and-place cycle** (`src/pnp_task/behavior_trees/sort_objects.xml`):
`DetectObjects` (retry x3; if all three fail, the run ends with FAILURE) → `SelectTarget` (most isolated object whose colour has a bin, at most 2 failed attempts per object) → `UpdatePlanningScene` (every detection becomes a box/cylinder collision object) → `ComputeGrasps` → `MoveToPregrasp` (best candidates in turn, 3 planner attempts each) → `ApproachGrasp` (target removed from the scene, 10 cm Cartesian descent) → `CloseGripper` → `CheckGrasp` (opening vs. detected width) → `AttachObject` → lift (Cartesian, falls back to an OMPL-planned lift) → `MoveToPlace` (pre-place above the next free slot of the colour's bin) → `LowerToPlace` → `ReleaseObject` → retreat. Any failure falls back to `RecoverAttempt`, which records the failing stage, opens the hand, backs off and lets the loop re-detect.

## How to run

Tested on Ubuntu 24.04 (WSL2) with ROS 2 Jazzy and Gazebo Harmonic from the ROS apt repositories.

```bash
# dependencies (ROS 2 Jazzy apt repository already set up)
sudo apt install ros-jazzy-moveit ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control ros-jazzy-ros-gz ros-jazzy-behaviortree-cpp \
  ros-jazzy-moveit-resources-panda-description python3-opencv \
  python3-matplotlib python3-pil
# or: rosdep install --from-paths src --ignore-src -y

mkdir -p ~/ws && cd ~/ws
git clone https://github.com/polagoni-m/ros2-moveit-pick-place.git && cd ros2-moveit-pick-place
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# unit tests (gtest + pytest)
colcon test && colcon test-result --verbose

# full stack, headless (camera renders on the CPU if there is no GPU: LIBGL_ALWAYS_SOFTWARE=1)
ros2 launch pnp_task pick_place.launch.py            # add headless:=false rviz:=true for GUIs
ros2 service call /pnp/run_task pnp_interfaces/srv/RunTask "{use_ground_truth: false, max_picks: 0}"
```

Integration test (starts Gazebo + MoveIt headless and checks that one perception-driven pick ends in the right bin; local-only, see [Limitations](#limitations)):

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DPNP_INTEGRATION_TESTS=ON
colcon test --packages-select pnp_task --ctest-args -L integration && colcon test-result --verbose
```

Reproduce the evaluation and the tables/plots in `results/` (each condition uses its own `ROS_DOMAIN_ID` and `GZ_PARTITION`, so they can run in parallel):

```bash
scripts/run_eval.sh perception 0:50
scripts/run_eval.sh oracle     0:50
scripts/run_eval.sh friction   0:50
ros2 run pnp_eval analyze --raw results/raw --out results
# demo GIF
ros2 launch pnp_task pick_place.launch.py demo_camera:=true &
ros2 run pnp_eval record_demo --seed 3 --out results/demo.gif
```

Docker (same steps as CI; `--build-arg BUILD_JOBS=N` raises compile parallelism, default 2): `docker build -f docker/Dockerfile -t ros2-moveit-pick-place . && docker run --rm ros2-moveit-pick-place` runs the unit tests. The image also offers an `integration` mode for the Gazebo launch test, but that mode has only been run outside Docker.

## Tests

| Suite | What it covers | Where it runs |
|---|---|---|
| `pnp_task` gtest (3 binaries) | grasp candidates, finger clearance and ordering (`test_grasp_planner.cpp`); bin assignment, slots and target selection (`test_bin_assignment.cpp`); the real `sort_objects.xml` tree ticked against a scripted mock: success, retries, recovery, give-up, timeout, lift fallback, blocked-retreat escape, release opening, lost Gazebo detach, detection failing three times in a row ends the run with FAILURE (`test_bt_transitions.cpp`) | CI |
| `pnp_perception` pytest | back-projection, RANSAC plane with outliers, and on synthetic RGB-D frames from an analytic ray-caster: pose and size, box vs cylinder, cube yaw symmetry, two same-colour instances, ROI rejection, empty table, tilted camera, unbiased height under 5 mm depth noise | CI |
| `pnp_eval` pytest | scene randomiser (bounds, separation, determinism), final-outcome classification, detection matching, failure taxonomy, per-scene fault checks | CI |
| `pnp_description` pytest | URDF/SRDF/controller/bridge/world consistency (e.g. every catalogue object has a pose publisher and a bridge entry) | CI |
| `test_pick_place_launch.py` (launch_testing) | starts Gazebo, ros2_control, MoveIt, the detector and the task node headless; one perception-driven pick must end in the correct bin by Gazebo ground truth | local only (`-DPNP_INTEGRATION_TESTS=ON`) |

There are **84 unit test cases** (15 + 11 + 6 gtest, 13 + 33 + 6 pytest), all passing. `colcon test-result` prints a higher total (88) because it also counts the CTest entry of each gtest binary and package. In a clean `ros:jazzy` container built from `docker/Dockerfile`, an earlier commit with the same dependencies and 81 test cases passed, along with the CI lint steps ([`results/ci_local_docker.txt`](results/ci_local_docker.txt)). The integration suite is one test (one perception-driven pick) plus a post-shutdown cleanup check. It passes locally in about 1 minute ([`results/integration_test.txt`](results/integration_test.txt)).

## Design decisions

- **Franka Panda instead of a UR5e.** The Panda description, including its parallel hand, ships with MoveIt (`moveit_resources_panda_description`, installed with `ros-jazzy-moveit`). A UR5e would need a separate gripper description wired into the URDF. `pnp_description/urdf/panda_pnp.urdf.xacro` reuses the upstream meshes and adds a `<ros2_control>` block (`gz_ros2_control/GazeboSimSystem`), approximate inertials and box-shaped finger pads.
- **Gripper = `joint_trajectory_controller` on the two finger joints.** gz-sim does not enforce URDF `mimic` joints, so the two prismatic fingers are separate joints in one JTC (`hand_controller`). The task commands the fingers fully closed, so they stop on the object, then compares the measured opening from `/joint_states` with the expected width (`CheckGrasp`, 15 mm tolerance). An empty hand is caught there and recorded as `grasp`. The objects' graspable widths are 44 to 50 mm, so this check does not tell one object from another. The two fingers are not coupled, and that matters once the fixed-joint assist is off: one finger can push a friction-held object about 17 mm off-centre (see [`results/diagnostics/friction_place_failure.txt`](results/diagnostics/friction_place_failure.txt)).
- **Joint-space goals from seeded IK instead of pose goals.** In early runs, pose goals let KDL return arbitrary IK branches. One of them left joint 2 at its limit, and every later plan then failed with "start state out of bounds". `MoveItTaskInterface::seededIk` now seeds KDL with a posture derived from the target's base yaw and hand yaw, adds growing noise per retry, and rejects solutions within 0.05 rad of a joint limit. `ensureWithinBounds` nudges a joint back inside its limits before planning.
- **Cartesian approach/lift/place with a jump check and a fallback.** `computeCartesianPath` (5 mm steps) must reach a fraction of at least 0.99, and no joint may move more than 0.15 rad between waypoints. The path is then re-timed with TOTG. If the Cartesian lift fails with an object in hand, the tree falls back to an OMPL-planned lift (`Fallback{Retreat, Retreat planned=true}` in the BT).
- **Getting out of contact states.** The first full evaluation run wedged one stack. After a release at an off-centre bin slot, a fully opened finger touched the bin wall in the planning scene, and from then on MoveIt rejected every request because the start state was in collision ([`results/diagnostics/run1_wedged_oracle_stack.txt`](results/diagnostics/run1_wedged_oracle_stack.txt)). The hand now opens only to the object width + 12 mm when releasing. If the collision-checked retreat is still blocked, it backs out with `escapeUp()`: a straight vertical move with collision checking off, along the line the hand came down on. Every escape is counted and reported.
- **Bin slots.** Objects already in a bin are not part of the planning scene, so the slot layout alone must keep them apart. The original layout (centre, then 3.5 cm diagonally) let a box land on the cylinder already standing in the centre. A 2nd object can now only go to the opposite corner (3 cm per axis, about 8.5 cm between slots). The place yaw makes the fingers close perpendicular to the bin diagonal, away from the wall and the neighbour (`MoveToPlace`, `BinAssigner::nextSlot`).
- **Simple executors for the Python nodes.** A second full evaluation run was discarded ([`results/diagnostics/run2_process_faults.txt`](results/diagnostics/run2_process_faults.txt)) because of three process faults:
  - the detector crashed twice (rclpy `InvalidHandle`): it created and destroyed camera subscriptions per request while a 4-thread executor could be waiting on them;
  - the detector service stopped answering once;
  - a lost `sim_attach` reply left an object welded to the hand for 30 scenes.

  Both Python nodes now use single-threaded executors. The detector fetches frames on a private helper node that only the service thread spins. The task verifies and retries the Gazebo detach.
- **Infrastructure faults are recorded, never dropped.** After every scene the evaluator runs three checks: the detector still answers, no object is left welded to the hand, and the task made an attempt if objects remained. If any check fails, the scene is stored with `stack_fault=true`, its unsorted objects get the cause `stack fault`, it stays in every rate, and the stack is restarted before the next seed. In run 3 the detector check sent a ground-truth request, which does not need camera frames, so it missed the bridge crash in perception seed 29. That scene is relabelled through `results/raw/annotations.json`, which `analyze` applies and lists in `metrics.md`. Since then, in perception mode the check makes a real camera detection, a failed scene setup is also reported as a fault (`run_eval.py`), and a task that ends with FAILURE counts as a fault (`scene.scene_fault`). The task now returns FAILURE ("detection failed 3 times in a row") when detection keeps failing; before that fix it reported SUCCESS, which is how seed 29 slipped through. All numbers above come from the third run; nothing from runs 1 and 2 is mixed in.
- **Planning scene from perception.** The table and the bins are static collision objects. Every detection becomes a box or cylinder collision object (`/apply_planning_scene` diff), so free-space moves avoid the other objects. Only the target is removed for the final approach. While carried, the object is an attached collision object with the finger links as `touch_links`. OMPL RRTConnect plans the free-space moves (2 s budget, 3 attempts per goal, up to 4 grasp candidates). Pilz is configured but not used by the task.
- **Perception in NumPy/OpenCV rather than PCL.** The camera is fixed and looks straight down, so the depth image is an organised cloud. The pipeline (`segmentation.py`) runs these steps:
  1. RANSAC table plane with two least-squares refits.
  2. Height above the plane.
  3. HSV colour masks plus a height mask.
  4. Connected components.
  5. Per object: the top surface is a band around a robust top height. The pose comes from `minAreaRect` plus PCA of that band, and the shape (box or cylinder) from how fully the region fills its rectangle.

  Pure functions with no ROS dependencies make it unit-testable against an analytic ray-cast renderer (`synthetic.py`).
- **On-demand camera data.** CPU rendering at 640x480 RGB-D is the most expensive part of the simulation. The bridge topics are `lazy`, and `detector_node` subscribes only while a detection request is open. It uses the second fresh frame after connecting, then unsubscribes. This makes each detection slower (see perception time) but keeps the camera from rendering while the arm moves.
- **Behaviour tree.** BehaviorTree.CPP v4 (`ros-jazzy-behaviortree-cpp`). Leaves are thin `SyncActionNode` classes over a `TaskInterface` abstraction (blocking MoveIt calls run inside the tick, which is acceptable for a single-arm sequential task). The gtests drive the real XML tree against a mock interface (`test_bt_transitions.cpp`): success, retry, recovery and give-up paths are tested without Gazebo.
- **Evaluation protocol.** One Gazebo instance per condition is reused across scenes. `run_eval` samples a seeded layout (random position in a 24 x 40 cm region, at least 11 cm apart, random yaw) and teleports the objects with `/world/pnp/set_pose`. It calls `/pnp/run_task`, then classifies every object from Gazebo's ground-truth poses (`PosePublisher` plugins): `correct_bin`, `wrong_bin`, `table`, `dropped` or `held`. A stack that stops answering is restarted, and the evaluation resumes from the next seed. The oracle condition swaps the detector output for ground-truth poses and catalogue dimensions. Everything else is identical, so the difference between the two isolates perception.

## Limitations

- **Simulation only.** Gazebo Harmonic, ideal camera calibration (the camera pose is known exactly via a static TF) and Gaussian depth noise (sigma 5 mm) with no structured artefacts.
- **Grasp physics assist.** See the disclosure at the top. The `friction` condition shows what happens without it.
- **Easy objects.** Four simple primitives with saturated colours, from a known catalogue (three colours, so 3 bins). HSV thresholds are tuned to the simulated materials. Objects are spawned at least 11 cm apart, so touching or stacked objects (clutter) are not handled.
- **Bins are modelled as walls only.** Objects already placed are not added to the planning scene; the corner-slot layout keeps two objects per colour apart, but a third object of the same colour would rely on the remaining corners without collision checking against what is already in the bin.
- **Top-down grasps only.** Candidates are the object's two horizontal axes, each with its 180-degree twin (boxes), or eight hand yaws (cylinders). There is no learned or analytic grasp-quality model beyond finger clearance from neighbours and joint-limit-aware ordering.
- **Wall-clock numbers depend on the host.** The evaluation ran three stacks in parallel on a shared machine (load average ~40 from other jobs) with CPU rendering, so `cycle_wall_time_s` is pessimistic. Sim-time numbers (`cycle_time_s`) are the ones to compare.
- **Recorded task status predates a fix.** In the evaluated code, three failed detection requests in a row ended the run as "nothing left to pick" with status SUCCESS. This is fixed (the run now ends with FAILURE and the evaluator flags the scene as a stack fault), but `results/raw/*.jsonl` were recorded before the fix, so every scene there has `task_message` "SUCCESS". Outcomes are judged from Gazebo ground truth, not from that status, so the counts are unaffected. Perception seed 29 is the only scene that took this path: the evaluation stack logs contain three failed detections across all 150 scenes, all in that scene.
- **Grasp clearance ignores the palm.** Candidates are filtered by finger footprints only, and a failed approach does not move on to the next candidate (seed 37, above).
- **The Gazebo launch test is local-only.** It needs the full Gazebo + MoveIt stack and CPU rendering, and has only been run locally ([`results/integration_test.txt`](results/integration_test.txt)). CI builds, lints and runs the unit tests in `ros:jazzy`. The integration test is compiled only with `-DPNP_INTEGRATION_TESTS=ON`.

## Next steps

1. Couple the fingers (URDF mimic joint plus a single-DOF `parallel_gripper_action_controller` with an effort limit). This fixes the diagnosed off-centre drift. Then drop the detachable joint and tune contact parameters (`mu`, `kp`, `min_depth`) for friction-only grasps.
2. Grasp candidates: add the palm footprint to the clearance check, and fall through to the next candidate when the Cartesian approach fails (fixes seed 37).
3. Clutter: touching objects need instance segmentation (depth discontinuities / region growing), and grasp scoring must handle partially visible objects.
4. Move the pick and place stages to MoveIt Task Constructor so all stages are planned before execution, and compare it with the BT's stage-by-stage execution.
5. Side grasps and a wrist camera for objects that can't be grasped from above.

## Docs

- [Design notes](docs/DESIGN_NOTES.md): pipeline, key equations, design choices and where each result comes from.
