# Design notes

These notes give the pipeline, the equations the code implements and the source of every headline number. The full
design-decision discussion, failure analysis and evaluation history are in the [README](../README.md).

## What it does

A ROS 2 Jazzy stack sorts four coloured primitives into colour-coded bins with a Franka Panda in Gazebo Harmonic. An
overhead RGB-D camera feeds a NumPy/OpenCV segmenter that estimates object poses, an analytic top-down grasp planner
picks a grasp, MoveIt 2 plans the motions, and a BehaviorTree.CPP v4 tree sequences each pick-and-place cycle.
Everything is simulation: the arm, camera, objects and contact physics are Gazebo models, and a Gazebo
`DetachableJoint` assists transport after the grasp has been verified (a `friction` condition runs without it).
Results come from 50 seeded scenes per condition (perception, oracle ground-truth poses, friction-only), judged
against Gazebo ground-truth poses.

## How it works

```mermaid
flowchart TD
    EV[pnp_eval/run_eval.py<br/>seeded scene, /world/pnp/set_pose] -->|/pnp/run_task| BT
    CAM[Gazebo RGB-D camera<br/>ros_gz_bridge, lazy] --> DET[pnp_perception/detector_node.py]
    DET --> SEG[segmentation.py<br/>RANSAC plane, height, HSV,<br/>components, minAreaRect + PCA]
    SEG -->|/pnp/detect_objects| BT
    subgraph TASK[pnp_task/task_node]
        BT[bt_nodes.cpp<br/>behavior_trees/sort_objects.xml]
        BIN[bin_assignment.cpp<br/>target + slot selection]
        GP[grasp_planner.cpp<br/>candidates, finger clearance]
        MI[moveit_task_interface.cpp<br/>seeded IK, Cartesian paths,<br/>planning scene, gripper]
        BT --> BIN
        BT --> GP
        BT --> MI
    end
    MI --> MG[move_group<br/>OMPL RRTConnect]
    MG --> CM[ros2_control<br/>JTC arm + JTC fingers]
    MI -->|/pnp/sim/attach| SA[pnp_eval/sim_attach_node.py<br/>DetachableJoint]
    GT[Gazebo PosePublisher<br/>ground truth] --> EV
    EV --> RAW[results/raw/*.jsonl]
    RAW --> AN[pnp_eval/analyze.py]
    AN --> OUT[results/metrics.md, metrics.csv,<br/>per_object.csv, attempts.csv, plots/]
```

Stages:

1. **Scene setup.** [`src/pnp_eval/pnp_eval/scene.py`](../src/pnp_eval/pnp_eval/scene.py) samples a seeded,
   collision-free layout; [`src/pnp_eval/pnp_eval/run_eval.py`](../src/pnp_eval/pnp_eval/run_eval.py) teleports the
   objects, calls `/pnp/run_task`, classifies every object from ground truth and runs the per-scene fault checks.
   [`scripts/run_eval.sh`](../scripts/run_eval.sh) wraps one condition with its own `ROS_DOMAIN_ID` and `GZ_PARTITION`.
2. **Perception.** [`src/pnp_perception/pnp_perception/detector_node.py`](../src/pnp_perception/pnp_perception/detector_node.py)
   subscribes to the camera only while a request is open and calls the pure functions in
   [`segmentation.py`](../src/pnp_perception/pnp_perception/segmentation.py). In oracle mode it returns ground-truth
   poses and catalogue sizes instead.
3. **Task.** [`src/pnp_task/behavior_trees/sort_objects.xml`](../src/pnp_task/behavior_trees/sort_objects.xml) is
   ticked by [`src/pnp_task/src/task_node.cpp`](../src/pnp_task/src/task_node.cpp); leaves in
   [`bt_nodes.cpp`](../src/pnp_task/src/bt_nodes.cpp) call the `TaskInterface` implemented by
   [`moveit_task_interface.cpp`](../src/pnp_task/src/moveit_task_interface.cpp).
   [`grasp_planner.cpp`](../src/pnp_task/src/grasp_planner.cpp) and
   [`bin_assignment.cpp`](../src/pnp_task/src/bin_assignment.cpp) are ROS-free and unit-tested.
4. **Robot and world.** [`src/pnp_description/`](../src/pnp_description/) holds the Panda xacro with a
   `<ros2_control>` block, the SDF world, SRDF, MoveIt and controller configs, and the launch files.
5. **Analysis.** [`src/pnp_eval/pnp_eval/analyze.py`](../src/pnp_eval/pnp_eval/analyze.py) turns the raw JSONL into
   the tables, CSVs and plots, applying [`results/raw/annotations.json`](../results/raw/annotations.json).

## Key equations

**Depth back-projection** ([`segmentation.py`](../src/pnp_perception/pnp_perception/segmentation.py), `backproject`),
pixel $(u, v)$ with depth $z$ and intrinsics $f_x, f_y, c_x, c_y$:

$$X = \frac{(u - c_x)\,z}{f_x}, \qquad Y = \frac{(v - c_y)\,z}{f_y}, \qquad Z = z$$

**RANSAC table plane with least-squares refit** (`fit_plane_ransac`, `refine_plane`). Each hypothesis from three points
$p_0, p_1, p_2$ has $n = \frac{(p_1 - p_0) \times (p_2 - p_0)}{\lVert\cdot\rVert}$, $d = -n^\top p_0$, and inliers
$|n^\top p + d| < 0.012$ m (150 iterations on up to 4000 sampled points). The refit takes the centroid $\bar p$ of the
inliers and the right singular vector of the smallest singular value:

$$\mathrm{SVD}(P - \bar p) = U\Sigma V^\top, \qquad n = v_3\ (n_z > 0), \qquad d = -n^\top \bar p$$

repeated twice with re-selected inliers. Height above the table is $h(p) = n^\top p + d$; foreground is
$h > 0.015$ m (`Plane.height`, `detect_objects`).

**Shape test and cylinder size** (`footprint_pose`), on the top-face footprint with convex-hull area $A_{hull}$ and
minimum-area-rectangle area $A_{rect}$; a disc gives a fill of about $\pi/4$, a box about 1:

$$f = \frac{A_{hull}}{A_{rect}}, \qquad \text{cylinder if } f < 0.88, \qquad D = \sqrt{\frac{4A_{hull}}{\pi}}$$

**Box yaw from PCA** (`footprint_pose`). With $\lambda_1 \ge \lambda_2$ the eigenvalues and $e_1$ the major
eigenvector of the footprint covariance, the PCA yaw is used when the footprint is elongated, otherwise the rectangle
edge direction; the result is wrapped to a 180-degree period:

$$\psi = \mathrm{atan2}(e_{1,y}, e_{1,x}) \ \text{ if } \sqrt{\lambda_1/\lambda_2} > 1.15, \qquad
\psi \leftarrow \mathrm{wrap}_{\pi}(\psi)$$

**Symmetry-aware yaw error** (`yaw_error`), for symmetry period $P$: $e_\psi = |\mathrm{wrap}_P(\hat\psi - \psi)|$
with $\mathrm{wrap}_P(a) = ((a + P/2) \bmod P) - P/2$.

**Finger clearance** ([`grasp_planner.cpp`](../src/pnp_task/src/grasp_planner.cpp), `rectsOverlap`, `fingersClear`):
each open finger and each neighbour taller than the finger bottom is an oriented rectangle (cylinders become the
square of their diameter; neighbours are inflated by the 6 mm collision margin). With $C_A$, $C_B$ the corner sets
and $a$ ranging over the edge directions of both rectangles, they are separated (the grasp is clear of that
neighbour) when

$$\exists\,a:\ \max_{c \in C_A} a^\top c < \min_{c \in C_B} a^\top c \ \ \lor\ \ \max_{c \in C_B} a^\top c < \min_{c \in C_A} a^\top c$$

**Wilson score interval** for the success rates ([`analyze.py`](../src/pnp_eval/pnp_eval/analyze.py), `wilson`), $k$
of $n$, $\hat p = k/n$, $z = 1.96$, clipped to $[0, 1]$:

$$\frac{\hat p + \frac{z^2}{2n} \pm z\sqrt{\frac{\hat p(1-\hat p)}{n} + \frac{z^2}{4n^2}}}{1 + \frac{z^2}{n}}$$

## Design choices

- **Franka Panda rather than a UR5e**, because its description and parallel hand ship with MoveIt; a UR5e would need
  a separate gripper wired into the URDF.
- **Finger joints on a `joint_trajectory_controller` with a measured-opening check**, because gz-sim does not
  enforce URDF `mimic` joints; an empty or wrong grasp is caught by comparing the opening with the detected width.
- **Joint-space goals from seeded IK rather than pose goals**, after pose goals let KDL return IK branches at joint
  limits that broke every later plan; solutions within 0.05 rad of a limit are rejected.
- **Cartesian approach/lift/place with a fraction (>= 0.99) and joint-jump (<= 0.15 rad) check**, retimed with
  TOTG, and an OMPL-planned fallback for the lift.
- **NumPy/OpenCV segmentation rather than PCL**: the camera is fixed and looks straight down, so the depth image is
  an organised cloud, and pure functions can be unit-tested against an analytic ray-cast renderer
  ([`synthetic.py`](../src/pnp_perception/pnp_perception/synthetic.py)).
- **On-demand camera frames** (lazy bridge, subscribe per request) rather than continuous streaming, because CPU
  rendering is the most expensive part of the simulation; each detection costs about 1 s instead.
- **Behaviour tree with thin leaves over a `TaskInterface`**, so the real XML tree is tested against a scripted mock
  (success, retry, recovery, give-up, lost detach, repeated detection failure) without Gazebo.
- **Infrastructure faults kept in every rate** (scene stored with `stack_fault`, stack restarted) rather than
  dropping bad scenes, and an oracle condition that differs only in the detector output, so the perception vs
  oracle difference isolates perception.

## Limits and assumptions

- Simulation only: Gazebo Harmonic, an exactly known camera pose and Gaussian depth noise (sigma 5 mm) without
  structured artefacts.
- The `DetachableJoint` assist removes slip during transport, so the perception and oracle rates are optimistic
  about transport; the friction-only condition reaching the same 199/200 holds for these light, rigid primitives and
  does not show that friction grasping is solved.
- Easy objects: four primitives in saturated colours from a known catalogue, spawned at least 11 cm apart; no
  clutter or stacking.
- Top-down grasps only; clearance checks the finger footprints but not the palm (the seed 37 failure in all three
  conditions), and a failed approach retries the same candidate.
- Objects already in a bin are not in the planning scene.
- 50 scenes (200 objects) per condition, one evaluation run; wall-clock times depend on a heavily shared host, so
  sim-time numbers are the ones to compare.
- `results/raw/*.jsonl` predate the fix that turns repeated detection failure into FAILURE, so their task status is
  always "SUCCESS"; outcomes are judged from ground truth, not from that status.
- The Gazebo integration test runs locally only; CI builds, lints and runs the unit tests.

## Where the numbers come from

| Headline result | Producing script | Output file |
|---|---|---|
| Objects sorted: perception 196/200 (95 % CI 95.0-99.2 %), oracle 199/200, friction 199/200 | [`scripts/run_eval.sh`](../scripts/run_eval.sh) -> [`run_eval.py`](../src/pnp_eval/pnp_eval/run_eval.py), then [`analyze.py`](../src/pnp_eval/pnp_eval/analyze.py) | [`results/metrics.md`](../results/metrics.md), [`results/metrics.csv`](../results/metrics.csv); raw [`results/raw/`](../results/raw/) |
| Pick success per attempt 196/198, place success 196/196 (perception) | same | [`results/metrics.md`](../results/metrics.md), [`results/attempts.csv`](../results/attempts.csv) |
| Cycle time 13.3 s sim (median, perception); planner call 16 ms median; perception service 1014 ms median | same | [`results/metrics.md`](../results/metrics.md) |
| Pose error x-y 1.3 mm median, 3.0 mm max; box yaw 0.3 deg median (perception) | same | [`results/metrics.md`](../results/metrics.md), [`results/per_object.csv`](../results/per_object.csv) |
| Plots: success rate, failure taxonomy, pose error, cycle time | [`analyze.py`](../src/pnp_eval/pnp_eval/analyze.py) (`plot`) | [`results/plots/`](../results/plots/) |
| Seed 29 relabelled as a stack fault (bridge crash) | annotation applied by [`analyze.py`](../src/pnp_eval/pnp_eval/analyze.py) | [`results/raw/annotations.json`](../results/raw/annotations.json), [`results/diagnostics/run3_seed29_bridge_crash.txt`](../results/diagnostics/run3_seed29_bridge_crash.txt) |
| Seed 37 approach failure (palm contact with a neighbour) | [`scripts/diagnose_cartesian_failure.py`](../scripts/diagnose_cartesian_failure.py) | [`results/diagnostics/seed37_approach_failure.txt`](../results/diagnostics/seed37_approach_failure.txt) |
| Earlier friction place failures (finger drift, from runs before the final one) | [`scripts/probe_finger_symmetry.py`](../scripts/probe_finger_symmetry.py), [`scripts/diagnose_cartesian_failure.py`](../scripts/diagnose_cartesian_failure.py) | [`results/diagnostics/friction_place_failure.txt`](../results/diagnostics/friction_place_failure.txt) |
| Re-runs of 16 scenes from a fresh clone, and a fault-injection run | [`scripts/run_eval.sh`](../scripts/run_eval.sh) | [`results/reruns/comparison.txt`](../results/reruns/comparison.txt) and the JSONL files beside it |
| 84 unit test cases (15 + 11 + 6 gtest, 13 + 33 + 6 pytest), counted in the README; a clean `ros:jazzy` container run of an earlier commit with 81 cases | `colcon test`, [`docker/Dockerfile`](../docker/Dockerfile) | [`README.md`](../README.md) (Tests), [`results/ci_local_docker.txt`](../results/ci_local_docker.txt) |
| Gazebo integration test (one perception-driven pick) | [`test_pick_place_launch.py`](../src/pnp_task/test/test_pick_place_launch.py) | [`results/integration_test.txt`](../results/integration_test.txt) |
| Demo GIF (seed 3, perception) | [`record_demo.py`](../src/pnp_eval/pnp_eval/record_demo.py) | [`results/demo.gif`](../results/demo.gif) |
