# visual-slam

C++ stereo visual odometry on the KITTI odometry dataset, written in 2021 with
OpenCV, Sophus, Ceres and ROS Melodic. It is now the subject of a blog series
with emphasis on Sophus and Ceres. The plan, bug list and status live in
[docs/blog/ROADMAP.md](docs/blog/ROADMAP.md).

## Workflow

- Read the roadmap at the start of a session and update it at the end.
- One session per task. One branch per code fix.
- Don't fix unrelated bugs in passing; add them to the roadmap's bug list.
- Line numbers in the roadmap refer to commit `f18cec6`; re-check them before use.

## Pipeline

`System::Run` (`src/system.cpp`) loads each stereo pair, passes it to
`Frontend::pushback` (`src/frontend.cpp`), then publishes to ROS. The first frame
only runs detection and stereo matching. Every later frame runs, in this order:

| Stage | Where | What |
|---|---|---|
| Circular matching | `src/solve/matcher.cpp` | KLT over previous/current x left/right |
| Triangulation | `src/solve/triangulator.cpp` | previous stereo pair, points in previous camera frame |
| Tracking | `src/solve/tracker.cpp` | KLT previous left to current left, carries landmarks over |
| Pose estimation | `src/solve/estimation.cpp` | PnP + RANSAC, composes the pose, moves landmarks to world |
| Keyframe insertion | `src/frontend.cpp`, `src/map/map.cpp` | every 5th frame inserts the *previous* frame; window of 10 |
| Detection | `src/solve/detector.cpp` | every 5th frame, FAST, one feature per 15 px grid cell |
| Bundle adjustment | `src/backend.cpp`, `src/optimize/` | notified every 10th frame; **the optimizer call is commented out** |

Data types are in `src/sensor/`, KITTI file loading in `src/sequence.cpp`.

## Pose convention (known problem)

- `Frame::getPose()` holds **camera-to-world** (`T_w_c`), although the variable
  in `src/solve/estimation.cpp` is called `T_c_w`. KITTI ground truth is also
  camera-to-world.
- PnP returns previous-to-current (`T_cur_prev`), hence
  `T_w_cur = T_w_prev * T_cur_prev.inverse()`.
- The Ceres functor in `src/optimize/optimization.h` expects **world-to-camera**,
  but `src/optimize/optimization.cpp` passes the stored pose unconverted
  (`.inverse().inverse()`) and inverts the result on the way back.
- `Map::removeKeyframe` also assumes world-to-camera.

Until this is fixed, check the direction at every use. Name transforms
`T_to_from` in new code and posts.

## Build and run

Nothing has been built or run since the project was picked up again.

- `Dockerfile_odometry` installs the dependencies on ROS Melodic (Eigen 3.3.0,
  Ceres 2.0.0, Sophus, g2o, fmt) and starts an SSH server. It does **not** copy
  or build this project.
- `docker-compose.yaml` runs `master` (roscore), `odometry` (SSH on host port
  7776, gdbserver on 7777) and `vizualizer` (RViz, needs the `nvidia` runtime).
- The original workflow was CLion with a remote toolchain over SSH to port 7776.
  By hand, inside the container: source `/opt/ros/melodic/setup.bash`, configure
  the repository root with CMake and build the `stereo` target.
- `docker_build.sh`, `docker_up.sh` and `docker_down.sh` wrap `docker-compose`.
  They are not marked executable, so run them with `bash`. `docker_up.sh` also
  sets up X11 authorisation.
- The compose file mounts `/data` and `/home/andy`. The latter is the 2021 home
  directory; adapt it to the current machine.
- `src/CMakeLists.txt` builds as C++14, although the README says C++17.

State of the development machine on 2026-12-27: no `docker` or `docker-compose`,
no ROS. Podman 5.7.0 is installed but has no compose provider. Whether the
images build with Podman is untested.

## Data

`src/system.cpp` hardcodes sequence 00 under `/data/kitti/odometry/dataset`:

- `sequences/00/`: `calib.txt`, `times.txt`, `image_0/`, `image_1/` (grayscale)
- `poses/00.txt`: ground truth; the program throws if it is missing

On 2026-12-27 `/data` did not exist on the development machine.
