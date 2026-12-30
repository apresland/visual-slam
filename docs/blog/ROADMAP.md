# Blog series roadmap

Shared state for the series on this project. Read it at the start of a session
and update it at the end.

**Narrative:** build the frontend, see it drift, then get bundle adjustment (BA)
working and measure the improvement.

**Last updated:** 2026-12-27. The findings come from reading the code at
`f18cec6`. Nothing has been built or run yet.

**Next task:** W1, a reproducible build and a baseline run.

## Posts

Status values: `not started`, `blocked`, `drafting`, `review`, `published`.
Posts 4 to 6 are the core. Posts 5 to 8 depend on working BA.

| # | Post | Covers | Status | Needs |
|---|---|---|---|---|
| 1 | Stereo visual odometry from scratch | problem, KITTI odometry layout and `calib.txt` projection matrices (link to the existing KITTI post for sensors), pipeline, drift as motivation | blocked | W1, W2 |
| 2 | Features that survive | FAST, bucketing, KLT, circular matching | blocked | W1, W3 |
| 3 | From pixels to motion | stereo triangulation, PnP, RANSAC | blocked | W1, W4 |
| 4 | Sophus in practice | SO(3)/SE(3), exp/log, frame conventions, composing poses | blocked | W1, W4 |
| 5 | Bundle adjustment with Ceres | reprojection error, parameter and residual blocks, the `ReprojectionError` functor | blocked | W5 |
| 6 | Optimizing on a manifold | 7 parameters vs 6 degrees of freedom, `Plus`, `Dx_this_mul_exp_x_at_0` | blocked | W5, W8 |
| 7 | Making it correct and fast | autodiff, robust loss, Schur solvers, gauge freedom | blocked | W6 |
| 8 | Sliding window and results | keyframes, backend thread, trajectory error before and after | blocked | W2, W7 |

Background post, outside the eight:

| Post | Covers | Status | Needs |
|---|---|---|---|
| Camera Model and Calibration (`/slam/camera-model-and-calibration/`) | intrinsics, distortion, extrinsics, rectification, projecting a point with the KITTI `2011_10_03` calibration (the source of sequence 00). Posts 1, 3, 4 and 5 can link to it instead of repeating this | published | |

"Blocked" means blocked from publishing; the theory can be drafted earlier.
Every post with equations also needs math rendering on the site (see Publishing).

## Publishing

The posts will appear at <https://apresland.github.io/posts/>. The site's
repository is checked out at `/home/andrew/Code/apresland.github.io`.

- **Site:** Jekyll with the Minimal Mistakes theme (midnight skin) and kramdown.
- **Posts:** `_posts/YYYY-MM-DD-slug.md`, with `title`, `categories`, `tags` and
  `last_modified_at` in the front matter. URLs are `/:categories/:title/`, where
  the last part comes from the file name, not the front matter title.
- **Where posts live (decided 2026-12-27):** draft in `_drafts/` in the website
  repository (the folder does not exist yet) and move to `_posts/` to publish. The
  roadmap and code stay in this repository.
- **Category (decided 2026-12-27):** all posts use `SLAM`.
- **Series page:** `_pages/perception.md` (`/perception/`) lists the eight posts in
  the order above, marked "(planned)". When a post is published, or its title or
  order changes, update its entry there. Added in
  [apresland.github.io#6](https://github.com/apresland/apresland.github.io/pull/6).
- **Equations:** rendered with MathJax, added in
  [apresland.github.io#9](https://github.com/apresland/apresland.github.io/pull/9).
  Write `$$...$$` for both inline and display equations. In inline maths use
  `\vert` or `\Vert`, because kramdown reads `|` as a table column.
- **Code snippets:** Jekyll runs Liquid before Markdown, so C++ containing `{{`
  or `{%` must be wrapped in `{% raw %}` and `{% endraw %}`, even inside code
  blocks.

Existing posts to link to instead of repeating:

| Post | Use |
|---|---|
| `/kitti/kitti-dataset/` | Post 1: sensors. Post 4: camera axes (x right, y down, z forward). It describes the raw data layout, not the odometry benchmark layout used here (`sequences/00`, `poses/00.txt`), so post 1 must cover that and the projection matrices in `calib.txt`. |
| `/kitti/kitti-rosbag-playback/`, `/kitti/kitti-rosbag-conversion/` | Background on ROS bags only. This project reads the PNG files directly and uses no bags. |
| `/fundamentals/machine-perception-for-autonomous-systems/` | Optional link from the introduction of post 1: a general overview of sensors and sensor fusion. It does not cover visual odometry. |

## Code work

One branch per fix, in roughly this order. W4 to W7 may each need several.

| ID | Work | Bugs | Depends on | Status |
|---|---|---|---|---|
| W1 | Reproducible environment and baseline run: container runtime, pinned dependencies, KITTI sequence 00 | B14, B15 | | not started |
| W2 | Write the estimated trajectory to a file; evaluate ATE/RPE against ground truth; record the frontend-only baseline | | W1 | not started |
| W3 | Circular matching: add the closure check, or correct the README | B13 | W2 | not started |
| W4 | One pose convention everywhere, and landmarks in the right frame | B2, B3, B4, B5, B12 | W2 | not started |
| W5 | BA gives a correct result when called synchronously | B1, B6, B7 | W4 | not started |
| W6 | Solver quality: autodiff, robust loss, Schur solver, gauge and scale | B8, B9 | W5 | not started |
| W7 | Working backend: thread safety, and corrections that reach the trajectory | B10, B11 | W5 | not started |
| W8 | Cover the `LocalParameterization` to `Manifold` change | | W5 | not started |

## Bug list

All open.

### Bundle adjustment

- **B1. BA never runs.** `src/backend.cpp:29`: the optimizer call is commented
  out. That happened in `5375a54` (2021-09-30), a visualization refactor.
- **B2. Pose convention mismatch.** `src/solve/estimation.cpp:45`: `T_c_w`
  accumulates `T_prev * T.inverse()`, which is camera-to-world despite its name.
  The functor (`src/optimize/optimization.h:52`) applies the pose as
  world-to-camera. `src/optimize/optimization.cpp:21` uses
  `.inverse().inverse()`, a no-op, so the wrong direction goes in, and line 77
  writes back an inverse. The original code had a single, correct `.inverse()`;
  `f251c88` (2021-09-27) added the second.
- **B6. Phantom poses.** `src/optimize/optimization.cpp:46`: `ceres_poses[...]`
  silently inserts an identity pose for observations from frames that are not
  active keyframes. This is the normal case: every frame adds observations, but
  only every 5th becomes a keyframe. These blocks also get no SE(3)
  parameterization, so Ceres treats them as 7 free parameters.
- **B7. Landmark updates are overwritten.** `src/solve/triangulator.cpp:29`
  re-triangulates every tracked landmark on every frame, which replaces any
  position BA has refined.
- **B8. Functor cannot be auto-differentiated.** `src/optimize/optimization.h`:
  it is templated but uses `Sophus::SE3d` and `Eigen::Vector4d` internally, so it
  only works with numeric differentiation. Autodiff needs `Sophus::SE3<T>`.
- **B9. Gauge and scale are not fixed; no robust loss.**
  `src/optimize/optimization.cpp:48`: only frames with ID below 2 are held
  constant, and only if a landmark in the problem has an observation from them.
  Later windows normally have no anchor. Frame 1 is never a keyframe, so its
  constant block is an identity pose from B6. Only left-image observations are
  used, so nothing in the residuals fixes the scale either. The loss is `nullptr`
  (line 45).
- **B10. BA corrections never reach the trajectory.** The frontend chains each
  pose from the previous frame (`src/solve/estimation.cpp:42`), while BA updates
  older keyframes, and `src/system.cpp:156` appends to the published path without
  revising it. Enabling BA alone would therefore leave the published trajectory
  essentially unchanged. Posts 5 to 8 cannot show an improvement until this is
  solved.
- **B11. Backend threading** (`src/backend.cpp`).
  - The condition variable wait (line 13) has no predicate. Notifications sent
    while the backend is busy are lost, and `terminate()` can then hang in
    `join()`.
  - The frontend changes the map without taking the backend's lock. The copied
    maps also still share the same frames and landmarks, and `getLandmarks()` and
    `getPoint3D()` return references that outlive their locks.
  - The lock is held during optimization, so with BA enabled `updateMap()` would
    block the frontend until the solve ends.

### Frontend and map

- **B3. Landmarks transformed with the wrong pose.**
  `src/solve/estimation.cpp:57`: landmarks are triangulated in the previous
  camera frame but moved to world with the current pose. It should be the
  previous one.
- **B4. Outlier landmarks stay in camera coordinates.** Triangulation overwrites
  the shared landmark with camera-frame coordinates, and only RANSAC inliers are
  transformed back to world. A landmark that an earlier keyframe still uses can
  therefore end up in the wrong frame.
- **B5. Keyframe distance.** `src/map/map.cpp:40-43` assumes world-to-camera
  poses, so the choice of keyframe to drop is affected by B2.
- **B12. Smaller problems in the estimation path.**
  - `src/solve/estimation.cpp:37`: `rotationMatrix().norm()` is always sqrt(3).
    The angle is `so3().log().norm()`. Only the log output is affected.
  - `src/solve/estimation.cpp:47`: a frame with rejected motion is still marked
    as a keyframe, so the flag means nothing. The PnP return value is ignored.
  - `src/system.cpp:56`: `std::shared_ptr<Estimation>()` creates a null pointer.
    It should be `std::make_shared`. Calling through it is undefined behaviour
    that probably goes unnoticed because the class has no members.
- **B13. No closure check in circular matching.** The README describes one, but
  `src/solve/matcher.cpp` only checks KLT status and negative coordinates. The
  last KLT call also overwrites the starting points, so a check must keep a copy.
  The README differs in other ways too: it gives a 15x15 window (the code uses
  21x21), a different circle order, and filtering by tracking error (not done).
- **B14. Missing return values.** `System::Init`, `Frontend::initialize`,
  `process` and `restart`, and `Detector::detect` can reach the end without
  returning a value. This is undefined behaviour, and newer compilers may turn it
  into a crash.
- **B16. Landmarks never leave the active map.** `clean_map()` in
  `src/map/map.cpp` removes landmarks with zero observations, but counts never
  decrease because `removeObservation` is commented out. No work item yet.

### Build

- **B15. Unpinned dependencies.** `Dockerfile_odometry` clones the latest Sophus
  and fmt, so today's build is not the 2021 one. g2o is pinned and linked, but no
  source file uses it.

## Publishing prerequisites

- [ ] BA fixed and enabled, with corrections reaching the trajectory (W4 to W7)
- [ ] ATE/RPE evaluation against KITTI ground truth, with before and after
      numbers (W2, repeated after W7)
- [ ] README: "pose-graph optimization" corrected to bundle adjustment (line 13)
- [ ] README: C++17 claim corrected or the build changed (`src/CMakeLists.txt`
      sets C++14); matching description corrected (B13)
- [ ] Sophus and fmt pinned in `Dockerfile_odometry` to versions that build with
      Eigen 3.3.0, Ceres 2.0.0 and C++14 (W1)
- [ ] `LocalParameterization` to `Manifold` covered in post 6 (W8). `Manifold`
      arrived in Ceres 2.1 and `LocalParameterization` was removed in 2.2; the
      Dockerfile uses 2.0.0. Open decision: upgrade, or explain the change only.
- [ ] Repository tagged per post, so that code links stay valid
- [x] Where posts are written, and the `SLAM` category, confirmed by the user
- [x] Math rendering added to the website and checked with a test equation
      (in a local build; not yet seen on the live site)
- [ ] Post 1 covers the odometry benchmark layout and `calib.txt`, and links to
      the existing KITTI post

## Session log

- **2026-12-27:** Checked the findings against the code; created this roadmap and
  `CLAUDE.md`. No source changes. Added the publishing details after reading the
  website repository.
- **2026-12-27:** The user confirmed drafting in the website repository's
  `_drafts/` and the `SLAM` category (relayed by the planning session).
- **2026-12-27:** Drafted the camera model post in the website repository. The user
  chose to keep it as a background post, so the eight posts are unchanged.
  Published the same day (website PRs 8 and 10).
- **2026-12-27:** Filled in the website's series page from the posts table
  (website pull request 6, merged).
