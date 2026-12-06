# CLAUDE.md

## What this is

C++ implementation of **QuEst** (Fathian, Ramirez-Paredes, Doucette, Curtis, Gans, "QuEst: A Quaternion-Based Approach for Camera Motion Estimation From Minimal Feature Points", RA-L 2018). QuEst recovers the relative rotation (as a quaternion) between two calibrated views from 5 matched feature points by forming degree-4 polynomial equations in the quaternion, building a 35x35 eigenvalue problem (35 candidate solutions), then recovers translation and depths jointly as the null vector of a linear system (SVD). The authors' reference implementation is MATLAB (Google Drive link in README); this repo is a ROS 1 port.

The whole repo is one file, `QuEst.cpp` (plus README/LICENSE). No build system is provided.

## Code layout (`QuEst.cpp`)

- `class QuEst`: ROS 1 node. The constructor subscribes to `/cam1/rgb/image_color` and `/cam2/rgb/image_color` (approximate time sync) and advertises `quest_msg` (`geometry_msgs/Transform`).
- `CallBack` -> `ImageProcess`: SURF keypoints (`xfeatures2d`, nonfree), BF matching, top 20 matches, hard-coded intrinsics `K1`/`K2`, then `QuEst_RANSAC`, and an `imshow` window (needs a display). It also `imread`s two images from a hard-coded `/home/yujie/...` path (unused result).
- Solver (all `static`, usable without ROS):
  - `QuEst_5Pt_Ver5_2(Q, m, n)`: 5 points -> 4x35 quaternion candidates (`[w x y z]`). `QuEst_Ver1_1` is a thin wrapper.
  - `CoefsVer_3_1_1`, `coefsNum/Den/NumDen`: polynomial coefficient matrix.
  - `FindTrans(T, m, n, q)`: translation for one quaternion (prints C and N matrices to stdout on every call - debug leftovers).
  - `QuatResidue`: residue of each candidate on all given points; `QuEst_fit` uses it to pick the candidate from a 6-point sample.
  - `ransac`, `QuEst_fit`, `QuEst_distance` (Sampson-like epipolar distance, threshold 1e-6 on L1-normalised coords), `QuEst_degenerate` (always false).
- Convention: `z2 * n = R * (z1 * m) + t`, `m`, `n` are 3xN homogeneous normalised image coordinates.

## Dependencies

ROS 1 (roscpp, cv_bridge, image_transport, message_filters), OpenCV with contrib `xfeatures2d` built with NONFREE (SURF), Eigen 3, Armadillo (included but only used in commented-out code). With OpenCV 4 the file needs `-include opencv2/imgproc/types_c.h` (uses `CV_BGR2GRAY`) and the two `drawKeypoints(..., 4)` flag arguments must become `DrawMatchesFlags(4)` (enum class in OpenCV 4). Ubuntu's `libopencv-contrib-dev` does not ship `xfeatures2d`.

## Docker (replication)

```
docker build --progress=plain -t osrr/kavehfathian__quest:demo .
docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo            # 1000 trials/noise level
docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo /opt/quest/docker/run_demo.sh 5000
```

- `Dockerfile` (root): `ros:noetic-ros-base-focal` + Armadillo + Octave; downloads the authors' MATLAB toolbox (Google Drive) to `/opt/quest/matlab`.
- `docker/build_opencv.sh`: builds OpenCV 4.2.0 + contrib `xfeatures2d` (NONFREE) into `/usr/local` (same version as the system OpenCV that cv_bridge links).
- `docker/build.sh`: makes a build copy of `QuEst.cpp` with the OpenCV 4 `DrawMatchesFlags(4)` fix, compiles the node (`/opt/quest/bin/quest_ros_node`) and the harness.
- `docker/strip_debug.sh`: makes a copy of `QuEst.cpp` without the 4 unconditional debug `cout`s (used by the harness only).
- `docker/quest_harness.cpp`: `#include`s the stripped copy (with `main` renamed) and benchmarks the static solver on synthetic 2-view data (noise 0-10 px, f=525 px): (A) closest-to-ground-truth candidate, the paper's protocol; (B) upstream `QuEst_fit` residue selection; (C) upstream `ransac` with 20% outliers. Prints runtime per solve, writes a CSV of problems.
- `docker/compare_matlab.m` (+ `docker/octave_shim/+coder/extrinsic.m` no-op): runs the MATLAB `QuEst_5Pt_Ver5_2` and `QuEst_Ver1_1` (Ver7_8_spd) in Octave on the same CSV problems and compares.
- `docker/run_demo.sh`: runs both, prints `[demo] RESULT: PASS|FAIL`.

The ROS node itself is built but not launched: it needs live synchronized camera topics, a display for `imshow`, and SURF (nonfree, not enabled in Ubuntu's OpenCV build).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/kavehfathian__quest:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/kavehfathian__quest:demo osrr/kavehfathian__quest:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
