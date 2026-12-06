---
venue: RAL
year: 2018
repo: KavehFathian__QuEst
url: https://github.com/KavehFathian/QuEst
commit: b456f79
paper: "QuEst: A Quaternion-Based Approach for Camera Motion Estimation From Minimal Feature Points"
languages: C++ (plus the authors' MATLAB toolbox, run in GNU Octave)
ros: ROS 1 Noetic (node built, not launched)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/build_opencv.sh, docker/build.sh, docker/strip_debug.sh, docker/quest_harness.cpp, docker/compare_matlab.m, docker/octave_shim/+coder/extrinsic.m, docker/run_demo.sh
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic (generated two-view correspondences); authors' MATLAB toolbox downloaded from Google Drive (93 kB)
demo: synthetic 5-point benchmark of upstream QuEst.cpp solver (noise 0-10 px, 1000 trials/level, runtime, upstream residue selection and RANSAC) plus the authors' MATLAB QuEst in Octave on the same 1600 problems
run_command: docker build --progress=plain -t osrr/kavehfathian__quest:demo . && docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo
result: success
result_detail: noise-free 999/1000 exact (median rhoR 0); median rotation error 0.52/2.48/5.28 deg at 0.1/1/10 px; C++ matches MATLAB Ver5_2 in Octave on 1600 problems (median q diff 0); 2.0 ms/solve (0.41 ms rotation); ROS node builds but not run
fixes: OpenCV 4.2.0 + contrib xfeatures2d (NONFREE) built from source because Ubuntu's libopencv-contrib-dev omits xfeatures2d; -include opencv2/imgproc/types_c.h for CV_BGR2GRAY; build copy patches drawKeypoints flag 4 -> DrawMatchesFlags(4) for OpenCV 4; debug couts stripped in the harness copy; apt Acquire::Retries and curl resume/retry for flaky mirrors; Octave no-op shim for coder.extrinsic
image_size: 3.23 GB
build_minutes: 32
work_minutes: 80
date: "2026-12-05"
---

## Summary

QuEst is a 5-point relative pose solver. It writes the rotation as a quaternion, sets up degree-4 polynomial constraints and solves a 35x35 eigenproblem, which gives 35 candidate quaternions. The translation and the depths then come out together from an SVD null vector. The repository is a single file, `QuEst.cpp`, written as a ROS 1 node: SURF matching, RANSAC, and a `geometry_msgs/Transform` publisher. It has no build system.

I built the node unchanged apart from OpenCV 4 compatibility fixes. I wrote a harness that calls the node's static solver methods on synthetic two-view data. I also downloaded the authors' public MATLAB toolbox and ran it in GNU Octave on the same problems.

Results:
- Without noise, the C++ port recovers the exact pose in 999 of 1000 trials.
- The error grows smoothly with pixel noise.
- On all 1600 shared problems, the C++ port gives the same quaternion as the MATLAB `QuEst_5Pt_Ver5_2`: the median difference is 0.
- Everything runs on the CPU; no GPU is used.

## Repository

- `QuEst.cpp` (1743 lines), README, LICENSE. HEAD b456f79 (2020-01-23).
- Dependencies:
  - ROS 1: roscpp, cv_bridge, image_transport, message_filters.
  - OpenCV with contrib `xfeatures2d` (SURF, nonfree).
  - Eigen; Armadillo is included but only used in code that is commented out.
- Solver methods are `static`: `QuEst_5Pt_Ver5_2`, `FindTrans`, `QuatResidue`, `QuEst_fit`, `QuEst_distance` and `ransac`. They can be called without a ROS master.
- Convention: `z2*n = R*(z1*m) + t`, with q = [w x y z].
- The node's own pipeline also does the following:
  - it `imread`s images from a hard-coded `/home/yujie/...` path (the result is unused);
  - it calls `imshow`/`waitKey(0)` (needs a display, and blocks);
  - it uses intrinsics hard-coded for the authors' cameras;
  - it prints the C and N matrices on every `FindTrans` call.
- The README links the authors' MATLAB toolbox on Google Sites. It is a public Google Drive zip "QuEst 5-point.zip" containing:
  - `QuEst_Ver1_1`;
  - `QuEst_5Pt_Ver5_2`, `QuEst_5Pt_Ver7_8` and `QuEst_5Pt_Ver7_8_spd`;
  - `FindTransDepth_Ver1_0`;
  - helpers;
  - Windows mex binaries, which are not usable in Octave.

## Steps

1. Read the code and confirmed that the solver is reachable through its static methods. Downloaded the MATLAB toolbox (Google Drive id `0B1PHbTe1WShlNmI1NEdmb1lMcU0`). Its `QuEst_5Pt_Ver5_2.m` is the same algorithm that was ported to C++. It calls `coder.extrinsic('svd')` (a MATLAB Coder directive), so I added a no-op `+coder/extrinsic.m` shim for Octave.
2. Paper: the RA-L PDF is paywalled. arXiv 1704.02672 v1/v2 ("Quaternion Based Camera Pose Estimation From Matched Feature Points") is an earlier 6/7-point version with the same evaluation protocol:
   - 3D points uniform in a box in front of the camera, with a random relative motion;
   - Gaussian pixel noise from 0 to 10 px;
   - the candidate closest to ground truth is chosen;
   - the errors are rho = acos(q.q*)/pi and acos(t.t*)/pi (Eq. 25/26);
   - Table II gives MATLAB times of 0.56 ms (QuEst 7) and 0.77 ms (QuEst 6).

   I used that protocol for the harness.
3. Dockerfile on `ros:noetic-ros-base-focal`. First build: an apt download failed partway (`Failed to fetch ... libopencv-stitching4.2 ... Connection failed`). I added `Acquire::Retries "10"`. The apt layer took about 22 minutes because the mirror was slow, about 360 kB/s.
4. `fatal error: opencv2/xfeatures2d.hpp: No such file or directory`: Ubuntu's `libopencv-contrib-dev` ships without the nonfree `xfeatures2d` module. I added `docker/build_opencv.sh`, which builds OpenCV 4.2.0 + contrib (core, imgproc, imgcodecs, highgui, features2d, calib3d, flann, xfeatures2d) with `OPENCV_ENABLE_NONFREE=ON` into /usr/local. That is the same 4.2 ABI the cv_bridge package uses, and the rpath points at /usr/local. The first attempt failed on a truncated GitHub tarball (`gzip: stdin: unexpected end of file`), so I switched to a curl download with resume and retries. The OpenCV build takes about 7.5 minutes.
5. `QuEst.cpp:305: error: cannot convert 'int' to 'cv::DrawMatchesFlags'`. In OpenCV 4 the flag is an enum class. `build.sh` makes a build copy with the two bare `4` arguments changed to `DrawMatchesFlags(4)`, and force-includes `opencv2/imgproc/types_c.h` for `CV_BGR2GRAY`. The upstream file is not modified. After this the node and the harness both compiled. `ldd` shows every library resolving: xfeatures2d and core from /usr/local, roscpp from /opt/ros.
6. Harness (`docker/quest_harness.cpp`). It `#include`s a copy of the patched file with the 4 debug `cout` lines removed (`strip_debug.sh`) and `main` renamed. The synthetic scene:
   - f = 525 px, 640x480 image;
   - points with x, y in [-2, 2] and z in [4, 8];
   - rotation up to 30 deg about a random axis, t in [-1, 1]^3;
   - both views must see every point;
   - Gaussian noise on all four pixel coordinates.

   It reports three modes:
   - (A) the 5-point solve with the candidate closest to ground truth (the paper's protocol);
   - (B) the upstream `QuEst_fit`: a 6-point sample, L1-normalised as in `QuEst_RANSAC`, with the candidate chosen by `QuatResidue`;
   - (C) the upstream `ransac` on 30 points with 20% outliers.

   It also measures runtime and writes 200 problems per noise level to a CSV.
7. `docker/compare_matlab.m` runs the MATLAB `QuEst_5Pt_Ver5_2` and the shipped `QuEst_Ver1_1` (which uses Ver7_8_spd) in Octave 5.2 on those problems.

## Result

`docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo` (about 50 s):

```
 sigma_px |  A: mean rhoR  med rhoR   med dR(deg)  mean rho_t  med rho_t  med dt(deg) | B: med rhoR  med rho_t  B_ok(<1deg)
     0.00 |   5.559e-09  0.000e+00      0.0000   7.302e-08  4.743e-09      0.0000 |  0.000e+00  4.743e-09     1.000
     0.10 |   2.376e-03  1.453e-03      0.5230   1.932e-02  1.005e-02      1.8093 |  6.725e-03  7.678e-02     0.425
     0.25 |   4.265e-03  3.074e-03      1.1068   4.115e-02  2.144e-02      3.8601 |  1.443e-02  2.039e-01     0.194
     0.50 |   6.217e-03  4.630e-03      1.6669   6.963e-02  3.902e-02      7.0238 |  1.620e-02  2.333e-01     0.088
     1.00 |   8.365e-03  6.893e-03      2.4814   1.076e-01  6.085e-02     10.9522 |  1.816e-02  2.592e-01     0.031
     2.00 |   1.057e-02  9.298e-03      3.3472   1.560e-01  1.020e-01     18.3553 |  1.961e-02  2.781e-01     0.019
     5.00 |   1.333e-02  1.246e-02      4.4849   2.152e-01  1.644e-01     29.5831 |  2.228e-02  3.184e-01     0.004
    10.00 |   1.520e-02  1.466e-02      5.2791   2.751e-01  2.155e-01     38.7928 |  2.530e-02  3.760e-01     0.000

[harness] mean runtime per 5-point solve (single thread, -O3):
  QuEst_5Pt_Ver5_2 (35 quaternion candidates): 407.6 us
  FindTrans for all 35 candidates (SVD 15x13 each): 1568.6 us
  total QuEst (rotation + translation for 35 cand.): 2.0 ms
  upstream QuEst_fit (solve + residue pick + 1 FindTrans): 539.0 us
C) Upstream QuEst::ransac (...), 30 pts, 20% outliers, 0.3 px noise
  runs=20  median dR=0.354 deg  median dt=1.204 deg  runs with >=20/24 inliers kept and <=1 outlier accepted: 17/20
[harness] noise-free: median rhoR=0.000e+00, fraction with rhoR<1e-6: 0.999
[harness] CHECK: PASS

 sigma_px | C++ med rhoR  Oct-A med rhoR  Oct-B med rhoR | C++ med rho_t  Oct-A med rho_t  Oct-B med rho_t | med |q_cpp-q_octA| (rho)
     0.00 |    0.000e+00      0.000e+00      0.000e+00 |     4.743e-09        0.000e+00        0.000e+00 |  0.000e+00
     0.10 |    1.727e-03      1.727e-03      1.825e-03 |     1.191e-02        1.191e-02        1.286e-02 |  0.000e+00
     1.00 |    6.972e-03      6.972e-03      1.012e-02 |     6.393e-02        6.371e-02        1.156e-01 |  0.000e+00
    10.00 |    1.434e-02      1.420e-02      2.359e-02 |     2.239e-01        2.230e-01        3.214e-01 |  4.743e-09
[octave] mean time per call: Ver5_2 2.99 ms, QuEst_Ver1_1 (Ver7_8_spd + translations) 10.95 ms (interpreted Octave)
[octave] C++ and MATLAB (Ver5_2) agree: PASS
[demo] RESULT: PASS
```

Comparison with the paper:
- The paper's metric gives the same qualitative picture: the solution is exact without noise, and the rotation error grows slowly and stays below about 0.015 (about 5 deg) even at 10 px.
- The translation direction is much more noise-sensitive than the rotation: rho_t is about 0.2 at 10 px. This matches the shape of Fig. 3 in arXiv:1704.02672.
- The arXiv figures use 6 and 7 points and a different scene scale, so the absolute values are not directly comparable. I could not access the RA-L 5-point figures (IEEE paywall).
- Runtime: 0.41 ms for the rotation part in C++. Adding the translations for all 35 candidates (Eigen JacobiSVD) brings it to 2.0 ms. The paper reports 0.56-0.77 ms for the MATLAB 6/7-point versions.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KavehFathian__QuEst.git
cd KavehFathian__QuEst
docker build --progress=plain -t osrr/kavehfathian__quest:demo .
docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo                                   # 1000 trials/level
docker run --rm --name osrr_quest osrr/kavehfathian__quest:demo /opt/quest/docker/run_demo.sh 5000 # more trials
```

## Limitations / notes

- I built the ROS node but did not launch it. It needs live synchronized `/cam1`/`/cam2` image topics, a display for its `imshow`/`waitKey(0)` (which block), and a hard-coded image path. The demo tests the solver part of the paper, which is what the paper is about.
- The upstream candidate selection (mode B: `QuatResidue` on a 6-point sample) is fragile under noise. At 0.1 px only 43% of trials land within 1 deg, against a 0.52 deg median in mode A. The paper's protocol (closest to ground truth) hides this ambiguity.
- The upstream RANSAC uses `QuEst_distance` with a fixed threshold of 1e-6 on L1-normalised coordinates. With 0.3 px noise it found the inlier set in 17 of 20 runs.
- The MATLAB default `QuEst_Ver1_1` uses `QuEst_5Pt_Ver7_8_spd` (5th-root formulation). In Octave it is noticeably less accurate under noise than `Ver5_2`: median rho_R 0.0236 against 0.0142 at 10 px. The C++ port follows `Ver5_2` and matches it exactly.
- The FindTrans debug prints are removed only in the harness copy. The built node keeps them, as upstream.
- The image is 3.23 GB, mostly from the ROS base image and Octave.
