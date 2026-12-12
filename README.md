# visual-slam

A visual frontend written in C++17, together with a **prototype that reconstructs from two views**. From OpenCV come
ORB, optical flow, estimation of models that is robust, and decomposition of pose; the project itself
implements the bookkeeping of tracks, the selection of pairs, gates on geometric quality, and a
DLT triangulator that has no dependencies. By default the build runs offline, needing no
camera, display, GPU, downloaded dataset or access to a network.

[![CI](https://github.com/Dadabeee/visual-slam/actions/workflows/ci.yml/badge.svg)](https://github.com/Dadabeee/visual-slam/actions/workflows/ci.yml)

The prototype is meant for research and teaching. Every cloud belongs to a single pair of camera views
and carries a scale of its own that is unknown. It does **not** estimate a trajectory in the world that persists,
align clouds that follow one another, run bundle adjustment, relocalize, or
close loops. The viewer for a webcam, which is optional, illustrates things qualitatively; neither a
real-time rate nor accuracy on a real camera is claimed.

## Building and running offline

On Ubuntu or Debian you need a compiler that supports C++17, CMake 3.16 or newer, and OpenCV 4:

```sh
sudo apt-get update
sudo apt-get install -y build-essential cmake libopencv-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
./build/src/offline_demo --output build/my-demo
python3 scripts/verify_demo.py build/my-demo  # optional standard-library artifact audit
```

On Windows, use a developer shell from Visual Studio together with an OpenCV SDK built for the matching MSVC:

```powershell
cmake -S . -B build -DOpenCV_DIR="C:/opencv/build/x64/vc16/lib"
cmake --build build --config Release --parallel 2
$env:PATH = "C:/opencv/build/x64/vc16/bin;" + $env:PATH
ctest --test-dir build -C Release --output-on-failure
./build/src/Release/offline_demo.exe --output build/my-demo
```

When a launcher on Windows does not pass along the search path for DLLs, copy the release
`opencv_world*.dll` next to the Release test and demo executables, which are disposable. Match
Debug executables with the debug DLL. The run that was recorded used the official OpenCV
4.14.0 SDK for MSVC, MSVC 19.44.35228, CMake 4.2.1 and Ninja, in Release with `/W4 /WX`.
Neither a GUI nor a webcam was involved.

Options:

| Option | Default | What it does |
|---|---|---|
| `BUILD_TESTS` | ON | Six headless CTests that are bounded |
| `BUILD_VIEWERS` | OFF | Optional executables for the camera and OpenGL, plus their dependencies |
| `WARNINGS_AS_ERRORS` | ON | Either `-Wall -Wextra -Werror`, or `/W4 /WX` with MSVC |
| `ENABLE_SANITIZERS` | OFF | AddressSanitizer and UndefinedBehaviorSanitizer for GCC or Clang |
| `ENABLE_NATIVE_ARCH` | OFF | Tuning for the local CPU, for Release builds with GCC or Clang |
| `BUILD_BENCHMARKS` | OFF | Legacy timing harnesses; requires `BUILD_TESTS=ON` |

## A recorded demonstration on synthetic data

[examples/offline](examples/offline) holds the actual output of
`offline_demo --output examples/offline`, run with seed 2026, a single OpenCV thread and
OpenCL turned off. These observations are **synthetic and generated**, not a recording from a camera.
Before anything is exported, the executable checks the bounds on accuracy:

| Experiment | Accepted observations | Error in rotation | Error in translation direction | RMSE in 3D |
|---|---:|---:|---:|---:|
| Clean, known scene that is not planar | 240/240 | 0.0000064° | 0.0000245° | 0.0000042 scene units |
| Uniform noise of ±0.15 px, plus 35 mismatches | 205 of 240 | 0.113° | 2.549° | 0.0943 scene units |
| A separate image warp of (4,3) px | 500 tracks over time | — | — | 0.00110 px median displacement error |

In the geometry experiment there are 240 known 3D points that are not planar, at depths from 4 to 8
in arbitrary scene units, with calibrated pinhole projection, a rotation of 5° and a known
translation of (-0.6, 0.02, 0.04). In the mismatch case, every seventh
observation in the second view is replaced by the pixel of a different point. At first, the RANSAC consensus
there is 206 observations, and 205 of them pass the gates on pose, depth, angle and reprojection, among them
none of the known mismatches. Only true correspondences that were retained are counted in the RMSE, while rejected
points and mismatches that were retained are reported separately.

The translation that is recovered has norm 1. The ground-truth RMSE becomes possible by multiplying the estimated
structure by the **known synthetic baseline** of 0.601664 scene units.
Only the experiment has access to this scale; from these pixels alone, a monocular deployment cannot
work it out.

A known affine warp in 2D is tracked independently by the frontend experiment. The mapper
experiment is given known IDs of correspondences from the geometric fixture. This
demonstration makes no claim of reconstructing end to end from those warped
images.

| Artifact | What it contains |
|---|---|
| `scene.csv` | The known 3D scene, noisy pixels and explicit flags for mismatches |
| `estimated_points.csv` | Indices of accepted inputs and the estimated coordinates in camera 1 |
| `cloud.ply` | The same estimated synthetic cloud, expressed in unit-baseline coordinates |
| `tracking.csv` | Pixels from the previous and current frames, IDs, and flags for temporal matches |
| `metrics.csv` | Consensus of the model, counts that were accepted, and metrics for ground truth and quality |
| `report.json` | The seed, noise and baseline, plus provenance of the compiler, OpenCV, the frontend and the pair |

If runs are repeated in the environment that was recorded, the same six files come out. The optional audit in Python, which uses only the standard library, recomputes the metrics for pose,
structure, reprojection and the warp from the records that were exported, and checks
that the CSV and PLY agree. Results may change with OpenCV
versions, with implementations of floating point and with robust estimation, so tests check tolerances that are
independent instead of the exact bytes of a snapshot.
Outputs from fresh CI runs are uploaded as artifacts, and the recorded files are a reference run that is labeled as such.

## Contracts and evidence

- **Tracking:** timestamps must strictly increase, and the resolution of images stays fixed until
  `reset()` is called. Inputs are 8-bit images, not empty, in gray, BGR or BGRA. Each observation has
  a pixel and an ID that is unique. For tracks that survive, IDs persist, and within one tracker instance they are
  never reused, even after a reset. If the instance is replaced,
  the mapper has to be reset.
- **New observations:** every result array has the same size. For features that were newly detected,
  previous=current serves as a placeholder and `inliers=false` is set; these are
  not correspondences over time. Quality is the number of previous observations that were retained divided
  by the previous count, taken before topping up. At initialization, quality is zero.
- **Reconstruction:** pixels that are matched must already be undistorted, and they must use a pinhole calibration that is known,
  has a positive focal length and zero skew, at the same resolution of the image.
  Before a model is fitted, the median displacement of observed pixels has to be larger than the
  pixel threshold configured for RANSAC, which defaults to 1 px. Being conservative, this gate rejects
  noise from a stationary camera, and a stationary majority that has moving outliers, before an
  arbitrary estimated rotation could fabricate separation between rays. It may also skip
  motion that is valid when the displacement in the image is very small or cancels out.
  When there are at least eight inliers, the five-point model from RANSAC is refined from its consensus by
  fitting with the calibrated eight-point method and by using essential singular values of (s,s,0).
  Recovering the pose, and then the custom DLT, require positive depth in both
  views, a ray angle of 1°, and a reprojection error of at most 2 px. The depth limit of 100 is expressed in
  units of the baseline. The count of the consensus and the count finally accepted are different things.
- **Mapper for pairs:** an attempt is triggered by displacement of pixels, and rotation can cause
  displacement even when depth cannot be observed. The gate on the reconstruction angle deals with
  the cases that were tested of pure rotation and low baseline. Clouds carry the indices of the accepted updates for
  the reference and the current view, and later updates mark cached clouds as stale. When tracks are lost,
  the old cloud is cleared. New pairs that succeed replace it, without any alignment globally.
- **Utility for memory:** `MemoryPool<T>` keeps its slab within the byte budget that was requested,
  alignment included, and budgets that are tiny give zero capacity. Operations on raw slots are
  O(1), run on a single thread, and require that owned slots are returned exactly once. Callers
  manage how long objects live, and constructors and destructors may allocate. The pool is a
  utility that stands alone and does not bound heap usage by OpenCV or the frontend. The memory reported for a frame
  is an approximate owned payload, leaving out overhead from the allocator and from temporaries.

Tests rely on analytic pinhole projection that is independent, and on known non-planar 3D
truth, across three seeds; the custom DLT is also compared against the separate SVD
triangulator in OpenCV. They check scenes with noise and mismatches, pure rotation, a baseline that is
inadequate, calibration or configuration that is invalid, points that are not finite, fresh IDs,
timestamps, alignment after topping up or losing tracks, two distinct coordinate frames of the mapper,
invalidation of cached clouds, strict budgets of the pool, and storage that is over-aligned.
Rather than passing NaNs silently, `CHECK_NEAR` rejects them.

This evidence is bounded and is not a general proof of observability. Scenes that are planar,
poor calibration, texture that repeats, large rates of outliers and weak baselines
can still lead to failure or to a pose that is unreliable. The DLT solver based on normal equations is
meant for teaching and, in difficult cases, is less well conditioned than direct SVD, and there is
no nonlinear bundle adjustment and no general classifier of degeneracy.

## Optional viewers and harnesses for timing

```sh
sudo apt-get install -y libgl1-mesa-dev libglew-dev libglfw3-dev libglm-dev
cmake -S . -B build-viewers -DBUILD_VIEWERS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-viewers --parallel 2
./build-viewers/src/camera_test
./build-viewers/src/camera_3d
```

Running these targets requires a display, OpenGL 3.3 and a webcam. CI on Ubuntu
compiles the viewers and runs only tests that are headless, so interaction with hardware is not
validated. The 3D viewer guesses the intrinsics and, for display, centers and rescales each cloud of a pair.
Its initial fallback to a frontal plane, the cached cloud and the cloud of a new pair
are labeled, and coordinates used for display are not a metric map of the world.

The legacy `benchmark_slam` and `performance_test` are harnesses for exploratory timing on synthetic data,
not a dataset for reproducible accuracy and not a guarantee of real time. They
include workloads that are random or seeded from the time, and they do not provide raw repeated
trials under control or comparisons normalized by hardware. No recommendation about performance follows
from the timings they produce.

See [architecture](docs/ARCHITECTURE.md) and [contributing](CONTRIBUTING.md).
Conventions for calibration, pose and triangulation follow the
[OpenCV calib3d documentation](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).
