# Architecture

By default the build targets a prototype of a visual frontend and of reconstruction from two views, running
headless. The interactive viewers are optional, and there is no global SLAM estimator.

## Data, and who owns it

`Frame` makes a copy of an 8-bit image that is not empty, owns the grayscale pixels together with the ORB
features extracted from them, and provides a timestamp from a steady clock. The estimate of its payload memory
counts the stored features and descriptors, but leaves out the overhead of the allocator and the temporary
allocations OpenCV makes.

`FeatureTracker` takes frames that are strictly in order and share one resolution. Lucas–Kanade flow, run
forward and then backward, checks the status, the error, the bounds and a round trip within 1 px. When it is valid,
the RANSAC mask of the fundamental matrix rejects further flow tracks; when estimating that model
fails, the tracks validated by flow are kept, so nothing implies an epipolar guarantee in every case.
Tracks that survive keep their IDs. Detection of ORB under a mask adds observations, up to 500 at most,
that get new IDs and have no match in the previous frame. The four result arrays stay aligned.
Retention is measured before topping up; a reset clears the state of frames but not the counter of IDs.
These components that hold state run on one thread only.

`IncrementalMapper` keeps a reference mapping IDs to pixels. It requires IDs that are unique and not negative,
and matching arrays that are finite; an invalid update that is rejected leaves the state as it was.
When the median displacement of pixels is large enough, a two-view attempt is made, and on failure an
optional re-anchoring for wide movement follows. This heuristic only chooses pairs; it does not
estimate a baseline with rotation compensated. When too few identities are shared, the mapper re-anchors and
empties the old cloud. A pair that succeeds becomes the new reference, and its cloud takes the place of the
old one. Updates after that flag a kept cloud as stale, even if no reconstruction
was tried. The indices of pairs count the mapper updates that were accepted, not timestamps.

`TwoViewReconstruction` checks the pinhole calibration and the thresholds when it is
constructed. Observations that are invalid, or a model estimation that fails, give back an empty result
marked as unsuccessful. Before any fit, the median displacement of observed pixels has to be
larger than the pixel threshold of RANSAC (1 px by default). This cautious gate on the scale of measurement
turns away noise from a camera that is still, even with a minority of outliers that move; it may also
turn away real motion whose displacement in the image is small or is cancelled out by rotation.
It does not classify degeneracy in general. A consensus comes from essential RANSAC with five points. Whenever eight
points or more are at hand, a calibrated eight-point fit with normalisation and a projection by SVD onto
(s,s,0) refine the minimal model taken from that consensus. Recovery
next checks cheirality; a custom DLT with rows normalised checks that results are finite, that depth is positive in
both views, the angle between rays and the reprojection error in both views. The consensus of the initial model and
the count of accepted points are reported apart. The refinement is linear, not
bundle adjustment; a small residual in the image does not prove by itself that the
structure is accurate.

## Coordinates, and what is not covered

For every pair, `X2 = R*X1 + t` and `|t| = 1`, and the pixels satisfy
`x ~ K[R|t]X`. The structure that comes out is given in the coordinate frame of the first camera,
in units of the baseline. A later pair has its own frame and a scale that is unknown;
poses are not composed and scales are not aligned. The optional OpenGL viewer
recentres and rescales a cloud purely for showing it, and the calibration of its webcam is a guess.

`geometry.h` depends on the standard library alone: a symmetric Jacobi eigensolver solves the
DLT through its normal equations. Tests against pinhole truth that is independent, and against the SVD of OpenCV, check chosen
cases that are well conditioned. Extreme conditioning and detecting degeneracy in general
are still limitations.

`MemoryPool<T>` is a stand-alone utility for raw slots on a single thread. The byte budget, alignment included,
bounds its slab. After construction, allocating and deallocating never call
the heap, though the constructors and destructors of objects may. A slot can be given back only once, and only if it is
owned and allocated; callers have to destroy live objects before they destroy or
replace the pool. It is not used to put a cap on all the memory of the pipeline or of OpenCV.

## Evidence offline

`tests/synthetic_scene.h` supplies ground truth that is not planar and is projected independently,
a mask of known mismatches, and a 2D texture warped on its own. `offline_demo` checks the
tolerances against ground truth before it exports CSV, PLY and JSON. The test of the geometric mapper
relies on known IDs; the test warping the frontend is an experiment on observations kept apart.
Neither one amounts to an evaluation from end to end with a real camera. CTest covers three
geometric seeds, the bookkeeping over time, how fresh pairs are, the contracts on failure and the
boundaries of memory. CI compiles the optional viewers without asking for a camera or a
display, and in a separate job runs the sanitizer tests headless.
