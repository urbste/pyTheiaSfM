# Threads and the GIL {#chapter-threading}

Long running functions release the Python GIL, so calls on **different objects** run in parallel from a `ThreadPoolExecutor` or `threading`. The extension also supports free-threaded CPython (`python3.14t`): importing pytheia leaves the GIL off.

```python
from concurrent.futures import ThreadPoolExecutor
import pytheia as pt

options = pt.sfm.BundleAdjustmentOptions()
options.num_threads = 1  # one core per reconstruction
with ThreadPoolExecutor(max_workers=4) as pool:
    summaries = list(pool.map(
        lambda recon: pt.sfm.BundleAdjustReconstruction(options, recon),
        reconstructions))
```

## The contract

pytheia objects do not lock themselves.

- **Different objects** may be used from different threads.
- **Reading** one object from several threads is fine, as long as nothing modifies it at the same time.
- **Writing** to an object which another thread reads or writes needs a lock in your code. A function which takes a reconstruction, view graph or estimator and changes it (bundle adjustment, triangulation, reconstruction estimators, ...) is a write for as long as it runs.

This applies to ordinary (GIL) Python too: while a bundle adjustment runs, other threads run as well and must not touch that reconstruction. The same holds for the options passed to a running call, for estimator objects (`TrackEstimator`, position and rotation estimators, the pose graph optimizer and the arrays returned by its `variable_poses()`), and for views, tracks and arrays which point into an object.

## Objects which share state

Some objects which look separate are not.

- **Camera intrinsics are shared.** Copying a camera or a view copies a reference to its intrinsics, not the values. A reconstruction made with `CreateEstimatedSubreconstruction` therefore shares the intrinsics with its source, as does `Camera(camera)` or the result of `view.Camera()`. Optimizing the intrinsics of one while another thread uses the other needs a lock. Writing a reconstruction to a file and reading it back, or `Camera.DeepCopy`, gives independent intrinsics.
- **The default random seed** (`pt.solvers.SetDefaultRandomSeed`) and the log level are process-wide.

## References into reconstructions and view graphs

`Reconstruction.View`, `MutableView`, `Track`, `MutableTrack` and `ViewGraph.GetEdge` return references into the object, not copies. Removing the element destroys it:

| Call | Invalidates |
|------|-------------|
| `Reconstruction.RemoveView(view_id)` | references to that view |
| `Reconstruction.RemoveTrack(track_id)` | references to that track |
| `ViewGraph.RemoveEdge(id_1, id_2)` | the reference to that edge |
| `ViewGraph.RemoveView(view_id)` | references to all edges of that view |

Using an invalid reference is not detected and can end the process with a segmentation fault. The same holds for removals done by another pytheia function, for example one which filters a view graph. Read the values you need before removing, or ask the object again afterwards.

```python
view = reconstruction.View(view_id)
name = view.Name()              # a copy, stays valid
reconstruction.RemoveView(view_id)
del view                        # must not be used any more
```

## Random numbers

The random generator is one per thread. `RandomNumberGenerator(seed)` seeds the generator of the thread which **creates** it: if you create it on one thread and pass it to an estimator on another (for example in `RansacParameters.rng`), the seed does not apply there. For reproducible results from threads, use `pt.solvers.SetDefaultRandomSeed(seed)`, or create the generator in the thread which runs the estimator.

`DlsPnp` and `GdlsSimilarityTransform` draw from the C library's process-wide `rand()`, so their last digits can differ between concurrent and sequential runs.

## Which functions release the GIL

Bundle adjustment (all entry points and `BundleAdjuster.Optimize`), the reconstruction estimators, rotation and position estimators, the RANSAC and two-view estimators, `MLPnP`, `UPMLPnP`, `DlsPnp`, `SQPnP`, track estimation, view graph filtering, track building, the alignment and pose graph optimizers, the initialization-free stages, matching, MVS view selection, and reading and writing files.

Accessors, small geometry functions and the minimal solvers keep it: releasing would cost more than the call. Arguments are converted before the GIL is released, so changing a list or NumPy array from another thread during a call does not affect it.

## Threads inside pytheia

`num_threads` in the options controls parallelism inside one call. The internal worker pool serves one call at a time: a second caller which arrives while it is busy runs its loops on its own thread. When you run many calls in parallel, `num_threads = 1` for each is usually the better use of the cores.

## fork() and interpreter exit

`fork()` after using pytheia from several threads works. Do not fork **while** another thread is inside a pytheia call: the child would inherit locks which nothing releases. Join threads which call pytheia before the interpreter exits.
