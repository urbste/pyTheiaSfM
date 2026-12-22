# pyTheia 2.0: nanobind bindings, typed stubs, free-threaded Python

Date: 2026-12-22. Supersedes `docs/plans/2026-07-11-nanobind-migration.md` on
`cursor/nanobind-migration-plan-eb29` (nanobind 2.9.2, cut 73 commits behind 1.4.2).

## Order of work

Decided 2026-12-22: **2.0.0 ships with nanobind.** Work happens on `feat/nanobind`, branched
from `feat/native-ba-remove-ceres` (ed424653). master gets one merge, after the port works.
pybind11 is removed completely. To keep binding and solver regressions apart, the pybind11
build of ed424653 is the reference: API snapshot, tests and same-seed results.

nanobind 3.1.0 is a pip build requirement, not vendored. Wheels build on the stock
`manylinux_2_28` image; the old `urbste/pytheia_base` image is no longer used.

## Starting point (measured 2026-12-22)

| Item | Value |
|---|---|
| Binding sources | 5,439 lines, of which `sfm/sfm.cc` 3,504 |
| `class_` / `enum_` / `.def` in sfm.cc | 135 / 27 across all files; 673 `.def` in sfm.cc |
| Extension size | 16.5 MB |
| Tests | 489 passed, 8 skipped (Python 3.12) |
| Stubs | 2,259 of 2,259 functions are `(*args, **kwargs)`: no type information |
| GIL release sites | 5 |
| Wheels | cp39 to cp313, manylinux_2_28 x86_64; CI runs no tests |

The stubs are empty because `disable_function_signatures()` in `pytheia_pybind.cc`
removes the signatures that pybind11-stubgen reads.

## Phase 1 and 2 results (2026-12-22)

pybind11 3.1.0, GCC 11, `-DCMAKE_BUILD_TYPE=Release`, Python 3.12, 16 cores, 13 GB RAM,
on a machine which was also running other builds.

| Item | Before the split | After |
|---|---|---|
| Extension size | 16,488,376 bytes | 16,872,856 bytes |
| Largest translation unit | `sfm.cc` 146 s, 4.6 GB | `camera_models.cc` 22 s, 1.2 GB (peak 1.3 GB in `bundle_adjustment.cc`) |
| All binding units, one after the other | 237 s | 258 s |
| Tests | 489 passed, 8 skipped | 647 passed, 8 skipped (158 new) |

Call overhead of the pybind11 build (`dev/benchmarks/binding_call_overhead.py`, best of 7):

| Call | ns |
|---|---|
| Camera.FocalLength | 127 |
| Reconstruction.View | 199 |
| Camera.GetPosition | 466 |
| Camera.GetOrientationAsRotationMatrix | 517 |
| Camera.SetPosition(array) | 625 |
| Camera.SetPosition(list) | 874 |
| Camera.ProjectPoint | 1,041 |
| View.MutableCamera + SetPosition | 1,152 |
| math.SE3d construct | 1,823 |
| math.SE3d * point | 3,012 |
| mvs.ViewSelectionMVSNet | 41,429 |

The reference build is kept in `worktrees/reference_pybind11/` (not in git).

What pybind11 does today, pinned in `pytests/binding/` and relevant for the gates of
phases 3 and 4:

- Eigen fields are **read-only** views: `feature.point[0] = x` raises `ValueError`.
- `Prior.value` returns a writable copy: `prior.focal_length.value[0] = x` is silently lost.
- Integer arguments reject `float` and `np.float64` but accept and truncate `np.float32`.
- All free functions with arguments already have `py::arg` names.

## Phase 0: fixes on the native-BA branch

- [ ] **Blocker: `ParallelFor` hangs after `fork()`.** `ParallelForPool` keeps its workers;
      a forked child inherits the bookkeeping but not the threads, and waits forever.
      Reproduced with `TrackEstimator` at `num_threads=4`: fine if forked before the pool
      starts, hangs if forked after. master creates threads per call and has no such pool.
      Fix: `pthread_atfork` child handler that installs a fresh pool (never destroy the
      inherited one). Add the reproduction as a pytest with a timeout.
- [ ] Commit the packaging edits still open in the working tree (6 files).
- [ ] State in `releases.md` that 2.0 needs Python 3.10 (nanobind 3) and 1.x was the last for 3.9.
- [ ] PyPI's newest version is 1.2.1 although v1.4.1 and v1.4.2 are tagged. Find out why
      the upload did not happen before relying on it for 2.0.0.
- [ ] Add cp314 to the wheel matrix; run pytest against the built wheel in CI.
- [ ] Run the Taawn_Algo tests and one reference reconstruction against the wheel.

## Phase 1: safety net (still pybind11)

- [x] Snapshot the public API to JSON: modules, classes, methods, argument names, defaults,
      enum members. Tool: `dev/api_snapshot.py`. Every later phase diffs against it.
- [x] Take over from the July branch: `pytests/binding/` (reference lifetime, camera
      polymorphism), the import smoke test, `dev/benchmarks/binding_call_overhead.py`.
      Do not take over its ported `.cc` files; they miss 73+ commits of bindings.
- [x] Record compile time, binary size and call overhead of 2.0.0.

Gate: snapshot reproducible, all tests green.

## Phase 2: restructure (still pybind11, no behaviour change)

Splitting first lets the port run in parallel per file.

    src/pytheia/
      module.cc            entry point only
      bindings.h           shared includes, aliases, helpers
      sfm/ camera_models.cc camera.cc pose.cc ransac_estimators.cc triangulation.cc
           two_view.cc view_track.cc reconstruction.cc reconstruction_estimator.cc
           bundle_adjustment.cc rotation_estimation.cc position_estimation.cc
           transformation.cc view_graph.cc init_free.cc
      io/ math/ matching/ mvs/ solvers/

- [x] One `void Bind…(module&)` per file; base classes registered before derived ones.
- [x] One helper for the 12 near-identical camera model blocks.
- [x] Delete about 33 lines of commented-out bindings.
- [x] Name the arguments of the remaining 7 of 139 free functions.
- [ ] `*_wrapper.h` in the core (126 mentions) exists for Python. Move wrappers next to
      their bindings only where nothing in C++ uses them.

Gate: API snapshot identical, all tests green.

## Phase 3: nanobind spike, go / no-go

Pin nanobind 3.1.0 (3.0.0 was yanked). Port `math`, `mvs` and `camera.cc` in a sidecar
module and answer three questions:

1. **Lists as vectors.** The July port rejected `SetPosition([0, 0, 0])` and
   `prior.focal_length.value = [900]`. A rough search finds 76 such places in tests,
   examples and Taawn_Algo. Preferred: a project-local Eigen caster that falls back to
   `numpy.asarray`, so user code keeps working.
2. **Call overhead.** In July, Eigen-returning calls were 1.3 to 2.2x slower than pybind11
   and accessors about 3x faster. nanobind 2.13 sped up ndarray exchange; measure again.
3. **Eigen 5** compiles with nanobind's casters (not stated in its docs).

Gate: lists still accepted, or you accept the break; no Eigen call more than 1.5x slower.

## Phase 4: port

One extension cannot mix both libraries, so files are ported in parallel and linked once.

- [ ] Mechanical renames by script, then by hand:
  - `shared_ptr` / `unique_ptr` holder arguments removed from `class_`
  - lambda constructors to placement new or `nb::new_`
  - `py::array_t` in the bulk two-view functions to `nb::ndarray`
  - every `reference_internal` site checked by a lifetime test
  - optional pointer arguments marked `.none()`
  - integer arguments: nanobind now rejects floats; list affected calls in the notes
- [ ] Remove `libraries/pybind11` and `disable_function_signatures()`.

Gate: API snapshot differs only by listed items; all tests green; Taawn_Algo tests green;
same-seed reconstructions equal 2.0.0.

## Phase 5: stubs

- [ ] `nanobind_add_stub(RECURSIVE …, MARKER_FILE py.typed)`; delete the stubgen code in
      `setup.py` and `dev/generate_stubs.sh`.
- [ ] Pattern file or `nb::sig` for what stubgen cannot infer (array shapes, bulk dicts).
- [ ] CI: regenerate and fail on a diff; run pyright on the stubs and `pyexamples/`; fail
      on any `*args, **kwargs`.

## Phase 6: GIL and free-threading

- [ ] **Release the GIL in long C++ calls** (bundle adjustment, estimators, RANSAC,
      triangulation, I/O). This helps on every Python version, including 3.10.
- [ ] Mark the module `FREE_THREADED`. Without it, importing pytheia turns the GIL back on
      for the whole process.
- [ ] Audit shared state: `default_seed_override` is atomic, the RNG is `thread_local`, and
      `ParallelForPool` runs a second concurrent caller serially. Log sink still to check.
- [ ] Contract: different `Reconstruction` objects may be used from different threads;
      concurrent writes to one object need a lock in the caller. Document it.
- [ ] Stress tests on 3.14t and 3.15t, plus one ThreadSanitizer run.

## Phase 7: packaging, merge to master, release 2.0.0

- [ ] `setup.py` to scikit-build-core; cibuildwheel >= 4.2.
- [ ] Wheels: cp310, cp311, cp312-abi3 (covers 3.12 to 3.15 and later), cp314t, cp315t.
- [ ] Try nanobind split mode afterwards: one abi3 wheel from 3.10 and one abi3t wheel for
      3.15t, at the price of a runtime dependency on `nanobind-backend`.
- [ ] Release candidate on PyPI, pinned in Taawn_Algo, then the release. Update AGENTS.md,
      building docs and add a migration page.

## Orchestration

The main session plans, reviews diffs and runs the gates. Implementation runs on Sonnet
subagents, each in its own worktree and owning a fixed set of files.

| Phase | Agents | Split |
|---|---|---|
| 0 | 1 | fork fix and test, then release chores |
| 1 | 2 | API snapshot; tests and benchmark from the July branch |
| 2 | 1 | one owner, because everything comes out of one file |
| 3 | 1 | spike |
| 4 | 3 | cameras, math, io, solvers / reconstruction, views, estimators / BA, rotation, position, init-free |
| 5, 6, 7 | 1 each | 5 and 6 can overlap |

At most 3 agents compile at once with `-j4`: the machine has 13 GB of RAM.

## Decisions after the spike (2026-12-22): go

Measured with nanobind 3.1.0, GCC 11.4, Python 3.12 (ns per call, pybind11 / stock nanobind /
own caster): `Vector3d` argument 494 / 137 / 93, `Vector3d` return 295 / 655 / 309,
`Matrix3d` return 293 / 762 / 346, integer accessor 54 / 22 / 23.

- **Eigen:** every file includes `eigen_caster.h` through `bindings.h`, never
  `nanobind/eigen/dense.h` alone. It accepts lists, tuples and `(3,1)` arrays like pybind11.
- **Enums:** `nb::is_arithmetic()` everywhere, so `int(e)`, hashing and integer arguments keep
  working. New: `E.A == 1` is True, and unknown values such as `E(1000)` raise.
- **Fields:** Eigen fields become writable in place (`feature.point[0] = x`); pybind11 raised.
- **Lifetime:** estimators which store a `Reconstruction` get `nb::keep_alive`.
- **None** is rejected for references and pointers unless the C++ code handles it.
- **Port by one agent:** compiles are serialized by RAM anyway, and the renames are scripted.
- pybind11 reference build: `worktrees/reference_pybind11`.
