# API Reference {#chapter-api}

The chapters below document the underlying **C++** Theia library (classes, functions, and conventions). pyTheia exposes the same concepts through Python bindings; see [Python API overview](python_wrapper.md) for import layout and stubs. For a compact dual-language usage map aimed at coding agents, see [Agent usage guide](agent_usage.md). For runnable scripts see [Examples showcase](examples_showcase.md).

- [Methods in 2.0](methods.md) — catalogue of the implemented methods, their options and references  
- [Image](image.md) — scope of image handling in pyTheia (Python / OpenCV)  
- [Ransac](ransac.md) — robust estimation interfaces  
- [Pose](pose.md) — absolute and relative pose / resectioning  
- [Estimators](estimators.md) — RANSAC-wrapped pose and two-view estimators (`src/theia/sfm/estimators`)  
- [Global pose estimation](global_pose_estimation.md) — rotation averaging and global positions (`src/theia/sfm/global_pose_estimation`)  
- [Math](math.md) — math utilities and solvers  
- [Cameras](cameras.md) — camera models and projection  
- [SfM](sfm.md) — reconstruction, pipelines, core data structures  
- [Triangulation](triangulation.md) — multi-view point estimation and robust triangulation  
- [View graph](view_graph.md) — image pairs, `TwoViewInfo`, graph utilities  
- [Rigs](rigs.md) — stereo / multi-camera `CameraRig`, captures, incremental & global reconstructors  
- [Matching](matching.md) — correspondences, match database, `FeatureMatcherOptions` (`src/pytheia/matching`)  
- [MVS](mvs.md) — view selection for MVSNet-style pipelines (`pytheia.mvs`)  
- [Bundle adjustment](bundle_adjustment.md) — joint refinement of cameras and points  
- [The native optimizer](optimizer.md) — solvers, mathematics and the `theia::opt` C++ API  
- [Transformations](transformations.md) — Sim3 / Umeyama alignment, gDLS, transform reconstructions  
- [IO](io.md) — reading and writing reconstruction data  
