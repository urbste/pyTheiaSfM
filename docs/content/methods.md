# Methods in 2.0 {#chapter-methods}

A catalogue of the methods in pyTheia 2.0 with the option or class which selects each of them. Python names are in `pt.sfm` unless a module is given; C++ names are in namespace `theia` under `src/theia/`. **New** and **changed** mark what differs from 1.4.2; unmarked methods were there before (they may have become faster, see [Releases](releases.md#release-2-0-0)).

`ReconstructionEstimatorOptions` is abbreviated to `REO`.

## Reconstruction pipelines {#methods-pipelines}

| Method | What it does | Select | Source (`sfm/`) | Reference |
|--------|--------------|--------|-----------------|-----------|
| Global (default) | Rotation averaging, view graph filtering, position estimation, triangulation, bundle adjustment. **Changed:** view graphs which are not parallel rigid use ART from the tracks if many views are loose ([details](global_pose_estimation.md#parallel-rigidity)). | `REO.reconstruction_estimator_type = GLOBAL`, `GlobalReconstructionEstimator` | `global_reconstruction_estimator.cc` | [SfM](sfm.md#global-sfm-pipeline) |
| Incremental | Starts from two views and adds views by resection. **Changed:** choice of views for partial bundle adjustment, weakly connected views, final retriangulation, choice of the initial pair (first the pairs with a median triangulation angle of at least 16 degrees, `min_initial_pair_triangulation_angle_degrees`). | `INCREMENTAL`, `IncrementalReconstructionEstimator` | `incremental_reconstruction_estimator.cc` | [PhotoTourism](bibliography.md#PhotoTourism), [VisualSfM](bibliography.md#VisualSfM) |
| Hybrid | Global rotations, then incremental positions; rotations are refined at the end. | `HYBRID`, `HybridReconstructionEstimator` | `hybrid_reconstruction_estimator.cc` | [CuiHSfM](bibliography.md#CuiHSfM) |
| Initialization-free (experimental) | Cameras and points from random starts. | `INIT_FREE`, `InitFreeReconstructionEstimator` | `init_free/` | [Initialization-free SfM](init_free.md) |
| Camera rigs | Incremental and global reconstruction of calibrated rigs. | `IncrementalRigReconstructor`, `GlobalRigReconstructor` | `incremental_rig_reconstructor.cc`, `global_rig_reconstructor.cc` | [Rigs](rigs.md) |

## Two-view geometry and absolute pose {#methods-pose}

Minimal solvers are in `sfm/pose/`, the RANSAC estimators in `sfm/estimators/`. Signatures: [Pose](pose.md), [Estimators](estimators.md).

| Method | Solver (Python / C++) | RANSAC estimator | Reference |
|--------|-----------------------|------------------|-----------|
| 5-point essential matrix (Sturm solver by default, **changed:** faster) | `FivePointRelativePose` | `EstimateRelativePose`, `EstimateEssentialMatrix` | [Nister](bibliography.md#Nister), [Stewenius5pt](bibliography.md#Stewenius5pt), [LarssonPoseLib](bibliography.md#LarssonPoseLib) |
| 8-point fundamental matrix | `NormalizedEightPointFundamentalMatrix` | `EstimateFundamentalMatrix`, `EstimateUncalibratedRelativePose` | [HartleyZisserman](bibliography.md#HartleyZisserman) |
| 7-point fundamental matrix (**changed:** faster and fixed) | `SevenPointFundamentalMatrix` | none | [HartleyZisserman](bibliography.md#HartleyZisserman) |
| Homography, also with radial distortion | `FourPointHomography` (**changed:** faster) | `EstimateHomography`, `EstimateRadialHomographyMatrix` | [HartleyZisserman](bibliography.md#HartleyZisserman), [Fitzgibbon](bibliography.md#Fitzgibbon) |
| Relative pose with monocular depth (3 points) | C++ `relative_pose_monodepth_3pt.h` | `EstimateMonoDepthRelativePose`, `...SharedFocal`, `...VaryingFocal` | [DingRePoseD2025](bibliography.md#DingRePoseD2025) |
| Relative pose with known or partly known rotation | `RelativePoseFromTwoPointsWithKnownRotation`, `ThreePointRelativePosePartialRotation`, `FourPointRelativePosePartialRotation` | `EstimateRelativePoseWithKnownOrientation` (2 points, rotation known) | [SweeneyQEP](bibliography.md#SweeneyQEP) |
| Relative pose of two rigs | `FivePointOnePointGeneralizedRelativePose`, `FourPointUprightGeneralizedRelativePose` | `EstimateRelativeRigInfo`, `...Upright` | [LarssonPoseLib](bibliography.md#LarssonPoseLib), [SweeneyQEP](bibliography.md#SweeneyQEP) |
| P3P (**changed:** faster) | `PoseFromThreePoints` | `EstimateCalibratedAbsolutePose` (`PnPType.KNEIP`, default) | [Kneip](bibliography.md#Kneip) |
| PnP | `DlsPnp`, `SQPnP`, `MLPnP`, `UPMLPnP`; C++ `Upnp` | `EstimateCalibratedAbsolutePose` (`PnPType.DLS`) | [Hesch](bibliography.md#Hesch), [TerzakisECCV2020](bibliography.md#TerzakisECCV2020), [UrbanMLPnP2016](bibliography.md#UrbanMLPnP2016) |
| Absolute pose with unknown focal length (and distortion) | `FourPointPoseAndFocalLength`, `FivePointFocalLengthRadialDistortion`, `FourPointsPoseFocalLengthRadialDistortion` | `EstimateUncalibratedAbsolutePose`, `EstimateRadialDistUncalibratedAbsolutePose` | [Bujnak](bibliography.md#Bujnak), [Kukelova](bibliography.md#Kukelova) |
| Position with known orientation (2 rays) | `PositionFromTwoRays`, `TwoPointPosePartialRotation` | `EstimateAbsolutePoseWithKnownOrientation` (2 rays) | [SweeneyISMAR2015](bibliography.md#SweeneyISMAR2015) |

`EstimateTwoViewInfo` (`sfm/estimate_twoview_info.cc`) and `BulkEstimateTwoViewInfo` choose the estimator from the camera priors. Its options default to `use_mle`, `use_lo`, `use_magsac` and `use_sturm_5pt` all `True`, `ransac_type = RANSAC`.

## RANSAC and scoring {#methods-ransac}

Source: `solvers/`. Options: `pt.solvers.RansacParameters` (`theia::RansacParameters`). See [RANSAC](ransac.md).

| Method | Option | Default | Reference |
|--------|--------|---------|-----------|
| RANSAC, PROSAC, least median of squares, exhaustive | `pt.sfm.RansacType` | `RANSAC` | [Fischler](bibliography.md#Fischler), [Chum](bibliography.md#Chum), [Rousseeuw](bibliography.md#Rousseeuw) |
| MLE scoring (MLESAC, truncated cost) | `use_mle` | `False` (`True` in `EstimateTwoViewInfo` and `REO.ransac_use_mle`) | [Torr](bibliography.md#Torr) |
| **New:** MAGSAC++ scoring | `use_magsac` | `False` (`True` in `EstimateTwoViewInfo`) | [BarathCVPR2020](bibliography.md#BarathCVPR2020) |
| \(T_{1,1}\) pre-test (**new:** now applied) | `use_Tdd_test` | `False` | [ChumRandomizedRansac](bibliography.md#ChumRandomizedRansac) |
| Local optimization | `use_lo`, `lo_start_iterations` (10), `lo_max_refinements` (5) | `False` (`True` in `EstimateTwoViewInfo`) | [ChumLORANSAC](bibliography.md#ChumLORANSAC) |
| **New:** SIMD scoring with early bailout | always on for inlier count and MLE | | [Performance](performance.md) |

The sequential probability ratio test ([Matas](bibliography.md#Matas)) is available as functions in `math/probability/sequential_probability_ratio.h`; the RANSAC estimators do not use it.

## View graph {#methods-view-graph}

| Method | Function | Option in `REO`, default | Reference |
|--------|----------|--------------------------|-----------|
| Rotation consistency filter | `FilterViewPairsFromOrientation` | `rotation_filtering_max_difference_degrees`, 5 | |
| 1DSfM translation filter | `FilterViewPairsFromRelativeTranslation` | `filter_relative_translations_with_1dsfm`, on | [WilsonECCV2014](bibliography.md#WilsonECCV2014) |
| Rotation cycle filter | `FilterViewGraphCyclesByRotation` | `view_graph_max_cycle_rotation_error_degrees`, 0 (off) | |
| Relative inlier filter | `FilterViewGraphByRelativeInliers` | `view_graph_min_relative_inliers`, 0 (off) | |
| Maximal parallel rigid subgraph | `ExtractMaximallyParallelRigidSubgraph` | `extract_maximal_rigid_subgraph`, off | [KennedyIROS2012](bibliography.md#KennedyIROS2012) |
| **New:** parallel rigidity test | `IsViewGraphParallelRigid` | `use_tracks_for_non_rigid_view_graph`, on: the global pipeline falls back to the track-based ART estimator for graphs which are not rigid and where more than a tenth of the views is loose (`min_loose_view_fraction_for_tracks`, 0.1) ([details](global_pose_estimation.md#parallel-rigidity)) | [OzyesilCVPR2015](bibliography.md#OzyesilCVPR2015) |

## Rotation averaging {#methods-rotation}

Source: `sfm/global_pose_estimation/`. Select with `REO.global_rotation_estimator_type`.

| Method | Value | Class | Reference |
|--------|-------|-------|-----------|
| L1 then IRLS (default) | `ROBUST_L1L2` | `RobustRotationEstimator` | [ChatterjeeICCV13](bibliography.md#ChatterjeeICCV13) |
| Nonlinear least squares | `NONLINEAR` | `NonlinearRotationEstimator` | |
| Linear | `LINEAR` | `LinearRotationEstimator` | [Martinec2007](bibliography.md#Martinec2007) |
| Lagrange dual (SDP) | `LAGRANGE_DUAL` | `LagrangeDualRotationEstimator` (**changed:** small graphs and error bound fixed) | [ErikssonCVPR2018](bibliography.md#ErikssonCVPR2018) |
| SDP with IRLS refinement | `HYBRID` | `HybridRotationEstimator` | |
| Refinement on the rotation-only reprojection error (MORE) | `REO.refine_rotations_with_rotation_only_error`, off | `RefineRotationsWithRotationOnlyError` | [li2026rotationonly](bibliography.md#li2026rotationonly) |

## Position estimation {#methods-position}

Select with `REO.global_position_estimator_type`. See [Global pose estimation](global_pose_estimation.md#global-position-estimators).

| Method | Value | Class | Reference |
|--------|-------|-------|-----------|
| Least unsquared deviations (default) | `LEAST_UNSQUARED_DEVIATION` | `LeastUnsquaredDeviationPositionEstimator` | [OzyesilCVPR2015](bibliography.md#OzyesilCVPR2015) |
| Nonlinear (chordal distance) | `NONLINEAR` | `NonlinearPositionEstimator` | [WilsonECCV2014](bibliography.md#WilsonECCV2014) |
| Linear triplets | `LINEAR_TRIPLET` | `LinearPositionEstimator` | [JiangICCV](bibliography.md#JiangICCV) |
| LiGT (pose only, uses tracks) | `LIGT` | `LiGTPositionEstimator` | [cai2023pose](bibliography.md#cai2023pose) |
| ART (uses tracks) | `ART` | `ARTPositionEstimator` | [li2026rotationonly](bibliography.md#li2026rotationonly) |
| Global positioning (uses tracks) | `GLOMAP` | `GlomapPositionEstimator` | [PanGLOMAP2024](bibliography.md#PanGLOMAP2024) |
| Revised least unsquared deviations (BATA style), C++ only | | `RevisedLeastUnsquaredDeviationPositionEstimator` | [ZhuangBATA](bibliography.md#ZhuangBATA) |

The GLOMAP and nonlinear estimators use analytic Jacobians.

## Tracks, triangulation and localization {#methods-tracks}

| Method | Use | Default | Source (`sfm/`) | Reference |
|--------|-----|---------|-----------------|-----------|
| Track building by union-find (**changed:** flat arrays) | `TrackBuilder`; **new:** `AddFeatureCorrespondences` for arrays | | `track_builder.cc` | |
| Track triangulation with refinement (**changed:** own 3x3 solver) | `TrackEstimator`, `TrackEstimatorOptions.triangulation_method` = `MIDPOINT`, `SVD`, `L2_MINIMIZATION` | `MIDPOINT`, `bundle_adjustment` on | `estimate_track.cc` | [HartleyZisserman](bibliography.md#HartleyZisserman), [Lindstrom](bibliography.md#Lindstrom) |
| Two and N view triangulation | `Triangulate`, `TriangulateDLT`, `TriangulateMidpoint`, `TriangulateNView`, `TriangulateNViewSVD` | | `triangulation/` | [Lindstrom](bibliography.md#Lindstrom) |
| Localizing a view | `LocalizeViewToReconstruction` (**changed:** refines on inliers only) | `pnp_type = KNEIP` | `localize_view_to_reconstruction.cc` | |

## Bundle adjustment {#methods-ba}

See [Bundle adjustment](bundle_adjustment.md) and [The native optimizer](optimizer.md).

| Feature | Option (`BundleAdjustmentOptions`) | Default |
|---------|------------------------------------|---------|
| **New:** native solvers instead of Ceres, with AVX2 kernels | `backend` | `AUTO` |
| **New:** solver for BAL files | `BundleAdjustBALFile` | |
| Robust losses | `loss_function_type`, `robust_loss_width` | `HUBER`, 1.0 |
| Intrinsics | `intrinsics_to_optimize` | `NONE` |
| Homogeneous or inverse depth points | `use_homogeneous_point_parametrization`, `use_inverse_depth_parametrization` | on, off |
| Analytic Jacobians | `analytic_jacobians` | on |
| Position, orientation, gravity, depth and point priors | `use_*_priors` | off |
| Feature covariances | `Feature.covariance` | identity |
| Relative pose edges | `BundleAdjustReconstructionWithRelativePoseEdges` | |
| Constant points (control points) | `BundleAdjustReconstructionWithConstantTracks` | |
| Rig constraints | `BundleAdjustRigReconstruction` | |
| Covariance of views and tracks | `BundleAdjustViewWithCov`, `BundleAdjustViewsWithCov`, `BundleAdjustTrackWithCov`, `BundleAdjustTracksWithCov` | |

## Initialization-free SfM {#methods-init-free}

Options: `REO.init_free_options` (`InitFreeOptions`). Source: `sfm/init_free/`. See [Initialization-free SfM](init_free.md).

| Method | Option | Reference |
|--------|--------|-----------|
| OSE objectives `POSE`, `RPOSE`, `ROSE`, `EXPOSE`, `POSE_ROT` (default) | `formulation`, `SolveOse` | [HongPOSE](bibliography.md#HongPOSE), [IglesiasROSE](bibliography.md#IglesiasROSE), [IglesiasExpOSE](bibliography.md#IglesiasExpOSE), [OlssonPOSERot](bibliography.md#OlssonPOSERot) |
| DOSE, with depth maps | `formulation = DOSE`, `RefineDoseReconstruction` | [WeberInitFreeSfM](bibliography.md#WeberInitFreeSfM) |
| Variable projection, power variable projection | `varpro` | [HongVarPro](bibliography.md#HongVarPro), [WeberPoVar](bibliography.md#WeberPoVar) |
| Projective refinement, metric upgrade | `projective_refinement`, `metric_upgrade`, `UpgradeToMetric` | [WeberInitFreeStudy](bibliography.md#WeberInitFreeStudy) |

## Depth priors {#methods-depth}

A depth per observation (`Feature.depth_prior`, `depth_prior_variance`), for example from a monocular depth network, can be used in three places: two-view estimation (`EstimateTwoViewInfoOptions.use_monodepth`, off), DOSE, and bundle adjustment (`use_depth_priors`, off). Position estimation can use metric two-view scales (`LeastUnsquaredDeviationPositionEstimatorOptions.use_scale_estimates`, `GlomapPositionEstimatorOptions.use_pairwise_scale_priors`, both off).

## Alignment and similarity transforms {#methods-alignment}

See [Transformations](transformations.md). Source: `sfm/transformation/`.

| Method | Function | Reference |
|--------|----------|-----------|
| Similarity between point sets | `AlignPointCloudsUmeyama`, `AlignPointCloudsUmeyamaWithWeights`, `OptimizeAlignmentSim3` | [Umeyama](bibliography.md#Umeyama) |
| Similarity between rays and points (gDLS) | `GdlsSimilarityTransform`, `SimTransformPartialRotation` | [SweeneyGDLS](bibliography.md#SweeneyGDLS) |
| Aligning reconstructions | `AlignReconstructions`, `AlignReconstructionsRobust`, `AlignReconstructionsWithPoseGraph` | [Cross-run alignment](cross_run_alignment.md) |
| Sim(3) pose graph between reconstructions | `CrossReconstructionSim3PoseGraphOptimizer` | [Cross-run alignment](cross_run_alignment.md) |
| Rotation alignment | `AlignRotations` | |
