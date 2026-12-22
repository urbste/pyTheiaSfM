from __future__ import annotations
import typing
__all__: list[str] = ['ACCELERATE_SPARSE', 'ALL', 'ARCTAN', 'ART', 'ARTPositionEstimator', 'ARTPositionEstimatorOptions', 'ASPECT_RATIO', 'AUTO', 'AddFeatureCorrespondencesToTrackBuilder', 'AddFullFeatureCorrespondencesToTrackBuilder', 'AddObservations', 'AddTracks', 'AlignPointCloudsUmeyama', 'AlignPointCloudsUmeyamaWithWeights', 'AlignReconstructions', 'AlignReconstructionsRobust', 'AlignReconstructionsWithPoseGraph', 'AlignRotations', 'BuildCaptureViewGraph', 'BuildCaptureViewGraphOptions', 'BuildOseProblem', 'BulkAddViewGraphEdgesAndCorrespondences', 'BulkEstimateTwoViewInfo', 'BundleAdjustBALFile', 'BundleAdjustPartialReconstruction', 'BundleAdjustPartialViewsConstant', 'BundleAdjustPartialViewsConstantWithRelativePoseEdges', 'BundleAdjustReconstruction', 'BundleAdjustReconstructionWithConstantTracks', 'BundleAdjustReconstructionWithRelativePoseEdges', 'BundleAdjustRigReconstruction', 'BundleAdjustTrack', 'BundleAdjustTrackWithCov', 'BundleAdjustTracks', 'BundleAdjustTracksWithCov', 'BundleAdjustTwoViewsAngular', 'BundleAdjustView', 'BundleAdjustViewWithCov', 'BundleAdjustViews', 'BundleAdjustViewsWithCov', 'BundleAdjuster', 'BundleAdjustmentBackend', 'BundleAdjustmentOptions', 'BundleAdjustmentSummary', 'CANONICAL_VIEWS', 'CAUCHY', 'CERES', 'CGNR', 'CLUSTER_JACOBI', 'CLUSTER_TRIDIAGONAL', 'CalibratedAbsolutePose', 'CalibrationMatrixToIntrinsics', 'Camera', 'CameraAndFeatureCorrespondence2D3D', 'CameraIntrinsicsModel', 'CameraIntrinsicsModelType', 'CameraIntrinsicsPrior', 'CameraRig', 'ColorizeReconstruction', 'ComposeFundamentalMatrix', 'ComposeProjectionMatrix', 'ComputeMeanReprojectionError', 'ComputeTripletBaselineRatios', 'ComputeTwoViewRotationWeight', 'CreateEstimatedSubreconstruction', 'CrossReconstructionConstraints', 'CrossReconstructionPoseGraphOptions', 'CrossReconstructionPoseGraphSummary', 'CrossReconstructionSim3PoseGraphOptimizer', 'CrossViewAnchorEdge', 'CudaReducedCameraSolverAvailable', 'DENSE_NORMAL_CHOLESKY', 'DENSE_QR', 'DENSE_SCHUR', 'DIRECTION_CROSS', 'DISTORTION', 'DIVISION_UNDISTORTION', 'DLS', 'DOUBLE_SPHERE', 'DecomposeEssentialMatrix', 'DecomposeProjectionMatrix', 'DenseLinearAlgebraLibraryType', 'DivisionUndistortionCameraModel', 'DlsPnp', 'DoseRefinementOptions', 'DoseRefinementResult', 'DoubleSphereCameraModel', 'EIGEN', 'EIGEN_SPARSE', 'EXHAUSTIVE', 'EXTENDED_UNIFIED', 'EssentialMatrixFromFundamentalMatrix', 'EssentialMatrixFromTwoProjectionMatrices', 'EstimateAbsolutePoseWithKnownOrientation', 'EstimateCalibratedAbsolutePose', 'EstimateDominantPlaneFromPoints', 'EstimateEssentialMatrix', 'EstimateFundamentalMatrix', 'EstimateHomography', 'EstimateMetricEdgeScales', 'EstimateMonoDepthRelativePose', 'EstimateMonoDepthRelativePoseSharedFocal', 'EstimateMonoDepthRelativePoseVaryingFocal', 'EstimateRadialDistUncalibratedAbsolutePose', 'EstimateRadialHomographyMatrix', 'EstimateRelativePose', 'EstimateRelativePoseWithKnownOrientation', 'EstimateRelativeRigInfo', 'EstimateRelativeRigInfoUpright', 'EstimateRigidTransformation2D3D', 'EstimateRigidTransformation2D3DNormalized', 'EstimateSimilarityTransformation2D3D', 'EstimateTriangulation', 'EstimateTwoViewInfo', 'EstimateTwoViewInfoOptions', 'EstimateUncalibratedAbsolutePose', 'EstimateUncalibratedRelativePose', 'EvaluateOseCost', 'ExtendedUnifiedCameraModel', 'ExtractMaximallyParallelRigidSubgraph', 'FAST_NATIVE', 'FISHEYE', 'FOCAL_LENGTH', 'FOCAL_LENGTH_DISTORTION', 'FOCAL_LENGTH_RADIAL_DISTORTION', 'FOV', 'FOVCameraModel', 'FULL_OPENCV', 'Feature', 'FeatureCorrespondence2D3D', 'FilterViewGraphByRelativeInliers', 'FilterViewGraphCyclesByRotation', 'FilterViewPairsFromOrientation', 'FilterViewPairsFromRelativeTranslation', 'FilterViewPairsFromRelativeTranslationOptions', 'FindCommonTracksByFeatureInReconstructions', 'FindCommonTracksInViews', 'FindCommonViewsByName', 'FisheyeCameraModel', 'FivePointFocalLengthRadialDistortion', 'FivePointOnePointGeneralizedRelativePose', 'FivePointRelativePose', 'FocalLengthsFromFundamentalMatrix', 'FourPointHomography', 'FourPointPoseAndFocalLength', 'FourPointRelativePosePartialRotation', 'FourPointUprightGeneralizedRelativePose', 'FourPointsPoseFocalLengthRadialDistortion', 'FullOpenCVCameraModel', 'FundamentalMatrixFromProjectionMatrices', 'GENERAL', 'GLOBAL', 'GLOMAP', 'GPSConverter', 'GdlsSimilarityTransform', 'GeneralizedRayCorrespondence', 'GetBestPoseFromEssentialMatrix', 'GetEstimatedTracksFromReconstruction', 'GetEstimatedViewsFromReconstruction', 'GetSim3LieFromView', 'GlobalPositionEstimatorType', 'GlobalReconstructionEstimator', 'GlobalRigReconstructor', 'GlobalRigReconstructorOptions', 'GlobalRotationEstimatorType', 'GlomapPositionEstimator', 'GlomapPositionEstimatorOptions', 'GravityPriorErrorType', 'HUBER', 'HYBRID', 'HybridReconstructionEstimator', 'HybridRotationEstimator', 'IDENTITY', 'INCREMENTAL', 'INIT_FREE', 'INVALID', 'INVERSE_DEPTH', 'ITERATIVE_SCHUR', 'IncrementalReconstructionEstimator', 'IncrementalRigReconstructor', 'IncrementalRigReconstructorOptions', 'InitFreeCameraInitType', 'InitFreeDiagnostics', 'InitFreeOptions', 'InitFreeReconstructionEstimator', 'InitFreeRestartDiagnostics', 'InitFreeRestartSelection', 'IntrinsicsToCalibrationMatrix', 'IsTriangulatedPointInFrontOfCameras', 'JACOBI', 'KNEIP', 'L2_MINIMIZATION', 'LAGRANGE_DUAL', 'LAPACK', 'LEAST_UNSQUARED_DEVIATION', 'LIGT', 'LINEAR', 'LINEAR_TRIPLET', 'LMED', 'LagrangeDualRotationEstimator', 'LeastUnsquaredDeviationPositionEstimator', 'LeastUnsquaredDeviationPositionEstimatorOptions', 'LiGTPositionEstimator', 'LiGTPositionEstimatorOptions', 'LinearPositionEstimator', 'LinearPositionEstimatorOptions', 'LinearRotationEstimator', 'LinearSolverType', 'LocalizeViewToReconstruction', 'LocalizeViewToReconstructionOptions', 'LossFunctionType', 'MIDPOINT', 'MLPnP', 'MetricUpgradeOptions', 'MetricUpgradeResult', 'MetricUpgradeType', 'MonoDepthRelativePoseResult', 'NONE', 'NONLINEAR', 'NonlinearPositionEstimator', 'NonlinearPositionEstimatorOptions', 'NonlinearRotationEstimator', 'NormalizedEightPointFundamentalMatrix', 'NumEstimatedTracks', 'NumEstimatedViews', 'ORTHOGRAPHIC', 'OptimizeAbsolutePoseOnNormFeatures', 'OptimizeAlignmentSim3', 'OptimizeIntrinsicsType', 'OptimizeRelativePositionWithKnownRotation', 'OrthographicCameraModel', 'OseFormulationType', 'OseObservationNormalization', 'OseProblem', 'OseRotationTerm', 'OseSolution', 'PINHOLE', 'PINHOLE_RADIAL_TANGENTIAL', 'POINT_TO_PLANE', 'POINT_TO_POINT', 'PRINCIPAL_POINTS', 'PROSAC', 'PinholeCameraModel', 'PinholeRadialTangentialCameraModel', 'PlanarUncalibratedOrthographicPose', 'Plane', 'PnPType', 'PoseFromThreePoints', 'PositionEstimator', 'PositionFromTwoRays', 'PreconditionerType', 'PriorScalar', 'PriorVector2d', 'PriorVector3d', 'PriorVector4d', 'PriorVector6d', 'ProjectionMatricesFromFundamentalMatrix', 'ProjectiveReconstruction', 'ProjectiveRefinementOptions', 'ProjectiveRefinementResult', 'ProjectiveRmsError', 'PropagateAllEstimatedCapturePoses', 'PropagateCameraPosesForCapture', 'PruneTracksToViewGraph', 'RADIAL_DISTORTION', 'RADIAL_FISHEYE', 'RAD_TAN_THIN_PRISM_FISHEYE', 'RANSAC', 'ROBUST_L1L2', 'ROBUST_POINT_TO_POINT', 'RadTanThinPrismFisheyeCameraModel', 'RadialDistUncalibratedAbsolutePose', 'RadialDistUncalibratedAbsolutePoseMetaData', 'RadialDistortionFeatureCorrespondence', 'RadialFisheyeCameraModel', 'RansacType', 'Reconstruction', 'ReconstructionEstimator', 'ReconstructionEstimatorOptions', 'ReconstructionEstimatorSummary', 'ReconstructionEstimatorType', 'ReducedCameraSolverType', 'RefineDoseReconstruction', 'RefineProjectiveReconstruction', 'RefineRotationsWithRotationOnlyError', 'RelativePose', 'RelativePoseConstraint', 'RelativePoseFromTwoPointsWithKnownRotation', 'RelativeRigInfo', 'RelativeRotationsFromViewGraph', 'RelativeSim3BetweenViews', 'RemoveDisconnectedViewPairs', 'RigCapture', 'RigSensor', 'RigidTransformation', 'RobustRotationEstimator', 'RobustRotationEstimatorOptions', 'RotationEstimator', 'RotationOnlyRefinerOptions', 'RotationWeightingType', 'RunProjectiveStages', 'SCHUR_JACOBI', 'SINGLE_LINKAGE', 'SKEW', 'SOFTLONE', 'SPARSE_NORMAL_CHOLESKY', 'SPARSE_SCHUR', 'SQPnP', 'SUITE_SPARSE', 'SVD', 'SampleInitialCameras', 'SelectGoodTracksForBundleAdjustment', 'SequentialSim3Edge', 'SetCameraIntrinsicsFromPriors', 'SetOutlierTracksToUnestimated', 'SetReconstructionFromEstimatedPoses', 'SetUnderconstrainedTracksToUnestimated', 'SetUnderconstrainedViewsToUnestimated', 'SevenPointFundamentalMatrix', 'SharedFocalLengthsFromFundamentalMatrix', 'Sim3AlignmentOptions', 'Sim3AlignmentSummary', 'Sim3AlignmentType', 'Sim3FromRotationTranslationScale', 'Sim3ToHomogeneousMatrix', 'Sim3ToRotationTranslationScale', 'SimTransformPartialRotation', 'SimilarityTransformation', 'SolveOse', 'SparseLinearAlgebraLibraryType', 'SufficientTriangulationAngle', 'SwapCameras', 'TANGENTIAL_DISTORTION', 'THIN_PRISM_FISHEYE', 'TRIVIAL', 'TUKEY', 'ThinPrismFisheyeCameraModel', 'ThreePointRelativePosePartialRotation', 'Track', 'TrackBuilder', 'TrackEstimator', 'TrackEstimatorOptions', 'TrackEstimatorSummary', 'TrackParametrizationType', 'TransformReconstruction', 'TransformReconstruction4', 'Triangulate', 'TriangulateDLT', 'TriangulateMidpoint', 'TriangulateNView', 'TriangulateNViewSVD', 'TriangulationMethodType', 'TwoPointPosePartialRotation', 'TwoViewBundleAdjustmentOptions', 'TwoViewInfo', 'TwoViewRotationWeight', 'UPMLPnP', 'UPMLPnPWithCovariance', 'UncalibratedAbsolutePose', 'UncalibratedRelativePose', 'UpdateFeaturesInView', 'UpgradeToMetric', 'UpgradeToMetricCalibrated', 'VECTOR_DIFF', 'VarProOptions', 'VarProRobustLossType', 'View', 'ViewGraph', 'ViewRigMembership', 'VisibilityClusteringType', 'VisibilityPyramid', 'XYZW', 'XYZW_MANIFOLD', 'kInvalidTrackId', 'kInvalidViewId']
class ARTPositionEstimator(PositionEstimator):
    @staticmethod
    def EstimatePositions(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class ARTPositionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def irls_convergence_threshold(*args, **kwargs):
        ...
    @irls_convergence_threshold.setter
    def irls_convergence_threshold(*args, **kwargs):
        ...
    @property
    def irls_scale(*args, **kwargs):
        ...
    @irls_scale.setter
    def irls_scale(*args, **kwargs):
        ...
    @property
    def irls_scale_multiplier(*args, **kwargs):
        ...
    @irls_scale_multiplier.setter
    def irls_scale_multiplier(*args, **kwargs):
        ...
    @property
    def max_eigen_ratio(*args, **kwargs):
        ...
    @max_eigen_ratio.setter
    def max_eigen_ratio(*args, **kwargs):
        ...
    @property
    def max_tracks_per_triplet(*args, **kwargs):
        ...
    @max_tracks_per_triplet.setter
    def max_tracks_per_triplet(*args, **kwargs):
        ...
    @property
    def max_triplets_per_view(*args, **kwargs):
        ...
    @max_triplets_per_view.setter
    def max_triplets_per_view(*args, **kwargs):
        ...
    @property
    def min_bridge_tracks(*args, **kwargs):
        ...
    @min_bridge_tracks.setter
    def min_bridge_tracks(*args, **kwargs):
        ...
    @property
    def min_c_conditioning(*args, **kwargs):
        ...
    @min_c_conditioning.setter
    def min_c_conditioning(*args, **kwargs):
        ...
    @property
    def min_tracks_per_triplet(*args, **kwargs):
        ...
    @min_tracks_per_triplet.setter
    def min_tracks_per_triplet(*args, **kwargs):
        ...
    @property
    def min_tracks_per_triplet_fallback(*args, **kwargs):
        ...
    @min_tracks_per_triplet_fallback.setter
    def min_tracks_per_triplet_fallback(*args, **kwargs):
        ...
    @property
    def num_coverage_rounds(*args, **kwargs):
        ...
    @num_coverage_rounds.setter
    def num_coverage_rounds(*args, **kwargs):
        ...
    @property
    def num_irls_iterations(*args, **kwargs):
        ...
    @num_irls_iterations.setter
    def num_irls_iterations(*args, **kwargs):
        ...
    @property
    def num_obs_filter_iterations(*args, **kwargs):
        ...
    @num_obs_filter_iterations.setter
    def num_obs_filter_iterations(*args, **kwargs):
        ...
    @property
    def num_robust_samples(*args, **kwargs):
        ...
    @num_robust_samples.setter
    def num_robust_samples(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def obs_mad_factor(*args, **kwargs):
        ...
    @obs_mad_factor.setter
    def obs_mad_factor(*args, **kwargs):
        ...
    @property
    def triplet_conf_factor(*args, **kwargs):
        ...
    @triplet_conf_factor.setter
    def triplet_conf_factor(*args, **kwargs):
        ...
    @property
    def use_track_covisibility_triplets(*args, **kwargs):
        ...
    @use_track_covisibility_triplets.setter
    def use_track_covisibility_triplets(*args, **kwargs):
        ...
class BuildCaptureViewGraphOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def fallback_to_twoview_strip(*args, **kwargs):
        ...
    @fallback_to_twoview_strip.setter
    def fallback_to_twoview_strip(*args, **kwargs):
        ...
    @property
    def relative_rig_ransac(*args, **kwargs):
        ...
    @relative_rig_ransac.setter
    def relative_rig_ransac(*args, **kwargs):
        ...
    @property
    def use_metric_relative_rig_pose(*args, **kwargs):
        ...
    @use_metric_relative_rig_pose.setter
    def use_metric_relative_rig_pose(*args, **kwargs):
        ...
class BundleAdjuster:
    @staticmethod
    def AddInvTrack(*args, **kwargs):
        ...
    @staticmethod
    def AddTrack(*args, **kwargs):
        ...
    @staticmethod
    def AddView(*args, **kwargs):
        ...
    @staticmethod
    def Optimize(*args, **kwargs):
        ...
class BundleAdjustmentBackend:
    """
    Members:
    
      GENERAL
    
      CERES
    
      FAST_NATIVE
    
      AUTO
    """
    AUTO: typing.ClassVar[BundleAdjustmentBackend]  # value = <BundleAdjustmentBackend.AUTO: 2>
    CERES: typing.ClassVar[BundleAdjustmentBackend]  # value = <BundleAdjustmentBackend.GENERAL: 0>
    FAST_NATIVE: typing.ClassVar[BundleAdjustmentBackend]  # value = <BundleAdjustmentBackend.FAST_NATIVE: 1>
    GENERAL: typing.ClassVar[BundleAdjustmentBackend]  # value = <BundleAdjustmentBackend.GENERAL: 0>
    __members__: typing.ClassVar[dict[str, BundleAdjustmentBackend]]  # value = {'GENERAL': <BundleAdjustmentBackend.GENERAL: 0>, 'CERES': <BundleAdjustmentBackend.GENERAL: 0>, 'FAST_NATIVE': <BundleAdjustmentBackend.FAST_NATIVE: 1>, 'AUTO': <BundleAdjustmentBackend.AUTO: 2>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class BundleAdjustmentOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def analytic_jacobians(*args, **kwargs):
        ...
    @analytic_jacobians.setter
    def analytic_jacobians(*args, **kwargs):
        ...
    @property
    def backend(*args, **kwargs):
        ...
    @backend.setter
    def backend(*args, **kwargs):
        ...
    @property
    def constant_camera_orientation(*args, **kwargs):
        ...
    @constant_camera_orientation.setter
    def constant_camera_orientation(*args, **kwargs):
        ...
    @property
    def constant_camera_position(*args, **kwargs):
        ...
    @constant_camera_position.setter
    def constant_camera_position(*args, **kwargs):
        ...
    @property
    def dense_linear_algebra_library_type(*args, **kwargs):
        ...
    @dense_linear_algebra_library_type.setter
    def dense_linear_algebra_library_type(*args, **kwargs):
        ...
    @property
    def fast_ba_max_avg_bandwidth(*args, **kwargs):
        ...
    @fast_ba_max_avg_bandwidth.setter
    def fast_ba_max_avg_bandwidth(*args, **kwargs):
        ...
    @property
    def function_tolerance(*args, **kwargs):
        ...
    @function_tolerance.setter
    def function_tolerance(*args, **kwargs):
        ...
    @property
    def gradient_tolerance(*args, **kwargs):
        ...
    @gradient_tolerance.setter
    def gradient_tolerance(*args, **kwargs):
        ...
    @property
    def gravity_prior_error_type(*args, **kwargs):
        ...
    @gravity_prior_error_type.setter
    def gravity_prior_error_type(*args, **kwargs):
        ...
    @property
    def gravity_world_direction(*args, **kwargs):
        ...
    @gravity_world_direction.setter
    def gravity_world_direction(*args, **kwargs):
        ...
    @property
    def intrinsics_to_optimize(*args, **kwargs):
        ...
    @intrinsics_to_optimize.setter
    def intrinsics_to_optimize(*args, **kwargs):
        ...
    @property
    def linear_solver_type(*args, **kwargs):
        ...
    @linear_solver_type.setter
    def linear_solver_type(*args, **kwargs):
        ...
    @property
    def loss_function_type(*args, **kwargs):
        ...
    @loss_function_type.setter
    def loss_function_type(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def max_num_refinement_iterations(*args, **kwargs):
        ...
    @max_num_refinement_iterations.setter
    def max_num_refinement_iterations(*args, **kwargs):
        ...
    @property
    def max_solver_time_in_seconds(*args, **kwargs):
        ...
    @max_solver_time_in_seconds.setter
    def max_solver_time_in_seconds(*args, **kwargs):
        ...
    @property
    def max_trust_region_radius(*args, **kwargs):
        ...
    @max_trust_region_radius.setter
    def max_trust_region_radius(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def optimize_for_forward_facing_trajectory(*args, **kwargs):
        ...
    @optimize_for_forward_facing_trajectory.setter
    def optimize_for_forward_facing_trajectory(*args, **kwargs):
        ...
    @property
    def orthographic_camera(*args, **kwargs):
        ...
    @orthographic_camera.setter
    def orthographic_camera(*args, **kwargs):
        ...
    @property
    def parameter_tolerance(*args, **kwargs):
        ...
    @parameter_tolerance.setter
    def parameter_tolerance(*args, **kwargs):
        ...
    @property
    def preconditioner_type(*args, **kwargs):
        ...
    @preconditioner_type.setter
    def preconditioner_type(*args, **kwargs):
        ...
    @property
    def robust_loss_width(*args, **kwargs):
        ...
    @robust_loss_width.setter
    def robust_loss_width(*args, **kwargs):
        ...
    @property
    def robust_loss_width_depth_prior(*args, **kwargs):
        ...
    @robust_loss_width_depth_prior.setter
    def robust_loss_width_depth_prior(*args, **kwargs):
        ...
    @property
    def robust_loss_width_point_prior(*args, **kwargs):
        ...
    @robust_loss_width_point_prior.setter
    def robust_loss_width_point_prior(*args, **kwargs):
        ...
    @property
    def sparse_linear_algebra_library_type(*args, **kwargs):
        ...
    @sparse_linear_algebra_library_type.setter
    def sparse_linear_algebra_library_type(*args, **kwargs):
        ...
    @property
    def use_depth_priors(*args, **kwargs):
        ...
    @use_depth_priors.setter
    def use_depth_priors(*args, **kwargs):
        ...
    @property
    def use_gravity_priors(*args, **kwargs):
        ...
    @use_gravity_priors.setter
    def use_gravity_priors(*args, **kwargs):
        ...
    @property
    def use_homogeneous_point_parametrization(*args, **kwargs):
        ...
    @use_homogeneous_point_parametrization.setter
    def use_homogeneous_point_parametrization(*args, **kwargs):
        ...
    @property
    def use_inner_iterations(*args, **kwargs):
        ...
    @use_inner_iterations.setter
    def use_inner_iterations(*args, **kwargs):
        ...
    @property
    def use_inverse_depth_parametrization(*args, **kwargs):
        ...
    @use_inverse_depth_parametrization.setter
    def use_inverse_depth_parametrization(*args, **kwargs):
        ...
    @property
    def use_mixed_precision_solves(*args, **kwargs):
        ...
    @use_mixed_precision_solves.setter
    def use_mixed_precision_solves(*args, **kwargs):
        ...
    @property
    def use_orientation_priors(*args, **kwargs):
        ...
    @use_orientation_priors.setter
    def use_orientation_priors(*args, **kwargs):
        ...
    @property
    def use_point_priors(*args, **kwargs):
        ...
    @use_point_priors.setter
    def use_point_priors(*args, **kwargs):
        ...
    @property
    def use_position_priors(*args, **kwargs):
        ...
    @use_position_priors.setter
    def use_position_priors(*args, **kwargs):
        ...
    @property
    def verbose(*args, **kwargs):
        ...
    @verbose.setter
    def verbose(*args, **kwargs):
        ...
    @property
    def visibility_clustering_type(*args, **kwargs):
        ...
    @visibility_clustering_type.setter
    def visibility_clustering_type(*args, **kwargs):
        ...
class BundleAdjustmentSummary:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def final_cost(*args, **kwargs):
        ...
    @final_cost.setter
    def final_cost(*args, **kwargs):
        ...
    @property
    def initial_cost(*args, **kwargs):
        ...
    @initial_cost.setter
    def initial_cost(*args, **kwargs):
        ...
    @property
    def setup_time_in_seconds(*args, **kwargs):
        ...
    @setup_time_in_seconds.setter
    def setup_time_in_seconds(*args, **kwargs):
        ...
    @property
    def solve_time_in_seconds(*args, **kwargs):
        ...
    @solve_time_in_seconds.setter
    def solve_time_in_seconds(*args, **kwargs):
        ...
    @property
    def success(*args, **kwargs):
        ...
    @success.setter
    def success(*args, **kwargs):
        ...
class CalibratedAbsolutePose:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
class Camera:
    @staticmethod
    def CameraIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def DeepCopy(*args, **kwargs):
        ...
    @staticmethod
    def FocalLength(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetCameraIntrinsicsModelType(*args, **kwargs):
        ...
    @staticmethod
    def GetOrientationAsAngleAxis(*args, **kwargs):
        ...
    @staticmethod
    def GetOrientationAsRotationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetPosition(*args, **kwargs):
        ...
    @staticmethod
    def GetProjectionMatrix(*args, **kwargs):
        ...
    @staticmethod
    def ImageHeight(*args, **kwargs):
        ...
    @staticmethod
    def ImageWidth(*args, **kwargs):
        ...
    @staticmethod
    def InitializeFromProjectionMatrix(*args, **kwargs):
        ...
    @staticmethod
    def PixelToNormalizedCoordinates(*args, **kwargs):
        ...
    @staticmethod
    def PixelToUnitDepthRay(*args, **kwargs):
        ...
    @staticmethod
    def PrincipalPointX(*args, **kwargs):
        ...
    @staticmethod
    def PrincipalPointY(*args, **kwargs):
        ...
    @staticmethod
    def PrintCameraIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def ProjectPoint(*args, **kwargs):
        ...
    @staticmethod
    def SetCameraIntrinsicsModelType(*args, **kwargs):
        ...
    @staticmethod
    def SetFocalLength(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetImageSize(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationFromAngleAxis(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationFromRotationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def SetPosition(*args, **kwargs):
        ...
    @staticmethod
    def SetPrincipalPoint(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class CameraAndFeatureCorrespondence2D3D:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def camera(*args, **kwargs):
        ...
    @camera.setter
    def camera(*args, **kwargs):
        ...
    @property
    def observation(*args, **kwargs):
        ...
    @observation.setter
    def observation(*args, **kwargs):
        ...
    @property
    def point3d(*args, **kwargs):
        ...
    @point3d.setter
    def point3d(*args, **kwargs):
        ...
class CameraIntrinsicsModel:
    @staticmethod
    def CameraToImageCoordinates(*args, **kwargs):
        ...
    @staticmethod
    def FocalLength(*args, **kwargs):
        ...
    @staticmethod
    def GetParameter(*args, **kwargs):
        ...
    @staticmethod
    def ImageToCameraCoordinates(*args, **kwargs):
        ...
    @staticmethod
    def PrincipalPointX(*args, **kwargs):
        ...
    @staticmethod
    def PrincipalPointY(*args, **kwargs):
        ...
    @staticmethod
    def SetFocalLength(*args, **kwargs):
        ...
    @staticmethod
    def SetParameter(*args, **kwargs):
        ...
    @staticmethod
    def SetPrincipalPoint(*args, **kwargs):
        ...
class CameraIntrinsicsModelType:
    """
    Members:
    
      INVALID
    
      PINHOLE
    
      PINHOLE_RADIAL_TANGENTIAL
    
      FISHEYE
    
      FOV
    
      DIVISION_UNDISTORTION
    
      DOUBLE_SPHERE
    
      EXTENDED_UNIFIED
    
      ORTHOGRAPHIC
    
      FULL_OPENCV
    
      RADIAL_FISHEYE
    
      THIN_PRISM_FISHEYE
    
      RAD_TAN_THIN_PRISM_FISHEYE
    """
    DIVISION_UNDISTORTION: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.DIVISION_UNDISTORTION: 4>
    DOUBLE_SPHERE: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.DOUBLE_SPHERE: 5>
    EXTENDED_UNIFIED: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.EXTENDED_UNIFIED: 6>
    FISHEYE: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.FISHEYE: 2>
    FOV: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.FOV: 3>
    FULL_OPENCV: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.FULL_OPENCV: 8>
    INVALID: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.INVALID: -1>
    ORTHOGRAPHIC: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.ORTHOGRAPHIC: 7>
    PINHOLE: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.PINHOLE: 0>
    PINHOLE_RADIAL_TANGENTIAL: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL: 1>
    RADIAL_FISHEYE: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.RADIAL_FISHEYE: 9>
    RAD_TAN_THIN_PRISM_FISHEYE: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE: 11>
    THIN_PRISM_FISHEYE: typing.ClassVar[CameraIntrinsicsModelType]  # value = <CameraIntrinsicsModelType.THIN_PRISM_FISHEYE: 10>
    __members__: typing.ClassVar[dict[str, CameraIntrinsicsModelType]]  # value = {'INVALID': <CameraIntrinsicsModelType.INVALID: -1>, 'PINHOLE': <CameraIntrinsicsModelType.PINHOLE: 0>, 'PINHOLE_RADIAL_TANGENTIAL': <CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL: 1>, 'FISHEYE': <CameraIntrinsicsModelType.FISHEYE: 2>, 'FOV': <CameraIntrinsicsModelType.FOV: 3>, 'DIVISION_UNDISTORTION': <CameraIntrinsicsModelType.DIVISION_UNDISTORTION: 4>, 'DOUBLE_SPHERE': <CameraIntrinsicsModelType.DOUBLE_SPHERE: 5>, 'EXTENDED_UNIFIED': <CameraIntrinsicsModelType.EXTENDED_UNIFIED: 6>, 'ORTHOGRAPHIC': <CameraIntrinsicsModelType.ORTHOGRAPHIC: 7>, 'FULL_OPENCV': <CameraIntrinsicsModelType.FULL_OPENCV: 8>, 'RADIAL_FISHEYE': <CameraIntrinsicsModelType.RADIAL_FISHEYE: 9>, 'THIN_PRISM_FISHEYE': <CameraIntrinsicsModelType.THIN_PRISM_FISHEYE: 10>, 'RAD_TAN_THIN_PRISM_FISHEYE': <CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE: 11>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class CameraIntrinsicsPrior:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def altitude(*args, **kwargs):
        ...
    @altitude.setter
    def altitude(*args, **kwargs):
        ...
    @property
    def aspect_ratio(*args, **kwargs):
        ...
    @aspect_ratio.setter
    def aspect_ratio(*args, **kwargs):
        ...
    @property
    def camera_intrinsics_model_type(*args, **kwargs):
        ...
    @camera_intrinsics_model_type.setter
    def camera_intrinsics_model_type(*args, **kwargs):
        ...
    @property
    def focal_length(*args, **kwargs):
        ...
    @focal_length.setter
    def focal_length(*args, **kwargs):
        ...
    @property
    def image_height(*args, **kwargs):
        ...
    @image_height.setter
    def image_height(*args, **kwargs):
        ...
    @property
    def image_width(*args, **kwargs):
        ...
    @image_width.setter
    def image_width(*args, **kwargs):
        ...
    @property
    def latitude(*args, **kwargs):
        ...
    @latitude.setter
    def latitude(*args, **kwargs):
        ...
    @property
    def longitude(*args, **kwargs):
        ...
    @longitude.setter
    def longitude(*args, **kwargs):
        ...
    @property
    def orientation(*args, **kwargs):
        ...
    @orientation.setter
    def orientation(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def principal_point(*args, **kwargs):
        ...
    @principal_point.setter
    def principal_point(*args, **kwargs):
        ...
    @property
    def radial_distortion(*args, **kwargs):
        ...
    @radial_distortion.setter
    def radial_distortion(*args, **kwargs):
        ...
    @property
    def radial_distortion_6(*args, **kwargs):
        ...
    @radial_distortion_6.setter
    def radial_distortion_6(*args, **kwargs):
        ...
    @property
    def skew(*args, **kwargs):
        ...
    @skew.setter
    def skew(*args, **kwargs):
        ...
    @property
    def tangential_distortion(*args, **kwargs):
        ...
    @tangential_distortion.setter
    def tangential_distortion(*args, **kwargs):
        ...
    @property
    def thin_prism_distortion(*args, **kwargs):
        ...
    @thin_prism_distortion.setter
    def thin_prism_distortion(*args, **kwargs):
        ...
class CameraRig:
    @staticmethod
    def AddSensor(*args, **kwargs):
        ...
    @staticmethod
    def GetSensor(*args, **kwargs):
        ...
    @staticmethod
    def HasSensor(*args, **kwargs):
        ...
    @staticmethod
    def MutableSensor(*args, **kwargs):
        ...
    @staticmethod
    def Name(*args, **kwargs):
        ...
    @staticmethod
    def NumSensors(*args, **kwargs):
        ...
    @staticmethod
    def SensorIds(*args, **kwargs):
        ...
    @staticmethod
    def SetName(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class CrossReconstructionConstraints:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def cross_view_edges(*args, **kwargs):
        ...
    @cross_view_edges.setter
    def cross_view_edges(*args, **kwargs):
        ...
    @property
    def fixed_anchor_view_ids(*args, **kwargs):
        ...
    @fixed_anchor_view_ids.setter
    def fixed_anchor_view_ids(*args, **kwargs):
        ...
    @property
    def sequential_edges(*args, **kwargs):
        ...
    @sequential_edges.setter
    def sequential_edges(*args, **kwargs):
        ...
    @property
    def variable_keyframe_view_ids(*args, **kwargs):
        ...
    @variable_keyframe_view_ids.setter
    def variable_keyframe_view_ids(*args, **kwargs):
        ...
class CrossReconstructionPoseGraphOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def anchor_weight(*args, **kwargs):
        ...
    @anchor_weight.setter
    def anchor_weight(*args, **kwargs):
        ...
    @property
    def auto_scale_smoothness(*args, **kwargs):
        ...
    @auto_scale_smoothness.setter
    def auto_scale_smoothness(*args, **kwargs):
        ...
    @property
    def debug_cost_breakdown(*args, **kwargs):
        ...
    @debug_cost_breakdown.setter
    def debug_cost_breakdown(*args, **kwargs):
        ...
    @property
    def huber_delta_anchor(*args, **kwargs):
        ...
    @huber_delta_anchor.setter
    def huber_delta_anchor(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def scale_smooth_weight(*args, **kwargs):
        ...
    @scale_smooth_weight.setter
    def scale_smooth_weight(*args, **kwargs):
        ...
    @property
    def sequential_translation_magnitude_weight(*args, **kwargs):
        ...
    @sequential_translation_magnitude_weight.setter
    def sequential_translation_magnitude_weight(*args, **kwargs):
        ...
    @property
    def sequential_weight(*args, **kwargs):
        ...
    @sequential_weight.setter
    def sequential_weight(*args, **kwargs):
        ...
    @property
    def verbose(*args, **kwargs):
        ...
    @verbose.setter
    def verbose(*args, **kwargs):
        ...
class CrossReconstructionPoseGraphSummary:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def anchor_residual_cost(*args, **kwargs):
        ...
    @anchor_residual_cost.setter
    def anchor_residual_cost(*args, **kwargs):
        ...
    @property
    def final_cost(*args, **kwargs):
        ...
    @final_cost.setter
    def final_cost(*args, **kwargs):
        ...
    @property
    def initial_cost(*args, **kwargs):
        ...
    @initial_cost.setter
    def initial_cost(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @num_iterations.setter
    def num_iterations(*args, **kwargs):
        ...
    @property
    def poses_finite_after(*args, **kwargs):
        ...
    @poses_finite_after.setter
    def poses_finite_after(*args, **kwargs):
        ...
    @property
    def poses_finite_before(*args, **kwargs):
        ...
    @poses_finite_before.setter
    def poses_finite_before(*args, **kwargs):
        ...
    @property
    def scale_smooth_residual_cost(*args, **kwargs):
        ...
    @scale_smooth_residual_cost.setter
    def scale_smooth_residual_cost(*args, **kwargs):
        ...
    @property
    def sequential_residual_cost(*args, **kwargs):
        ...
    @sequential_residual_cost.setter
    def sequential_residual_cost(*args, **kwargs):
        ...
    @property
    def success(*args, **kwargs):
        ...
    @success.setter
    def success(*args, **kwargs):
        ...
class CrossReconstructionSim3PoseGraphOptimizer:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def add_cross_view_edge(*args, **kwargs):
        ...
    @staticmethod
    def add_scale_smoothness_edge(*args, **kwargs):
        ...
    @staticmethod
    def add_sequential_edge(*args, **kwargs):
        ...
    @staticmethod
    def apply_to_variable_reconstruction(*args, **kwargs):
        ...
    @staticmethod
    def optimize(*args, **kwargs):
        """
        Run Ceres pose-graph optimization; returns (ok, summary).
        """
    @staticmethod
    def set_constraints(*args, **kwargs):
        ...
    @staticmethod
    def set_fixed_reconstruction(*args, **kwargs):
        ...
    @staticmethod
    def set_initial_variable_poses(*args, **kwargs):
        """
        Override initial optimizer poses (view_id -> 7-vector lie) without mutating the reconstruction.
        """
    @staticmethod
    def set_variable_reconstruction(*args, **kwargs):
        ...
    @staticmethod
    def variable_poses(*args, **kwargs):
        ...
class CrossViewAnchorEdge:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def measured_S_run_in_seg_log(*args, **kwargs):
        """
        PnP Sim3 pose of run camera in segment world (7-vector lie log)
        """
    @measured_S_run_in_seg_log.setter
    def measured_S_run_in_seg_log(*args, **kwargs):
        ...
    @property
    def variable_view_id(*args, **kwargs):
        ...
    @variable_view_id.setter
    def variable_view_id(*args, **kwargs):
        ...
    @property
    def weight(*args, **kwargs):
        ...
    @weight.setter
    def weight(*args, **kwargs):
        ...
class DenseLinearAlgebraLibraryType:
    """
    Members:
    
      EIGEN
    
      LAPACK
    """
    EIGEN: typing.ClassVar[DenseLinearAlgebraLibraryType]  # value = <DenseLinearAlgebraLibraryType.EIGEN: 0>
    LAPACK: typing.ClassVar[DenseLinearAlgebraLibraryType]  # value = <DenseLinearAlgebraLibraryType.LAPACK: 1>
    __members__: typing.ClassVar[dict[str, DenseLinearAlgebraLibraryType]]  # value = {'EIGEN': <DenseLinearAlgebraLibraryType.EIGEN: 0>, 'LAPACK': <DenseLinearAlgebraLibraryType.LAPACK: 1>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class DivisionUndistortionCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class DoseRefinementOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def cheirality_tau(*args, **kwargs):
        ...
    @cheirality_tau.setter
    def cheirality_tau(*args, **kwargs):
        ...
    @property
    def cheirality_weight(*args, **kwargs):
        ...
    @cheirality_weight.setter
    def cheirality_weight(*args, **kwargs):
        ...
    @property
    def depth_huber_width(*args, **kwargs):
        ...
    @depth_huber_width.setter
    def depth_huber_width(*args, **kwargs):
        ...
    @property
    def depth_weight(*args, **kwargs):
        ...
    @depth_weight.setter
    def depth_weight(*args, **kwargs):
        ...
    @property
    def function_tolerance(*args, **kwargs):
        ...
    @function_tolerance.setter
    def function_tolerance(*args, **kwargs):
        ...
    @property
    def image_huber_width_px(*args, **kwargs):
        ...
    @image_huber_width_px.setter
    def image_huber_width_px(*args, **kwargs):
        ...
    @property
    def image_residual_uses_depth_scale(*args, **kwargs):
        ...
    @image_residual_uses_depth_scale.setter
    def image_residual_uses_depth_scale(*args, **kwargs):
        ...
    @property
    def log_ratio_depth_residual(*args, **kwargs):
        ...
    @log_ratio_depth_residual.setter
    def log_ratio_depth_residual(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def optimize_depth_scales(*args, **kwargs):
        ...
    @optimize_depth_scales.setter
    def optimize_depth_scales(*args, **kwargs):
        ...
    @property
    def outlier_threshold_px(*args, **kwargs):
        ...
    @outlier_threshold_px.setter
    def outlier_threshold_px(*args, **kwargs):
        ...
    @property
    def parameter_tolerance(*args, **kwargs):
        ...
    @parameter_tolerance.setter
    def parameter_tolerance(*args, **kwargs):
        ...
    @property
    def reprojection_image_residual(*args, **kwargs):
        ...
    @reprojection_image_residual.setter
    def reprojection_image_residual(*args, **kwargs):
        ...
    @property
    def rotation_weight(*args, **kwargs):
        ...
    @rotation_weight.setter
    def rotation_weight(*args, **kwargs):
        ...
    @property
    def scale_regularization_weight(*args, **kwargs):
        ...
    @scale_regularization_weight.setter
    def scale_regularization_weight(*args, **kwargs):
        ...
    @property
    def translation_direction_weight(*args, **kwargs):
        ...
    @translation_direction_weight.setter
    def translation_direction_weight(*args, **kwargs):
        ...
    @property
    def verbose(*args, **kwargs):
        ...
    @verbose.setter
    def verbose(*args, **kwargs):
        ...
class DoseRefinementResult:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def depth_scales(*args, **kwargs):
        ...
    @property
    def final_cost(*args, **kwargs):
        ...
    @property
    def initial_cost(*args, **kwargs):
        ...
    @property
    def median_relative_depth_error(*args, **kwargs):
        ...
    @property
    def median_reprojection_error_px(*args, **kwargs):
        ...
    @property
    def message(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @property
    def num_outlier_observations(*args, **kwargs):
        ...
    @property
    def observation_inlier(*args, **kwargs):
        ...
    @property
    def points(*args, **kwargs):
        ...
    @property
    def rms_reprojection_error_px(*args, **kwargs):
        ...
    @property
    def rotations(*args, **kwargs):
        ...
    @property
    def solve_time_seconds(*args, **kwargs):
        ...
    @property
    def translations(*args, **kwargs):
        ...
class DoubleSphereCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def Alpha(*args, **kwargs):
        ...
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def SetAlphaXiDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetSkew(*args, **kwargs):
        ...
    @staticmethod
    def Skew(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def Xi(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class EstimateTwoViewInfoOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def expected_ransac_confidence(*args, **kwargs):
        ...
    @expected_ransac_confidence.setter
    def expected_ransac_confidence(*args, **kwargs):
        ...
    @property
    def lo_start_iterations(*args, **kwargs):
        ...
    @lo_start_iterations.setter
    def lo_start_iterations(*args, **kwargs):
        ...
    @property
    def max_focal_length(*args, **kwargs):
        ...
    @max_focal_length.setter
    def max_focal_length(*args, **kwargs):
        ...
    @property
    def max_ransac_iterations(*args, **kwargs):
        ...
    @max_ransac_iterations.setter
    def max_ransac_iterations(*args, **kwargs):
        ...
    @property
    def max_sampson_error_pixels(*args, **kwargs):
        ...
    @max_sampson_error_pixels.setter
    def max_sampson_error_pixels(*args, **kwargs):
        ...
    @property
    def min_focal_length(*args, **kwargs):
        ...
    @min_focal_length.setter
    def min_focal_length(*args, **kwargs):
        ...
    @property
    def min_inlier_ratio(*args, **kwargs):
        ...
    @min_inlier_ratio.setter
    def min_inlier_ratio(*args, **kwargs):
        ...
    @property
    def min_ransac_iterations(*args, **kwargs):
        ...
    @min_ransac_iterations.setter
    def min_ransac_iterations(*args, **kwargs):
        ...
    @property
    def monodepth_reprojection_weight(*args, **kwargs):
        ...
    @monodepth_reprojection_weight.setter
    def monodepth_reprojection_weight(*args, **kwargs):
        ...
    @property
    def monodepth_shared_focal(*args, **kwargs):
        ...
    @monodepth_shared_focal.setter
    def monodepth_shared_focal(*args, **kwargs):
        ...
    @property
    def ransac_type(*args, **kwargs):
        ...
    @ransac_type.setter
    def ransac_type(*args, **kwargs):
        ...
    @property
    def scale_threshold_with_resolution(*args, **kwargs):
        ...
    @scale_threshold_with_resolution.setter
    def scale_threshold_with_resolution(*args, **kwargs):
        ...
    @property
    def use_lo(*args, **kwargs):
        ...
    @use_lo.setter
    def use_lo(*args, **kwargs):
        ...
    @property
    def use_mle(*args, **kwargs):
        ...
    @use_mle.setter
    def use_mle(*args, **kwargs):
        ...
    @property
    def use_monodepth(*args, **kwargs):
        ...
    @use_monodepth.setter
    def use_monodepth(*args, **kwargs):
        ...
    @property
    def use_sturm_5pt(*args, **kwargs):
        ...
    @use_sturm_5pt.setter
    def use_sturm_5pt(*args, **kwargs):
        ...
class ExtendedUnifiedCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def Alpha(*args, **kwargs):
        ...
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def Beta(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def SetAlphaBetaDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetSkew(*args, **kwargs):
        ...
    @staticmethod
    def Skew(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class FOVCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class Feature:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def get_depth_prior(*args, **kwargs):
        ...
    @staticmethod
    def get_depth_prior_variance(*args, **kwargs):
        ...
    @staticmethod
    def set_isotropic_sigma(*args, **kwargs):
        """
        Sets covariance = sigma^2 * I (sigma in pixels). Used to weight the feature in bundle adjustment.
        """
    @staticmethod
    def sqrt_information(*args, **kwargs):
        """
        W with W^T W = covariance^-1.
        """
    @staticmethod
    def x(*args, **kwargs):
        ...
    @staticmethod
    def y(*args, **kwargs):
        ...
    @property
    def covariance(*args, **kwargs):
        ...
    @covariance.setter
    def covariance(*args, **kwargs):
        ...
    @property
    def depth_prior(*args, **kwargs):
        ...
    @depth_prior.setter
    def depth_prior(*args, **kwargs):
        ...
    @property
    def depth_prior_variance(*args, **kwargs):
        ...
    @depth_prior_variance.setter
    def depth_prior_variance(*args, **kwargs):
        ...
    @property
    def point(*args, **kwargs):
        ...
    @point.setter
    def point(*args, **kwargs):
        ...
class FeatureCorrespondence2D3D:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def feature(*args, **kwargs):
        ...
    @feature.setter
    def feature(*args, **kwargs):
        ...
    @property
    def world_point(*args, **kwargs):
        ...
    @world_point.setter
    def world_point(*args, **kwargs):
        ...
class FilterViewPairsFromRelativeTranslationOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @num_iterations.setter
    def num_iterations(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def translation_projection_tolerance(*args, **kwargs):
        ...
    @translation_projection_tolerance.setter
    def translation_projection_tolerance(*args, **kwargs):
        ...
class FisheyeCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion3(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion4(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetSkew(*args, **kwargs):
        ...
    @staticmethod
    def Skew(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class FullOpenCVCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion3(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion4(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion5(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion6(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetTangentialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class GPSConverter:
    @staticmethod
    def ECEFToLLA(*args, **kwargs):
        ...
    @staticmethod
    def LLAToECEF(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class GeneralizedRayCorrespondence:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def direction1(*args, **kwargs):
        ...
    @direction1.setter
    def direction1(*args, **kwargs):
        ...
    @property
    def direction2(*args, **kwargs):
        ...
    @direction2.setter
    def direction2(*args, **kwargs):
        ...
    @property
    def origin1(*args, **kwargs):
        ...
    @origin1.setter
    def origin1(*args, **kwargs):
        ...
    @property
    def origin2(*args, **kwargs):
        ...
    @origin2.setter
    def origin2(*args, **kwargs):
        ...
class GlobalPositionEstimatorType:
    """
    Members:
    
      NONLINEAR
    
      LINEAR_TRIPLET
    
      LEAST_UNSQUARED_DEVIATION
    
      LIGT
    
      GLOMAP
    
      ART
    """
    ART: typing.ClassVar[GlobalPositionEstimatorType]  # value = <GlobalPositionEstimatorType.ART: 5>
    GLOMAP: typing.ClassVar[GlobalPositionEstimatorType]  # value = <GlobalPositionEstimatorType.GLOMAP: 4>
    LEAST_UNSQUARED_DEVIATION: typing.ClassVar[GlobalPositionEstimatorType]  # value = <GlobalPositionEstimatorType.LEAST_UNSQUARED_DEVIATION: 2>
    LIGT: typing.ClassVar[GlobalPositionEstimatorType]  # value = <GlobalPositionEstimatorType.LIGT: 3>
    LINEAR_TRIPLET: typing.ClassVar[GlobalPositionEstimatorType]  # value = <GlobalPositionEstimatorType.LINEAR_TRIPLET: 1>
    NONLINEAR: typing.ClassVar[GlobalPositionEstimatorType]  # value = <GlobalPositionEstimatorType.NONLINEAR: 0>
    __members__: typing.ClassVar[dict[str, GlobalPositionEstimatorType]]  # value = {'NONLINEAR': <GlobalPositionEstimatorType.NONLINEAR: 0>, 'LINEAR_TRIPLET': <GlobalPositionEstimatorType.LINEAR_TRIPLET: 1>, 'LEAST_UNSQUARED_DEVIATION': <GlobalPositionEstimatorType.LEAST_UNSQUARED_DEVIATION: 2>, 'LIGT': <GlobalPositionEstimatorType.LIGT: 3>, 'GLOMAP': <GlobalPositionEstimatorType.GLOMAP: 4>, 'ART': <GlobalPositionEstimatorType.ART: 5>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class GlobalReconstructionEstimator(ReconstructionEstimator):
    @staticmethod
    def Estimate(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class GlobalRigReconstructor:
    @staticmethod
    def Estimate(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class GlobalRigReconstructorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def capture_graph_options(*args, **kwargs):
        ...
    @capture_graph_options.setter
    def capture_graph_options(*args, **kwargs):
        ...
    @property
    def rescale_positions_to_metric_edges(*args, **kwargs):
        ...
    @rescale_positions_to_metric_edges.setter
    def rescale_positions_to_metric_edges(*args, **kwargs):
        ...
    @property
    def sfm_options(*args, **kwargs):
        ...
    @sfm_options.setter
    def sfm_options(*args, **kwargs):
        ...
    @property
    def use_rig_constrained_ba(*args, **kwargs):
        ...
    @use_rig_constrained_ba.setter
    def use_rig_constrained_ba(*args, **kwargs):
        ...
    @property
    def use_rig_constraints_in_position_estimation(*args, **kwargs):
        ...
    @use_rig_constraints_in_position_estimation.setter
    def use_rig_constraints_in_position_estimation(*args, **kwargs):
        ...
    @property
    def use_rig_edge_scales(*args, **kwargs):
        ...
    @use_rig_edge_scales.setter
    def use_rig_edge_scales(*args, **kwargs):
        ...
class GlobalRotationEstimatorType:
    """
    Members:
    
      ROBUST_L1L2
    
      NONLINEAR
    
      LINEAR
    
      LAGRANGE_DUAL
    
      HYBRID
    """
    HYBRID: typing.ClassVar[GlobalRotationEstimatorType]  # value = <GlobalRotationEstimatorType.HYBRID: 4>
    LAGRANGE_DUAL: typing.ClassVar[GlobalRotationEstimatorType]  # value = <GlobalRotationEstimatorType.LAGRANGE_DUAL: 3>
    LINEAR: typing.ClassVar[GlobalRotationEstimatorType]  # value = <GlobalRotationEstimatorType.LINEAR: 2>
    NONLINEAR: typing.ClassVar[GlobalRotationEstimatorType]  # value = <GlobalRotationEstimatorType.NONLINEAR: 1>
    ROBUST_L1L2: typing.ClassVar[GlobalRotationEstimatorType]  # value = <GlobalRotationEstimatorType.ROBUST_L1L2: 0>
    __members__: typing.ClassVar[dict[str, GlobalRotationEstimatorType]]  # value = {'ROBUST_L1L2': <GlobalRotationEstimatorType.ROBUST_L1L2: 0>, 'NONLINEAR': <GlobalRotationEstimatorType.NONLINEAR: 1>, 'LINEAR': <GlobalRotationEstimatorType.LINEAR: 2>, 'LAGRANGE_DUAL': <GlobalRotationEstimatorType.LAGRANGE_DUAL: 3>, 'HYBRID': <GlobalRotationEstimatorType.HYBRID: 4>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class GlomapPositionEstimator(PositionEstimator):
    @staticmethod
    def EstimatePositions(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class GlomapPositionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def max_num_tracks(*args, **kwargs):
        ...
    @max_num_tracks.setter
    def max_num_tracks(*args, **kwargs):
        ...
    @property
    def min_track_length(*args, **kwargs):
        ...
    @min_track_length.setter
    def min_track_length(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def pairwise_scale_prior_weight(*args, **kwargs):
        ...
    @pairwise_scale_prior_weight.setter
    def pairwise_scale_prior_weight(*args, **kwargs):
        ...
    @property
    def robust_loss_width(*args, **kwargs):
        ...
    @robust_loss_width.setter
    def robust_loss_width(*args, **kwargs):
        ...
    @property
    def use_pairwise_scale_priors(*args, **kwargs):
        ...
    @use_pairwise_scale_priors.setter
    def use_pairwise_scale_priors(*args, **kwargs):
        ...
    @property
    def write_points_to_reconstruction(*args, **kwargs):
        ...
    @write_points_to_reconstruction.setter
    def write_points_to_reconstruction(*args, **kwargs):
        ...
class GravityPriorErrorType:
    """
    Members:
    
      VECTOR_DIFF
    
      DIRECTION_CROSS
    """
    DIRECTION_CROSS: typing.ClassVar[GravityPriorErrorType]  # value = <GravityPriorErrorType.DIRECTION_CROSS: 1>
    VECTOR_DIFF: typing.ClassVar[GravityPriorErrorType]  # value = <GravityPriorErrorType.VECTOR_DIFF: 0>
    __members__: typing.ClassVar[dict[str, GravityPriorErrorType]]  # value = {'VECTOR_DIFF': <GravityPriorErrorType.VECTOR_DIFF: 0>, 'DIRECTION_CROSS': <GravityPriorErrorType.DIRECTION_CROSS: 1>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class HybridReconstructionEstimator(ReconstructionEstimator):
    @staticmethod
    def Estimate(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class HybridRotationEstimator(RotationEstimator):
    @staticmethod
    def EstimateRotations(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class IncrementalReconstructionEstimator(ReconstructionEstimator):
    @staticmethod
    def Estimate(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class IncrementalRigReconstructor:
    @staticmethod
    def Estimate(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class IncrementalRigReconstructorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def ba_options(*args, **kwargs):
        ...
    @ba_options.setter
    def ba_options(*args, **kwargs):
        ...
    @property
    def bundle_adjust_after_localize(*args, **kwargs):
        ...
    @bundle_adjust_after_localize.setter
    def bundle_adjust_after_localize(*args, **kwargs):
        ...
    @property
    def bundle_adjust_every_n_captures(*args, **kwargs):
        ...
    @bundle_adjust_every_n_captures.setter
    def bundle_adjust_every_n_captures(*args, **kwargs):
        ...
    @property
    def max_reprojection_error_in_pixels(*args, **kwargs):
        ...
    @max_reprojection_error_in_pixels.setter
    def max_reprojection_error_in_pixels(*args, **kwargs):
        ...
    @property
    def min_num_abs_pose_features(*args, **kwargs):
        ...
    @min_num_abs_pose_features.setter
    def min_num_abs_pose_features(*args, **kwargs):
        ...
    @property
    def min_num_inliers_for_localization(*args, **kwargs):
        ...
    @min_num_inliers_for_localization.setter
    def min_num_inliers_for_localization(*args, **kwargs):
        ...
    @property
    def min_triangulation_angle_degrees(*args, **kwargs):
        ...
    @min_triangulation_angle_degrees.setter
    def min_triangulation_angle_degrees(*args, **kwargs):
        ...
    @property
    def num_seed_candidates(*args, **kwargs):
        ...
    @num_seed_candidates.setter
    def num_seed_candidates(*args, **kwargs):
        ...
    @property
    def use_generalized_localization(*args, **kwargs):
        ...
    @use_generalized_localization.setter
    def use_generalized_localization(*args, **kwargs):
        ...
    @property
    def use_rig_constrained_ba(*args, **kwargs):
        ...
    @use_rig_constrained_ba.setter
    def use_rig_constrained_ba(*args, **kwargs):
        ...
class InitFreeCameraInitType:
    """
    Members:
    
      NORMAL
    
      UNIFORM
    
      UNIT_CIRCLE
    
      EUCLIDEAN_RANDOM
    """
    EUCLIDEAN_RANDOM: typing.ClassVar[InitFreeCameraInitType]  # value = <InitFreeCameraInitType.EUCLIDEAN_RANDOM: 3>
    NORMAL: typing.ClassVar[InitFreeCameraInitType]  # value = <InitFreeCameraInitType.NORMAL: 0>
    UNIFORM: typing.ClassVar[InitFreeCameraInitType]  # value = <InitFreeCameraInitType.UNIFORM: 1>
    UNIT_CIRCLE: typing.ClassVar[InitFreeCameraInitType]  # value = <InitFreeCameraInitType.UNIT_CIRCLE: 2>
    __members__: typing.ClassVar[dict[str, InitFreeCameraInitType]]  # value = {'NORMAL': <InitFreeCameraInitType.NORMAL: 0>, 'UNIFORM': <InitFreeCameraInitType.UNIFORM: 1>, 'UNIT_CIRCLE': <InitFreeCameraInitType.UNIT_CIRCLE: 2>, 'EUCLIDEAN_RANDOM': <InitFreeCameraInitType.EUCLIDEAN_RANDOM: 3>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class InitFreeDiagnostics:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def best_restart(*args, **kwargs):
        ...
    @property
    def bundle_adjustment_time(*args, **kwargs):
        ...
    @property
    def dose_depth_scales(*args, **kwargs):
        ...
    @property
    def dose_median_relative_depth_error(*args, **kwargs):
        ...
    @property
    def dose_rms_reprojection_error_px(*args, **kwargs):
        ...
    @property
    def dropped_view_ids(*args, **kwargs):
        ...
    @property
    def focal_lengths(*args, **kwargs):
        ...
    @property
    def fraction_in_front(*args, **kwargs):
        ...
    @property
    def linear_mean_orthogonality_error(*args, **kwargs):
        ...
    @property
    def mean_orthogonality_error(*args, **kwargs):
        ...
    @property
    def metric_upgrade_success(*args, **kwargs):
        ...
    @property
    def metric_upgrade_time(*args, **kwargs):
        ...
    @property
    def num_cameras(*args, **kwargs):
        ...
    @property
    def num_observations(*args, **kwargs):
        ...
    @property
    def num_points(*args, **kwargs):
        ...
    @property
    def num_rotation_terms(*args, **kwargs):
        ...
    @property
    def ose_time(*args, **kwargs):
        ...
    @property
    def problem_build_time(*args, **kwargs):
        ...
    @property
    def restarts(*args, **kwargs):
        ...
    @property
    def used_unrefined_fallback(*args, **kwargs):
        ...
class InitFreeOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def alpha(*args, **kwargs):
        ...
    @alpha.setter
    def alpha(*args, **kwargs):
        ...
    @property
    def camera_init(*args, **kwargs):
        ...
    @camera_init.setter
    def camera_init(*args, **kwargs):
        ...
    @property
    def dose_check_before_refinement(*args, **kwargs):
        ...
    @dose_check_before_refinement.setter
    def dose_check_before_refinement(*args, **kwargs):
        ...
    @property
    def dose_depth_huber_width(*args, **kwargs):
        ...
    @dose_depth_huber_width.setter
    def dose_depth_huber_width(*args, **kwargs):
        ...
    @property
    def dose_depth_weight(*args, **kwargs):
        ...
    @dose_depth_weight.setter
    def dose_depth_weight(*args, **kwargs):
        ...
    @property
    def dose_depth_weight_schedule(*args, **kwargs):
        ...
    @dose_depth_weight_schedule.setter
    def dose_depth_weight_schedule(*args, **kwargs):
        ...
    @property
    def dose_iterations_per_stage(*args, **kwargs):
        ...
    @dose_iterations_per_stage.setter
    def dose_iterations_per_stage(*args, **kwargs):
        ...
    @property
    def dose_refinement(*args, **kwargs):
        ...
    @dose_refinement.setter
    def dose_refinement(*args, **kwargs):
        ...
    @property
    def dose_robust_from_stage(*args, **kwargs):
        ...
    @dose_robust_from_stage.setter
    def dose_robust_from_stage(*args, **kwargs):
        ...
    @property
    def expose_warmup_iterations(*args, **kwargs):
        ...
    @expose_warmup_iterations.setter
    def expose_warmup_iterations(*args, **kwargs):
        ...
    @property
    def formulation(*args, **kwargs):
        ...
    @formulation.setter
    def formulation(*args, **kwargs):
        ...
    @property
    def include_self_rotation_terms(*args, **kwargs):
        ...
    @include_self_rotation_terms.setter
    def include_self_rotation_terms(*args, **kwargs):
        ...
    @property
    def max_camera_orthogonality_error(*args, **kwargs):
        ...
    @max_camera_orthogonality_error.setter
    def max_camera_orthogonality_error(*args, **kwargs):
        ...
    @property
    def max_fraction_dropped_cameras(*args, **kwargs):
        ...
    @max_fraction_dropped_cameras.setter
    def max_fraction_dropped_cameras(*args, **kwargs):
        ...
    @property
    def max_mean_orthogonality_error(*args, **kwargs):
        ...
    @max_mean_orthogonality_error.setter
    def max_mean_orthogonality_error(*args, **kwargs):
        ...
    @property
    def max_relative_rotation_error_deg(*args, **kwargs):
        ...
    @max_relative_rotation_error_deg.setter
    def max_relative_rotation_error_deg(*args, **kwargs):
        ...
    @property
    def max_translation_direction_error_deg(*args, **kwargs):
        ...
    @max_translation_direction_error_deg.setter
    def max_translation_direction_error_deg(*args, **kwargs):
        ...
    @property
    def metric_upgrade(*args, **kwargs):
        ...
    @metric_upgrade.setter
    def metric_upgrade(*args, **kwargs):
        ...
    @property
    def min_fraction_in_front(*args, **kwargs):
        ...
    @min_fraction_in_front.setter
    def min_fraction_in_front(*args, **kwargs):
        ...
    @property
    def min_observations_per_view(*args, **kwargs):
        ...
    @min_observations_per_view.setter
    def min_observations_per_view(*args, **kwargs):
        ...
    @property
    def min_rotation_information_points(*args, **kwargs):
        ...
    @min_rotation_information_points.setter
    def min_rotation_information_points(*args, **kwargs):
        ...
    @property
    def min_track_length(*args, **kwargs):
        ...
    @min_track_length.setter
    def min_track_length(*args, **kwargs):
        ...
    @property
    def min_upgrade_conditioning(*args, **kwargs):
        ...
    @min_upgrade_conditioning.setter
    def min_upgrade_conditioning(*args, **kwargs):
        ...
    @property
    def num_random_restarts(*args, **kwargs):
        ...
    @num_random_restarts.setter
    def num_random_restarts(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def observation_normalization(*args, **kwargs):
        ...
    @observation_normalization.setter
    def observation_normalization(*args, **kwargs):
        ...
    @property
    def projective_refinement(*args, **kwargs):
        ...
    @projective_refinement.setter
    def projective_refinement(*args, **kwargs):
        ...
    @property
    def restart_selection(*args, **kwargs):
        ...
    @restart_selection.setter
    def restart_selection(*args, **kwargs):
        ...
    @property
    def rotation_normal_weight(*args, **kwargs):
        ...
    @rotation_normal_weight.setter
    def rotation_normal_weight(*args, **kwargs):
        ...
    @property
    def rotation_weight(*args, **kwargs):
        ...
    @rotation_weight.setter
    def rotation_weight(*args, **kwargs):
        ...
    @property
    def rotation_weighting(*args, **kwargs):
        ...
    @rotation_weighting.setter
    def rotation_weighting(*args, **kwargs):
        ...
    @property
    def run_metric_bundle_adjustment(*args, **kwargs):
        ...
    @run_metric_bundle_adjustment.setter
    def run_metric_bundle_adjustment(*args, **kwargs):
        ...
    @property
    def seed(*args, **kwargs):
        ...
    @seed.setter
    def seed(*args, **kwargs):
        ...
    @property
    def shared_focal_length(*args, **kwargs):
        ...
    @shared_focal_length.setter
    def shared_focal_length(*args, **kwargs):
        ...
    @property
    def upgrade_unrefined_fallback(*args, **kwargs):
        ...
    @upgrade_unrefined_fallback.setter
    def upgrade_unrefined_fallback(*args, **kwargs):
        ...
    @property
    def varpro(*args, **kwargs):
        ...
    @varpro.setter
    def varpro(*args, **kwargs):
        ...
class InitFreeReconstructionEstimator(ReconstructionEstimator):
    @staticmethod
    def Diagnostics(*args, **kwargs):
        ...
    @staticmethod
    def Estimate(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class InitFreeRestartDiagnostics:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def converged(*args, **kwargs):
        ...
    @property
    def final_cost(*args, **kwargs):
        ...
    @property
    def initial_cost(*args, **kwargs):
        ...
    @property
    def message(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @property
    def ose_rms_error(*args, **kwargs):
        ...
    @property
    def pre_refinement_check_message(*args, **kwargs):
        ...
    @property
    def refined_num_outlier_observations(*args, **kwargs):
        ...
    @property
    def refined_rms_error(*args, **kwargs):
        ...
    @property
    def refined_truncated_rms_error(*args, **kwargs):
        ...
    @property
    def refinement_iterations(*args, **kwargs):
        ...
    @property
    def refinement_time_seconds(*args, **kwargs):
        ...
    @property
    def seed(*args, **kwargs):
        ...
    @property
    def solve_time_seconds(*args, **kwargs):
        ...
    @property
    def unrefined_upgrade_attempted(*args, **kwargs):
        ...
    @property
    def unrefined_upgrade_message(*args, **kwargs):
        ...
    @property
    def unrefined_upgrade_success(*args, **kwargs):
        ...
    @property
    def upgrade_attempted(*args, **kwargs):
        ...
    @property
    def upgrade_conditioning(*args, **kwargs):
        ...
    @property
    def upgrade_fraction_in_front(*args, **kwargs):
        ...
    @property
    def upgrade_mean_orthogonality_error(*args, **kwargs):
        ...
    @property
    def upgrade_message(*args, **kwargs):
        ...
    @property
    def upgrade_num_dropped_cameras(*args, **kwargs):
        ...
    @property
    def upgrade_relative_rotation_error_deg(*args, **kwargs):
        ...
    @property
    def upgrade_success(*args, **kwargs):
        ...
    @property
    def upgrade_translation_direction_error_deg(*args, **kwargs):
        ...
class InitFreeRestartSelection:
    """
    Members:
    
      OSE_COST
    
      REPROJECTION_ERROR
    """
    OSE_COST: typing.ClassVar[InitFreeRestartSelection]  # value = <InitFreeRestartSelection.OSE_COST: 0>
    REPROJECTION_ERROR: typing.ClassVar[InitFreeRestartSelection]  # value = <InitFreeRestartSelection.REPROJECTION_ERROR: 1>
    __members__: typing.ClassVar[dict[str, InitFreeRestartSelection]]  # value = {'OSE_COST': <InitFreeRestartSelection.OSE_COST: 0>, 'REPROJECTION_ERROR': <InitFreeRestartSelection.REPROJECTION_ERROR: 1>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class LagrangeDualRotationEstimator(RotationEstimator):
    @staticmethod
    def EstimateRotations(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class LeastUnsquaredDeviationPositionEstimator(PositionEstimator):
    @staticmethod
    def EstimatePositions(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class LeastUnsquaredDeviationPositionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def convergence_criterion(*args, **kwargs):
        ...
    @convergence_criterion.setter
    def convergence_criterion(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def max_num_reweighted_iterations(*args, **kwargs):
        ...
    @max_num_reweighted_iterations.setter
    def max_num_reweighted_iterations(*args, **kwargs):
        ...
    @property
    def min_valid_scale_estimate(*args, **kwargs):
        ...
    @min_valid_scale_estimate.setter
    def min_valid_scale_estimate(*args, **kwargs):
        ...
    @property
    def use_scale_estimates(*args, **kwargs):
        ...
    @use_scale_estimates.setter
    def use_scale_estimates(*args, **kwargs):
        ...
class LiGTPositionEstimator(PositionEstimator):
    @staticmethod
    def EstimatePositions(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class LiGTPositionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def eigensolver_threshold(*args, **kwargs):
        ...
    @eigensolver_threshold.setter
    def eigensolver_threshold(*args, **kwargs):
        ...
    @property
    def irls_convergence_threshold(*args, **kwargs):
        ...
    @irls_convergence_threshold.setter
    def irls_convergence_threshold(*args, **kwargs):
        ...
    @property
    def irls_scale_multiplier(*args, **kwargs):
        ...
    @irls_scale_multiplier.setter
    def irls_scale_multiplier(*args, **kwargs):
        ...
    @property
    def max_num_views_svd(*args, **kwargs):
        ...
    @max_num_views_svd.setter
    def max_num_views_svd(*args, **kwargs):
        ...
    @property
    def max_power_iterations(*args, **kwargs):
        ...
    @max_power_iterations.setter
    def max_power_iterations(*args, **kwargs):
        ...
    @property
    def min_tracks_per_view(*args, **kwargs):
        ...
    @min_tracks_per_view.setter
    def min_tracks_per_view(*args, **kwargs):
        ...
    @property
    def normalize_constraints(*args, **kwargs):
        ...
    @normalize_constraints.setter
    def normalize_constraints(*args, **kwargs):
        ...
    @property
    def num_irls_iterations(*args, **kwargs):
        ...
    @num_irls_iterations.setter
    def num_irls_iterations(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def use_scale_constraint(*args, **kwargs):
        ...
    @use_scale_constraint.setter
    def use_scale_constraint(*args, **kwargs):
        ...
class LinearPositionEstimator(PositionEstimator):
    @staticmethod
    def EstimatePositions(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class LinearPositionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def eigensolver_threshold(*args, **kwargs):
        ...
    @eigensolver_threshold.setter
    def eigensolver_threshold(*args, **kwargs):
        ...
    @property
    def max_power_iterations(*args, **kwargs):
        ...
    @max_power_iterations.setter
    def max_power_iterations(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
class LinearRotationEstimator(RotationEstimator):
    @staticmethod
    def AddRelativeRotationConstraint(*args, **kwargs):
        ...
    @staticmethod
    def EstimateRotations(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class LinearSolverType:
    """
    Members:
    
      DENSE_QR
    
      DENSE_NORMAL_CHOLESKY
    
      DENSE_SCHUR
    
      SPARSE_NORMAL_CHOLESKY
    
      SPARSE_SCHUR
    
      ITERATIVE_SCHUR
    
      CGNR
    """
    CGNR: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.CGNR: 6>
    DENSE_NORMAL_CHOLESKY: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.DENSE_NORMAL_CHOLESKY: 0>
    DENSE_QR: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.DENSE_QR: 1>
    DENSE_SCHUR: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.DENSE_SCHUR: 3>
    ITERATIVE_SCHUR: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.ITERATIVE_SCHUR: 5>
    SPARSE_NORMAL_CHOLESKY: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.SPARSE_NORMAL_CHOLESKY: 2>
    SPARSE_SCHUR: typing.ClassVar[LinearSolverType]  # value = <LinearSolverType.SPARSE_SCHUR: 4>
    __members__: typing.ClassVar[dict[str, LinearSolverType]]  # value = {'DENSE_QR': <LinearSolverType.DENSE_QR: 1>, 'DENSE_NORMAL_CHOLESKY': <LinearSolverType.DENSE_NORMAL_CHOLESKY: 0>, 'DENSE_SCHUR': <LinearSolverType.DENSE_SCHUR: 3>, 'SPARSE_NORMAL_CHOLESKY': <LinearSolverType.SPARSE_NORMAL_CHOLESKY: 2>, 'SPARSE_SCHUR': <LinearSolverType.SPARSE_SCHUR: 4>, 'ITERATIVE_SCHUR': <LinearSolverType.ITERATIVE_SCHUR: 5>, 'CGNR': <LinearSolverType.CGNR: 6>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class LocalizeViewToReconstructionOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def assume_known_orientation(*args, **kwargs):
        ...
    @assume_known_orientation.setter
    def assume_known_orientation(*args, **kwargs):
        ...
    @property
    def ba_options(*args, **kwargs):
        ...
    @ba_options.setter
    def ba_options(*args, **kwargs):
        ...
    @property
    def bundle_adjust_view(*args, **kwargs):
        ...
    @bundle_adjust_view.setter
    def bundle_adjust_view(*args, **kwargs):
        ...
    @property
    def min_num_inliers(*args, **kwargs):
        ...
    @min_num_inliers.setter
    def min_num_inliers(*args, **kwargs):
        ...
    @property
    def pnp_type(*args, **kwargs):
        ...
    @pnp_type.setter
    def pnp_type(*args, **kwargs):
        ...
    @property
    def ransac_params(*args, **kwargs):
        ...
    @ransac_params.setter
    def ransac_params(*args, **kwargs):
        ...
    @property
    def reprojection_error_threshold_pixels(*args, **kwargs):
        ...
    @reprojection_error_threshold_pixels.setter
    def reprojection_error_threshold_pixels(*args, **kwargs):
        ...
class LossFunctionType:
    """
    Members:
    
      TRIVIAL
    
      HUBER
    
      SOFTLONE
    
      CAUCHY
    
      ARCTAN
    
      TUKEY
    """
    ARCTAN: typing.ClassVar[LossFunctionType]  # value = <LossFunctionType.ARCTAN: 4>
    CAUCHY: typing.ClassVar[LossFunctionType]  # value = <LossFunctionType.CAUCHY: 3>
    HUBER: typing.ClassVar[LossFunctionType]  # value = <LossFunctionType.HUBER: 1>
    SOFTLONE: typing.ClassVar[LossFunctionType]  # value = <LossFunctionType.SOFTLONE: 2>
    TRIVIAL: typing.ClassVar[LossFunctionType]  # value = <LossFunctionType.TRIVIAL: 0>
    TUKEY: typing.ClassVar[LossFunctionType]  # value = <LossFunctionType.TUKEY: 5>
    __members__: typing.ClassVar[dict[str, LossFunctionType]]  # value = {'TRIVIAL': <LossFunctionType.TRIVIAL: 0>, 'HUBER': <LossFunctionType.HUBER: 1>, 'SOFTLONE': <LossFunctionType.SOFTLONE: 2>, 'CAUCHY': <LossFunctionType.CAUCHY: 3>, 'ARCTAN': <LossFunctionType.ARCTAN: 4>, 'TUKEY': <LossFunctionType.TUKEY: 5>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class MetricUpgradeOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def camera_mask(*args, **kwargs):
        ...
    @camera_mask.setter
    def camera_mask(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def nonlinear_refinement(*args, **kwargs):
        ...
    @nonlinear_refinement.setter
    def nonlinear_refinement(*args, **kwargs):
        ...
    @property
    def radial_cameras(*args, **kwargs):
        ...
    @radial_cameras.setter
    def radial_cameras(*args, **kwargs):
        ...
    @property
    def shared_focal_length(*args, **kwargs):
        ...
    @shared_focal_length.setter
    def shared_focal_length(*args, **kwargs):
        ...
class MetricUpgradeResult:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def H(*args, **kwargs):
        ...
    @property
    def camera_orthogonality_errors(*args, **kwargs):
        ...
    @property
    def conditioning(*args, **kwargs):
        ...
    @property
    def focal_lengths(*args, **kwargs):
        ...
    @property
    def fraction_in_front(*args, **kwargs):
        ...
    @property
    def linear_mean_orthogonality_error(*args, **kwargs):
        ...
    @property
    def mean_orthogonality_error(*args, **kwargs):
        ...
    @property
    def nonlinear_refinement_run(*args, **kwargs):
        ...
    @property
    def point_valid(*args, **kwargs):
        ...
    @property
    def points(*args, **kwargs):
        ...
    @property
    def rotations(*args, **kwargs):
        ...
    @property
    def translations(*args, **kwargs):
        ...
class MetricUpgradeType:
    """
    Members:
    
      NONE
    
      LINEAR
    
      LINEAR_AND_NONLINEAR
    """
    LINEAR: typing.ClassVar[MetricUpgradeType]  # value = <MetricUpgradeType.LINEAR: 1>
    LINEAR_AND_NONLINEAR: typing.ClassVar[MetricUpgradeType]  # value = <MetricUpgradeType.LINEAR_AND_NONLINEAR: 2>
    NONE: typing.ClassVar[MetricUpgradeType]  # value = <MetricUpgradeType.NONE: 0>
    __members__: typing.ClassVar[dict[str, MetricUpgradeType]]  # value = {'NONE': <MetricUpgradeType.NONE: 0>, 'LINEAR': <MetricUpgradeType.LINEAR: 1>, 'LINEAR_AND_NONLINEAR': <MetricUpgradeType.LINEAR_AND_NONLINEAR: 2>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class MonoDepthRelativePoseResult:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def focal_length1(*args, **kwargs):
        ...
    @focal_length1.setter
    def focal_length1(*args, **kwargs):
        ...
    @property
    def focal_length2(*args, **kwargs):
        ...
    @focal_length2.setter
    def focal_length2(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
    @property
    def scale(*args, **kwargs):
        ...
    @scale.setter
    def scale(*args, **kwargs):
        ...
    @property
    def shift1(*args, **kwargs):
        ...
    @shift1.setter
    def shift1(*args, **kwargs):
        ...
    @property
    def shift2(*args, **kwargs):
        ...
    @shift2.setter
    def shift2(*args, **kwargs):
        ...
class NonlinearPositionEstimator(PositionEstimator):
    @staticmethod
    def EstimatePositions(*args, **kwargs):
        ...
    @staticmethod
    def EstimateRemainingPositionsInRecon(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class NonlinearPositionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def eigensolver_threshold(*args, **kwargs):
        ...
    @eigensolver_threshold.setter
    def eigensolver_threshold(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def max_power_iterations(*args, **kwargs):
        ...
    @max_power_iterations.setter
    def max_power_iterations(*args, **kwargs):
        ...
    @property
    def min_num_points_per_view(*args, **kwargs):
        ...
    @min_num_points_per_view.setter
    def min_num_points_per_view(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def point_to_camera_weight(*args, **kwargs):
        ...
    @point_to_camera_weight.setter
    def point_to_camera_weight(*args, **kwargs):
        ...
    @property
    def robust_loss_width(*args, **kwargs):
        ...
    @robust_loss_width.setter
    def robust_loss_width(*args, **kwargs):
        ...
class NonlinearRotationEstimator(RotationEstimator):
    @staticmethod
    def EstimateRotations(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class OptimizeIntrinsicsType:
    """
    Members:
    
      NONE
    
      FOCAL_LENGTH
    
      ASPECT_RATIO
    
      SKEW
    
      PRINCIPAL_POINTS
    
      RADIAL_DISTORTION
    
      TANGENTIAL_DISTORTION
    
      DISTORTION
    
      FOCAL_LENGTH_DISTORTION
    
      FOCAL_LENGTH_RADIAL_DISTORTION
    
      ALL
    """
    ALL: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.ALL: 63>
    ASPECT_RATIO: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.ASPECT_RATIO: 2>
    DISTORTION: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.DISTORTION: 48>
    FOCAL_LENGTH: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.FOCAL_LENGTH: 1>
    FOCAL_LENGTH_DISTORTION: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.FOCAL_LENGTH_DISTORTION: 49>
    FOCAL_LENGTH_RADIAL_DISTORTION: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION: 17>
    NONE: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.NONE: 0>
    PRINCIPAL_POINTS: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.PRINCIPAL_POINTS: 8>
    RADIAL_DISTORTION: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.RADIAL_DISTORTION: 16>
    SKEW: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.SKEW: 4>
    TANGENTIAL_DISTORTION: typing.ClassVar[OptimizeIntrinsicsType]  # value = <OptimizeIntrinsicsType.TANGENTIAL_DISTORTION: 32>
    __members__: typing.ClassVar[dict[str, OptimizeIntrinsicsType]]  # value = {'NONE': <OptimizeIntrinsicsType.NONE: 0>, 'FOCAL_LENGTH': <OptimizeIntrinsicsType.FOCAL_LENGTH: 1>, 'ASPECT_RATIO': <OptimizeIntrinsicsType.ASPECT_RATIO: 2>, 'SKEW': <OptimizeIntrinsicsType.SKEW: 4>, 'PRINCIPAL_POINTS': <OptimizeIntrinsicsType.PRINCIPAL_POINTS: 8>, 'RADIAL_DISTORTION': <OptimizeIntrinsicsType.RADIAL_DISTORTION: 16>, 'TANGENTIAL_DISTORTION': <OptimizeIntrinsicsType.TANGENTIAL_DISTORTION: 32>, 'DISTORTION': <OptimizeIntrinsicsType.DISTORTION: 48>, 'FOCAL_LENGTH_DISTORTION': <OptimizeIntrinsicsType.FOCAL_LENGTH_DISTORTION: 49>, 'FOCAL_LENGTH_RADIAL_DISTORTION': <OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION: 17>, 'ALL': <OptimizeIntrinsicsType.ALL: 63>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class OrthographicCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetSkew(*args, **kwargs):
        ...
    @staticmethod
    def Skew(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class OseFormulationType:
    """
    Members:
    
      POSE
    
      ROSE
    
      RPOSE
    
      EXPOSE
    
      POSE_ROT
    
      DOSE
    """
    DOSE: typing.ClassVar[OseFormulationType]  # value = <OseFormulationType.DOSE: 5>
    EXPOSE: typing.ClassVar[OseFormulationType]  # value = <OseFormulationType.EXPOSE: 3>
    POSE: typing.ClassVar[OseFormulationType]  # value = <OseFormulationType.POSE: 0>
    POSE_ROT: typing.ClassVar[OseFormulationType]  # value = <OseFormulationType.POSE_ROT: 4>
    ROSE: typing.ClassVar[OseFormulationType]  # value = <OseFormulationType.ROSE: 1>
    RPOSE: typing.ClassVar[OseFormulationType]  # value = <OseFormulationType.RPOSE: 2>
    __members__: typing.ClassVar[dict[str, OseFormulationType]]  # value = {'POSE': <OseFormulationType.POSE: 0>, 'ROSE': <OseFormulationType.ROSE: 1>, 'RPOSE': <OseFormulationType.RPOSE: 2>, 'EXPOSE': <OseFormulationType.EXPOSE: 3>, 'POSE_ROT': <OseFormulationType.POSE_ROT: 4>, 'DOSE': <OseFormulationType.DOSE: 5>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class OseObservationNormalization:
    """
    Members:
    
      CALIBRATED_RAYS
    
      PIXEL_ISOTROPIC
    """
    CALIBRATED_RAYS: typing.ClassVar[OseObservationNormalization]  # value = <OseObservationNormalization.CALIBRATED_RAYS: 0>
    PIXEL_ISOTROPIC: typing.ClassVar[OseObservationNormalization]  # value = <OseObservationNormalization.PIXEL_ISOTROPIC: 1>
    __members__: typing.ClassVar[dict[str, OseObservationNormalization]]  # value = {'CALIBRATED_RAYS': <OseObservationNormalization.CALIBRATED_RAYS: 0>, 'PIXEL_ISOTROPIC': <OseObservationNormalization.PIXEL_ISOTROPIC: 1>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class OseProblem:
    @staticmethod
    def NumCameras(*args, **kwargs):
        ...
    @staticmethod
    def NumObservations(*args, **kwargs):
        ...
    @staticmethod
    def NumPoints(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def focal_lengths(*args, **kwargs):
        ...
    @property
    def normalization(*args, **kwargs):
        ...
    @property
    def normalizations(*args, **kwargs):
        ...
    @property
    def observation_camera(*args, **kwargs):
        ...
    @property
    def observation_depths(*args, **kwargs):
        ...
    @property
    def observation_point(*args, **kwargs):
        ...
    @property
    def observations(*args, **kwargs):
        ...
    @property
    def point_offsets(*args, **kwargs):
        ...
    @property
    def rotation_terms(*args, **kwargs):
        ...
    @property
    def track_ids(*args, **kwargs):
        ...
    @property
    def view_ids(*args, **kwargs):
        ...
class OseRotationTerm:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def camera_a(*args, **kwargs):
        ...
    @camera_a.setter
    def camera_a(*args, **kwargs):
        ...
    @property
    def camera_b(*args, **kwargs):
        ...
    @camera_b.setter
    def camera_b(*args, **kwargs):
        ...
    @property
    def relative_rotation(*args, **kwargs):
        ...
    @relative_rotation.setter
    def relative_rotation(*args, **kwargs):
        ...
    @property
    def sqrt_weight_matrix(*args, **kwargs):
        ...
    @sqrt_weight_matrix.setter
    def sqrt_weight_matrix(*args, **kwargs):
        ...
    @property
    def weight(*args, **kwargs):
        ...
    @weight.setter
    def weight(*args, **kwargs):
        ...
class OseSolution:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def cameras(*args, **kwargs):
        ...
    @property
    def converged(*args, **kwargs):
        ...
    @property
    def cost_history(*args, **kwargs):
        ...
    @property
    def final_cost(*args, **kwargs):
        ...
    @property
    def initial_cost(*args, **kwargs):
        ...
    @property
    def message(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @property
    def points(*args, **kwargs):
        ...
    @property
    def solve_time_seconds(*args, **kwargs):
        ...
class PinholeCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetSkew(*args, **kwargs):
        ...
    @staticmethod
    def Skew(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class PinholeRadialTangentialCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion3(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetSkew(*args, **kwargs):
        ...
    @staticmethod
    def SetTangentialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def Skew(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class Plane:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def point(*args, **kwargs):
        ...
    @point.setter
    def point(*args, **kwargs):
        ...
    @property
    def unit_normal(*args, **kwargs):
        ...
    @unit_normal.setter
    def unit_normal(*args, **kwargs):
        ...
class PnPType:
    """
    Members:
    
      KNEIP
    
      DLS
    
      SQPnP
    
      MLPnP
    """
    DLS: typing.ClassVar[PnPType]  # value = <PnPType.DLS: 2>
    KNEIP: typing.ClassVar[PnPType]  # value = <PnPType.KNEIP: 0>
    MLPnP: typing.ClassVar[PnPType]  # value = <PnPType.MLPnP: 3>
    SQPnP: typing.ClassVar[PnPType]  # value = <PnPType.SQPnP: 1>
    __members__: typing.ClassVar[dict[str, PnPType]]  # value = {'KNEIP': <PnPType.KNEIP: 0>, 'DLS': <PnPType.DLS: 2>, 'SQPnP': <PnPType.SQPnP: 1>, 'MLPnP': <PnPType.MLPnP: 3>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class PositionEstimator:
    pass
class PreconditionerType:
    """
    Members:
    
      IDENTITY
    
      JACOBI
    
      SCHUR_JACOBI
    
      CLUSTER_JACOBI
    
      CLUSTER_TRIDIAGONAL
    """
    CLUSTER_JACOBI: typing.ClassVar[PreconditionerType]  # value = <PreconditionerType.CLUSTER_JACOBI: 3>
    CLUSTER_TRIDIAGONAL: typing.ClassVar[PreconditionerType]  # value = <PreconditionerType.CLUSTER_TRIDIAGONAL: 4>
    IDENTITY: typing.ClassVar[PreconditionerType]  # value = <PreconditionerType.IDENTITY: 0>
    JACOBI: typing.ClassVar[PreconditionerType]  # value = <PreconditionerType.JACOBI: 1>
    SCHUR_JACOBI: typing.ClassVar[PreconditionerType]  # value = <PreconditionerType.SCHUR_JACOBI: 2>
    __members__: typing.ClassVar[dict[str, PreconditionerType]]  # value = {'IDENTITY': <PreconditionerType.IDENTITY: 0>, 'JACOBI': <PreconditionerType.JACOBI: 1>, 'SCHUR_JACOBI': <PreconditionerType.SCHUR_JACOBI: 2>, 'CLUSTER_JACOBI': <PreconditionerType.CLUSTER_JACOBI: 3>, 'CLUSTER_TRIDIAGONAL': <PreconditionerType.CLUSTER_TRIDIAGONAL: 4>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class PriorScalar:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def is_set(*args, **kwargs):
        ...
    @is_set.setter
    def is_set(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
    @value.setter
    def value(*args, **kwargs):
        ...
class PriorVector2d:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def is_set(*args, **kwargs):
        ...
    @is_set.setter
    def is_set(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
    @value.setter
    def value(*args, **kwargs):
        ...
class PriorVector3d:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def is_set(*args, **kwargs):
        ...
    @is_set.setter
    def is_set(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
    @value.setter
    def value(*args, **kwargs):
        ...
class PriorVector4d:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def is_set(*args, **kwargs):
        ...
    @is_set.setter
    def is_set(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
    @value.setter
    def value(*args, **kwargs):
        ...
class PriorVector6d:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def is_set(*args, **kwargs):
        ...
    @is_set.setter
    def is_set(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
    @value.setter
    def value(*args, **kwargs):
        ...
class ProjectiveReconstruction:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def cameras(*args, **kwargs):
        ...
    @property
    def points(*args, **kwargs):
        ...
class ProjectiveRefinementOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def deterministic(*args, **kwargs):
        ...
    @deterministic.setter
    def deterministic(*args, **kwargs):
        ...
    @property
    def function_tolerance(*args, **kwargs):
        ...
    @function_tolerance.setter
    def function_tolerance(*args, **kwargs):
        ...
    @property
    def loss_function_type(*args, **kwargs):
        ...
    @loss_function_type.setter
    def loss_function_type(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def outlier_rejection_rounds(*args, **kwargs):
        ...
    @outlier_rejection_rounds.setter
    def outlier_rejection_rounds(*args, **kwargs):
        ...
    @property
    def outlier_threshold(*args, **kwargs):
        ...
    @outlier_threshold.setter
    def outlier_threshold(*args, **kwargs):
        ...
    @property
    def robust_loss_width(*args, **kwargs):
        ...
    @robust_loss_width.setter
    def robust_loss_width(*args, **kwargs):
        ...
    @property
    def verbose(*args, **kwargs):
        ...
    @verbose.setter
    def verbose(*args, **kwargs):
        ...
class ProjectiveRefinementResult:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def cameras(*args, **kwargs):
        ...
    @property
    def converged(*args, **kwargs):
        ...
    @property
    def final_inlier_rms_error(*args, **kwargs):
        ...
    @property
    def final_rms_error(*args, **kwargs):
        ...
    @property
    def final_truncated_rms_error(*args, **kwargs):
        ...
    @property
    def initial_rms_error(*args, **kwargs):
        ...
    @property
    def message(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @property
    def num_outlier_observations(*args, **kwargs):
        ...
    @property
    def num_rejection_rounds(*args, **kwargs):
        ...
    @property
    def observation_inlier(*args, **kwargs):
        ...
    @property
    def points(*args, **kwargs):
        ...
    @property
    def solve_time_seconds(*args, **kwargs):
        ...
class RadTanThinPrismFisheyeCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion3(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion4(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion5(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion6(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetTangentialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetThinPrismDistortion(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def ThinPrismDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def ThinPrismDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def ThinPrismDistortion3(*args, **kwargs):
        ...
    @staticmethod
    def ThinPrismDistortion4(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class RadialDistUncalibratedAbsolutePose:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def focal_length(*args, **kwargs):
        ...
    @focal_length.setter
    def focal_length(*args, **kwargs):
        ...
    @property
    def radial_distortion(*args, **kwargs):
        ...
    @radial_distortion.setter
    def radial_distortion(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
    @property
    def translation(*args, **kwargs):
        ...
    @translation.setter
    def translation(*args, **kwargs):
        ...
class RadialDistUncalibratedAbsolutePoseMetaData:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def max_focal_length(*args, **kwargs):
        ...
    @max_focal_length.setter
    def max_focal_length(*args, **kwargs):
        ...
    @property
    def max_radial_distortion(*args, **kwargs):
        ...
    @max_radial_distortion.setter
    def max_radial_distortion(*args, **kwargs):
        ...
    @property
    def min_focal_length(*args, **kwargs):
        ...
    @min_focal_length.setter
    def min_focal_length(*args, **kwargs):
        ...
    @property
    def min_radial_distortion(*args, **kwargs):
        ...
    @min_radial_distortion.setter
    def min_radial_distortion(*args, **kwargs):
        ...
class RadialDistortionFeatureCorrespondence:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def feature_left(*args, **kwargs):
        ...
    @feature_left.setter
    def feature_left(*args, **kwargs):
        ...
    @property
    def feature_right(*args, **kwargs):
        ...
    @feature_right.setter
    def feature_right(*args, **kwargs):
        ...
    @property
    def focal_length_estimate_left(*args, **kwargs):
        ...
    @focal_length_estimate_left.setter
    def focal_length_estimate_left(*args, **kwargs):
        ...
    @property
    def focal_length_estimate_right(*args, **kwargs):
        ...
    @focal_length_estimate_right.setter
    def focal_length_estimate_right(*args, **kwargs):
        ...
    @property
    def max_radial_distortion(*args, **kwargs):
        ...
    @max_radial_distortion.setter
    def max_radial_distortion(*args, **kwargs):
        ...
    @property
    def min_radial_distortion(*args, **kwargs):
        ...
    @min_radial_distortion.setter
    def min_radial_distortion(*args, **kwargs):
        ...
    @property
    def normalized_feature_left(*args, **kwargs):
        ...
    @normalized_feature_left.setter
    def normalized_feature_left(*args, **kwargs):
        ...
    @property
    def normalized_feature_right(*args, **kwargs):
        ...
    @normalized_feature_right.setter
    def normalized_feature_right(*args, **kwargs):
        ...
class RadialFisheyeCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class RansacType:
    """
    Members:
    
      RANSAC
    
      PROSAC
    
      LMED
    
      EXHAUSTIVE
    """
    EXHAUSTIVE: typing.ClassVar[RansacType]  # value = <RansacType.EXHAUSTIVE: 3>
    LMED: typing.ClassVar[RansacType]  # value = <RansacType.LMED: 2>
    PROSAC: typing.ClassVar[RansacType]  # value = <RansacType.PROSAC: 1>
    RANSAC: typing.ClassVar[RansacType]  # value = <RansacType.RANSAC: 0>
    __members__: typing.ClassVar[dict[str, RansacType]]  # value = {'RANSAC': <RansacType.RANSAC: 0>, 'PROSAC': <RansacType.PROSAC: 1>, 'LMED': <RansacType.LMED: 2>, 'EXHAUSTIVE': <RansacType.EXHAUSTIVE: 3>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class Reconstruction:
    @staticmethod
    def AddCameraRig(*args, **kwargs):
        ...
    @staticmethod
    def AddCapture(*args, **kwargs):
        ...
    @staticmethod
    def AddObservation(*args, **kwargs):
        ...
    @staticmethod
    def AddRigCapture(*args, **kwargs):
        ...
    @staticmethod
    def AddTrack(*args, **kwargs):
        ...
    @staticmethod
    def AddView(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsGroupIdFromViewId(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsGroupIds(*args, **kwargs):
        ...
    @staticmethod
    def CaptureIdFromRigAndTimestamp(*args, **kwargs):
        ...
    @staticmethod
    def CaptureIds(*args, **kwargs):
        ...
    @staticmethod
    def CaptureIdsForRig(*args, **kwargs):
        ...
    @staticmethod
    def GetCameraRig(*args, **kwargs):
        ...
    @staticmethod
    def GetRigCapture(*args, **kwargs):
        ...
    @staticmethod
    def GetViewRigMembership(*args, **kwargs):
        ...
    @staticmethod
    def GetViewsInCameraIntrinsicGroup(*args, **kwargs):
        ...
    @staticmethod
    def InitializeInverseDepth(*args, **kwargs):
        ...
    @staticmethod
    def InitializeTrackInverseDepth(*args, **kwargs):
        ...
    @staticmethod
    def MutableCameraRig(*args, **kwargs):
        ...
    @staticmethod
    def MutableRigCapture(*args, **kwargs):
        ...
    @staticmethod
    def MutableTrack(*args, **kwargs):
        ...
    @staticmethod
    def MutableView(*args, **kwargs):
        ...
    @staticmethod
    def Normalize(*args, **kwargs):
        ...
    @staticmethod
    def NumCameraIntrinsicGroups(*args, **kwargs):
        ...
    @staticmethod
    def NumCameraRigs(*args, **kwargs):
        ...
    @staticmethod
    def NumCaptures(*args, **kwargs):
        ...
    @staticmethod
    def NumTracks(*args, **kwargs):
        ...
    @staticmethod
    def NumViews(*args, **kwargs):
        ...
    @staticmethod
    def RemoveTrack(*args, **kwargs):
        ...
    @staticmethod
    def RemoveView(*args, **kwargs):
        ...
    @staticmethod
    def RigIds(*args, **kwargs):
        ...
    @staticmethod
    def SetViewRigMembership(*args, **kwargs):
        ...
    @staticmethod
    def Track(*args, **kwargs):
        ...
    @staticmethod
    def TrackIds(*args, **kwargs):
        ...
    @staticmethod
    def View(*args, **kwargs):
        ...
    @staticmethod
    def ViewHasRigMembership(*args, **kwargs):
        ...
    @staticmethod
    def ViewIdFromName(*args, **kwargs):
        ...
    @staticmethod
    def ViewIds(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class ReconstructionEstimator:
    @staticmethod
    def Create(*args, **kwargs):
        ...
class ReconstructionEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def absolute_pose_reprojection_error_threshold(*args, **kwargs):
        ...
    @absolute_pose_reprojection_error_threshold.setter
    def absolute_pose_reprojection_error_threshold(*args, **kwargs):
        ...
    @property
    def art_position_estimator_options(*args, **kwargs):
        ...
    @art_position_estimator_options.setter
    def art_position_estimator_options(*args, **kwargs):
        ...
    @property
    def bundle_adjust_tracks(*args, **kwargs):
        ...
    @bundle_adjust_tracks.setter
    def bundle_adjust_tracks(*args, **kwargs):
        ...
    @property
    def bundle_adjustment_backend(*args, **kwargs):
        ...
    @bundle_adjustment_backend.setter
    def bundle_adjustment_backend(*args, **kwargs):
        ...
    @property
    def bundle_adjustment_loss_function_type(*args, **kwargs):
        ...
    @bundle_adjustment_loss_function_type.setter
    def bundle_adjustment_loss_function_type(*args, **kwargs):
        ...
    @property
    def bundle_adjustment_robust_loss_width(*args, **kwargs):
        ...
    @bundle_adjustment_robust_loss_width.setter
    def bundle_adjustment_robust_loss_width(*args, **kwargs):
        ...
    @property
    def dense_linear_algebra_library_type(*args, **kwargs):
        ...
    @dense_linear_algebra_library_type.setter
    def dense_linear_algebra_library_type(*args, **kwargs):
        ...
    @property
    def extract_maximal_rigid_subgraph(*args, **kwargs):
        ...
    @extract_maximal_rigid_subgraph.setter
    def extract_maximal_rigid_subgraph(*args, **kwargs):
        ...
    @property
    def fast_ba_max_avg_bandwidth(*args, **kwargs):
        ...
    @fast_ba_max_avg_bandwidth.setter
    def fast_ba_max_avg_bandwidth(*args, **kwargs):
        ...
    @property
    def filter_relative_translations_with_1dsfm(*args, **kwargs):
        ...
    @filter_relative_translations_with_1dsfm.setter
    def filter_relative_translations_with_1dsfm(*args, **kwargs):
        ...
    @property
    def full_bundle_adjustment_growth_percent(*args, **kwargs):
        ...
    @full_bundle_adjustment_growth_percent.setter
    def full_bundle_adjustment_growth_percent(*args, **kwargs):
        ...
    @property
    def global_position_estimator_type(*args, **kwargs):
        ...
    @global_position_estimator_type.setter
    def global_position_estimator_type(*args, **kwargs):
        ...
    @property
    def global_rotation_estimator_type(*args, **kwargs):
        ...
    @global_rotation_estimator_type.setter
    def global_rotation_estimator_type(*args, **kwargs):
        ...
    @property
    def glomap_position_estimator_options(*args, **kwargs):
        ...
    @glomap_position_estimator_options.setter
    def glomap_position_estimator_options(*args, **kwargs):
        ...
    @property
    def init_free_options(*args, **kwargs):
        ...
    @init_free_options.setter
    def init_free_options(*args, **kwargs):
        ...
    @property
    def intrinsics_to_optimize(*args, **kwargs):
        ...
    @intrinsics_to_optimize.setter
    def intrinsics_to_optimize(*args, **kwargs):
        ...
    @property
    def least_unsquared_deviation_position_estimator_options(*args, **kwargs):
        ...
    @least_unsquared_deviation_position_estimator_options.setter
    def least_unsquared_deviation_position_estimator_options(*args, **kwargs):
        ...
    @property
    def ligt_position_estimator_options(*args, **kwargs):
        ...
    @ligt_position_estimator_options.setter
    def ligt_position_estimator_options(*args, **kwargs):
        ...
    @property
    def linear_solver_type(*args, **kwargs):
        ...
    @linear_solver_type.setter
    def linear_solver_type(*args, **kwargs):
        ...
    @property
    def linear_triplet_position_estimator_options(*args, **kwargs):
        ...
    @linear_triplet_position_estimator_options.setter
    def linear_triplet_position_estimator_options(*args, **kwargs):
        ...
    @property
    def localization_pnp_type(*args, **kwargs):
        ...
    @localization_pnp_type.setter
    def localization_pnp_type(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def max_reprojection_error_in_pixels(*args, **kwargs):
        ...
    @max_reprojection_error_in_pixels.setter
    def max_reprojection_error_in_pixels(*args, **kwargs):
        ...
    @property
    def min_cameras_for_iterative_solver(*args, **kwargs):
        ...
    @min_cameras_for_iterative_solver.setter
    def min_cameras_for_iterative_solver(*args, **kwargs):
        ...
    @property
    def min_num_absolute_pose_inliers(*args, **kwargs):
        ...
    @min_num_absolute_pose_inliers.setter
    def min_num_absolute_pose_inliers(*args, **kwargs):
        ...
    @property
    def min_num_optimized_tracks_per_view(*args, **kwargs):
        ...
    @min_num_optimized_tracks_per_view.setter
    def min_num_optimized_tracks_per_view(*args, **kwargs):
        ...
    @property
    def min_num_two_view_inliers(*args, **kwargs):
        ...
    @min_num_two_view_inliers.setter
    def min_num_two_view_inliers(*args, **kwargs):
        ...
    @property
    def min_triangulation_angle_degrees(*args, **kwargs):
        ...
    @min_triangulation_angle_degrees.setter
    def min_triangulation_angle_degrees(*args, **kwargs):
        ...
    @property
    def multiple_view_localization_ratio(*args, **kwargs):
        ...
    @multiple_view_localization_ratio.setter
    def multiple_view_localization_ratio(*args, **kwargs):
        ...
    @property
    def nonlinear_position_estimator_options(*args, **kwargs):
        ...
    @nonlinear_position_estimator_options.setter
    def nonlinear_position_estimator_options(*args, **kwargs):
        ...
    @property
    def num_retriangulation_iterations(*args, **kwargs):
        ...
    @num_retriangulation_iterations.setter
    def num_retriangulation_iterations(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def optimize_for_forward_facing_trajectory(*args, **kwargs):
        ...
    @optimize_for_forward_facing_trajectory.setter
    def optimize_for_forward_facing_trajectory(*args, **kwargs):
        ...
    @property
    def partial_bundle_adjustment_num_views(*args, **kwargs):
        ...
    @partial_bundle_adjustment_num_views.setter
    def partial_bundle_adjustment_num_views(*args, **kwargs):
        ...
    @property
    def preconditioner_type(*args, **kwargs):
        ...
    @preconditioner_type.setter
    def preconditioner_type(*args, **kwargs):
        ...
    @property
    def ransac_confidence(*args, **kwargs):
        ...
    @ransac_confidence.setter
    def ransac_confidence(*args, **kwargs):
        ...
    @property
    def ransac_lo_start_iterations(*args, **kwargs):
        ...
    @ransac_lo_start_iterations.setter
    def ransac_lo_start_iterations(*args, **kwargs):
        ...
    @property
    def ransac_max_iterations(*args, **kwargs):
        ...
    @ransac_max_iterations.setter
    def ransac_max_iterations(*args, **kwargs):
        ...
    @property
    def ransac_min_iterations(*args, **kwargs):
        ...
    @ransac_min_iterations.setter
    def ransac_min_iterations(*args, **kwargs):
        ...
    @property
    def ransac_use_lo(*args, **kwargs):
        ...
    @ransac_use_lo.setter
    def ransac_use_lo(*args, **kwargs):
        ...
    @property
    def ransac_use_mle(*args, **kwargs):
        ...
    @ransac_use_mle.setter
    def ransac_use_mle(*args, **kwargs):
        ...
    @property
    def reconstruction_estimator_type(*args, **kwargs):
        ...
    @reconstruction_estimator_type.setter
    def reconstruction_estimator_type(*args, **kwargs):
        ...
    @property
    def refine_camera_positions_and_points_after_position_estimation(*args, **kwargs):
        ...
    @refine_camera_positions_and_points_after_position_estimation.setter
    def refine_camera_positions_and_points_after_position_estimation(*args, **kwargs):
        ...
    @property
    def refine_relative_translations_after_rotation_estimation(*args, **kwargs):
        ...
    @refine_relative_translations_after_rotation_estimation.setter
    def refine_relative_translations_after_rotation_estimation(*args, **kwargs):
        ...
    @property
    def refine_rotations_with_rotation_only_error(*args, **kwargs):
        ...
    @refine_rotations_with_rotation_only_error.setter
    def refine_rotations_with_rotation_only_error(*args, **kwargs):
        ...
    @property
    def relative_position_estimation_max_sampson_error_pixels(*args, **kwargs):
        ...
    @relative_position_estimation_max_sampson_error_pixels.setter
    def relative_position_estimation_max_sampson_error_pixels(*args, **kwargs):
        ...
    @property
    def rotation_estimation_robust_loss_scale(*args, **kwargs):
        ...
    @rotation_estimation_robust_loss_scale.setter
    def rotation_estimation_robust_loss_scale(*args, **kwargs):
        ...
    @property
    def rotation_filtering_max_difference_degrees(*args, **kwargs):
        ...
    @rotation_filtering_max_difference_degrees.setter
    def rotation_filtering_max_difference_degrees(*args, **kwargs):
        ...
    @property
    def rotation_only_refiner_options(*args, **kwargs):
        ...
    @rotation_only_refiner_options.setter
    def rotation_only_refiner_options(*args, **kwargs):
        ...
    @property
    def sparse_linear_algebra_library_type(*args, **kwargs):
        ...
    @sparse_linear_algebra_library_type.setter
    def sparse_linear_algebra_library_type(*args, **kwargs):
        ...
    @property
    def subsample_tracks_for_bundle_adjustment(*args, **kwargs):
        ...
    @subsample_tracks_for_bundle_adjustment.setter
    def subsample_tracks_for_bundle_adjustment(*args, **kwargs):
        ...
    @property
    def track_parametrization_type(*args, **kwargs):
        ...
    @track_parametrization_type.setter
    def track_parametrization_type(*args, **kwargs):
        ...
    @property
    def track_selection_image_grid_cell_size_pixels(*args, **kwargs):
        ...
    @track_selection_image_grid_cell_size_pixels.setter
    def track_selection_image_grid_cell_size_pixels(*args, **kwargs):
        ...
    @property
    def track_subset_selection_long_track_length_threshold(*args, **kwargs):
        ...
    @track_subset_selection_long_track_length_threshold.setter
    def track_subset_selection_long_track_length_threshold(*args, **kwargs):
        ...
    @property
    def translation_filtering_num_iterations(*args, **kwargs):
        ...
    @translation_filtering_num_iterations.setter
    def translation_filtering_num_iterations(*args, **kwargs):
        ...
    @property
    def translation_filtering_projection_tolerance(*args, **kwargs):
        ...
    @translation_filtering_projection_tolerance.setter
    def translation_filtering_projection_tolerance(*args, **kwargs):
        ...
    @property
    def triangulation_max_reprojection_error_in_pixels(*args, **kwargs):
        ...
    @triangulation_max_reprojection_error_in_pixels.setter
    def triangulation_max_reprojection_error_in_pixels(*args, **kwargs):
        ...
    @property
    def triangulation_method(*args, **kwargs):
        ...
    @triangulation_method.setter
    def triangulation_method(*args, **kwargs):
        ...
    @property
    def use_inner_iterations(*args, **kwargs):
        ...
    @use_inner_iterations.setter
    def use_inner_iterations(*args, **kwargs):
        ...
    @property
    def use_mixed_precision_solves(*args, **kwargs):
        ...
    @use_mixed_precision_solves.setter
    def use_mixed_precision_solves(*args, **kwargs):
        ...
    @property
    def view_graph_max_cycle_rotation_error_degrees(*args, **kwargs):
        ...
    @view_graph_max_cycle_rotation_error_degrees.setter
    def view_graph_max_cycle_rotation_error_degrees(*args, **kwargs):
        ...
    @property
    def view_graph_min_relative_inliers(*args, **kwargs):
        ...
    @view_graph_min_relative_inliers.setter
    def view_graph_min_relative_inliers(*args, **kwargs):
        ...
    @property
    def visibility_clustering_type(*args, **kwargs):
        ...
    @visibility_clustering_type.setter
    def visibility_clustering_type(*args, **kwargs):
        ...
class ReconstructionEstimatorSummary:
    @property
    def bundle_adjustment_time(*args, **kwargs):
        ...
    @bundle_adjustment_time.setter
    def bundle_adjustment_time(*args, **kwargs):
        ...
    @property
    def camera_intrinsics_calibration_time(*args, **kwargs):
        ...
    @camera_intrinsics_calibration_time.setter
    def camera_intrinsics_calibration_time(*args, **kwargs):
        ...
    @property
    def estimated_tracks(*args, **kwargs):
        ...
    @estimated_tracks.setter
    def estimated_tracks(*args, **kwargs):
        ...
    @property
    def estimated_views(*args, **kwargs):
        ...
    @estimated_views.setter
    def estimated_views(*args, **kwargs):
        ...
    @property
    def message(*args, **kwargs):
        ...
    @message.setter
    def message(*args, **kwargs):
        ...
    @property
    def pose_estimation_time(*args, **kwargs):
        ...
    @pose_estimation_time.setter
    def pose_estimation_time(*args, **kwargs):
        ...
    @property
    def success(*args, **kwargs):
        ...
    @success.setter
    def success(*args, **kwargs):
        ...
    @property
    def total_time(*args, **kwargs):
        ...
    @total_time.setter
    def total_time(*args, **kwargs):
        ...
    @property
    def triangulation_time(*args, **kwargs):
        ...
    @triangulation_time.setter
    def triangulation_time(*args, **kwargs):
        ...
class ReconstructionEstimatorType:
    """
    Members:
    
      GLOBAL
    
      INCREMENTAL
    
      HYBRID
    
      INIT_FREE
    """
    GLOBAL: typing.ClassVar[ReconstructionEstimatorType]  # value = <ReconstructionEstimatorType.GLOBAL: 0>
    HYBRID: typing.ClassVar[ReconstructionEstimatorType]  # value = <ReconstructionEstimatorType.HYBRID: 2>
    INCREMENTAL: typing.ClassVar[ReconstructionEstimatorType]  # value = <ReconstructionEstimatorType.INCREMENTAL: 1>
    INIT_FREE: typing.ClassVar[ReconstructionEstimatorType]  # value = <ReconstructionEstimatorType.INIT_FREE: 3>
    __members__: typing.ClassVar[dict[str, ReconstructionEstimatorType]]  # value = {'GLOBAL': <ReconstructionEstimatorType.GLOBAL: 0>, 'INCREMENTAL': <ReconstructionEstimatorType.INCREMENTAL: 1>, 'HYBRID': <ReconstructionEstimatorType.HYBRID: 2>, 'INIT_FREE': <ReconstructionEstimatorType.INIT_FREE: 3>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class ReducedCameraSolverType:
    """
    Members:
    
      DENSE_CHOLESKY
    
      CUDA_DENSE_CHOLESKY
    
      SPARSE_CHOLESKY
    
      POWER_SERIES
    
      CUDA_POWER_SERIES
    """
    CUDA_DENSE_CHOLESKY: typing.ClassVar[ReducedCameraSolverType]  # value = <ReducedCameraSolverType.CUDA_DENSE_CHOLESKY: 1>
    CUDA_POWER_SERIES: typing.ClassVar[ReducedCameraSolverType]  # value = <ReducedCameraSolverType.CUDA_POWER_SERIES: 4>
    DENSE_CHOLESKY: typing.ClassVar[ReducedCameraSolverType]  # value = <ReducedCameraSolverType.DENSE_CHOLESKY: 0>
    POWER_SERIES: typing.ClassVar[ReducedCameraSolverType]  # value = <ReducedCameraSolverType.POWER_SERIES: 3>
    SPARSE_CHOLESKY: typing.ClassVar[ReducedCameraSolverType]  # value = <ReducedCameraSolverType.SPARSE_CHOLESKY: 2>
    __members__: typing.ClassVar[dict[str, ReducedCameraSolverType]]  # value = {'DENSE_CHOLESKY': <ReducedCameraSolverType.DENSE_CHOLESKY: 0>, 'CUDA_DENSE_CHOLESKY': <ReducedCameraSolverType.CUDA_DENSE_CHOLESKY: 1>, 'SPARSE_CHOLESKY': <ReducedCameraSolverType.SPARSE_CHOLESKY: 2>, 'POWER_SERIES': <ReducedCameraSolverType.POWER_SERIES: 3>, 'CUDA_POWER_SERIES': <ReducedCameraSolverType.CUDA_POWER_SERIES: 4>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class RelativePose:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def essential_matrix(*args, **kwargs):
        ...
    @essential_matrix.setter
    def essential_matrix(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
class RelativePoseConstraint:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def rotation_sqrt_weight(*args, **kwargs):
        ...
    @rotation_sqrt_weight.setter
    def rotation_sqrt_weight(*args, **kwargs):
        ...
    @property
    def scale_invariant_translation(*args, **kwargs):
        ...
    @scale_invariant_translation.setter
    def scale_invariant_translation(*args, **kwargs):
        ...
    @property
    def translation_direction_sqrt_weight(*args, **kwargs):
        ...
    @translation_direction_sqrt_weight.setter
    def translation_direction_sqrt_weight(*args, **kwargs):
        ...
    @property
    def translation_magnitude_sqrt_weight(*args, **kwargs):
        ...
    @translation_magnitude_sqrt_weight.setter
    def translation_magnitude_sqrt_weight(*args, **kwargs):
        ...
    @property
    def translation_sqrt_weight(*args, **kwargs):
        ...
    @translation_sqrt_weight.setter
    def translation_sqrt_weight(*args, **kwargs):
        ...
    @property
    def view_id_i(*args, **kwargs):
        ...
    @view_id_i.setter
    def view_id_i(*args, **kwargs):
        ...
    @property
    def view_id_j(*args, **kwargs):
        ...
    @view_id_j.setter
    def view_id_j(*args, **kwargs):
        ...
class RelativeRigInfo:
    @staticmethod
    def ToTwoViewInfo(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
    @property
    def translation(*args, **kwargs):
        ...
    @translation.setter
    def translation(*args, **kwargs):
        ...
class RigCapture:
    @staticmethod
    def GetOrientationAsAngleAxis(*args, **kwargs):
        ...
    @staticmethod
    def GetOrientationAsRotationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetPosition(*args, **kwargs):
        ...
    @staticmethod
    def GetRigId(*args, **kwargs):
        ...
    @staticmethod
    def GetTimestamp(*args, **kwargs):
        ...
    @staticmethod
    def GetViewIds(*args, **kwargs):
        ...
    @staticmethod
    def IsEstimated(*args, **kwargs):
        ...
    @staticmethod
    def NumViews(*args, **kwargs):
        ...
    @staticmethod
    def SetEstimated(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationFromAngleAxis(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationFromRotationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def SetPosition(*args, **kwargs):
        ...
    @staticmethod
    def SetTimestamp(*args, **kwargs):
        ...
    @staticmethod
    def ViewIdForCamera(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class RigSensor:
    @staticmethod
    def GetOrientationAsRotationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationFromAngleAxis(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationFromRotationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def SetPosition(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def intrinsics_group_id(*args, **kwargs):
        ...
    @intrinsics_group_id.setter
    def intrinsics_group_id(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @name.setter
    def name(*args, **kwargs):
        ...
    @property
    def optimize_extrinsics(*args, **kwargs):
        ...
    @optimize_extrinsics.setter
    def optimize_extrinsics(*args, **kwargs):
        ...
    @property
    def orientation(*args, **kwargs):
        ...
    @orientation.setter
    def orientation(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
class RigidTransformation:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
    @property
    def translation(*args, **kwargs):
        ...
    @translation.setter
    def translation(*args, **kwargs):
        ...
class RobustRotationEstimator(RotationEstimator):
    @staticmethod
    def AddRelativeRotationConstraint(*args, **kwargs):
        ...
    @staticmethod
    def EstimateRotations(*args, **kwargs):
        ...
    @staticmethod
    def SetFixedGlobalRotations(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class RobustRotationEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def irls_loss_parameter_sigma(*args, **kwargs):
        ...
    @irls_loss_parameter_sigma.setter
    def irls_loss_parameter_sigma(*args, **kwargs):
        ...
    @property
    def irls_step_convergence_threshold(*args, **kwargs):
        ...
    @irls_step_convergence_threshold.setter
    def irls_step_convergence_threshold(*args, **kwargs):
        ...
    @property
    def l1_step_convergence_threshold(*args, **kwargs):
        ...
    @l1_step_convergence_threshold.setter
    def l1_step_convergence_threshold(*args, **kwargs):
        ...
    @property
    def max_num_irls_iterations(*args, **kwargs):
        ...
    @max_num_irls_iterations.setter
    def max_num_irls_iterations(*args, **kwargs):
        ...
    @property
    def max_num_l1_iterations(*args, **kwargs):
        ...
    @max_num_l1_iterations.setter
    def max_num_l1_iterations(*args, **kwargs):
        ...
class RotationEstimator:
    pass
class RotationOnlyRefinerOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def loss_scale_px(*args, **kwargs):
        ...
    @loss_scale_px.setter
    def loss_scale_px(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def max_observations_per_view(*args, **kwargs):
        ...
    @max_observations_per_view.setter
    def max_observations_per_view(*args, **kwargs):
        ...
    @property
    def max_reference_candidates(*args, **kwargs):
        ...
    @max_reference_candidates.setter
    def max_reference_candidates(*args, **kwargs):
        ...
    @property
    def max_tracks_per_triplet(*args, **kwargs):
        ...
    @max_tracks_per_triplet.setter
    def max_tracks_per_triplet(*args, **kwargs):
        ...
    @property
    def num_outer_iterations(*args, **kwargs):
        ...
    @num_outer_iterations.setter
    def num_outer_iterations(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def require_view_graph_edges(*args, **kwargs):
        ...
    @require_view_graph_edges.setter
    def require_view_graph_edges(*args, **kwargs):
        ...
    @property
    def tuple_gate_px(*args, **kwargs):
        ...
    @tuple_gate_px.setter
    def tuple_gate_px(*args, **kwargs):
        ...
    @property
    def use_two_view_tuples(*args, **kwargs):
        ...
    @use_two_view_tuples.setter
    def use_two_view_tuples(*args, **kwargs):
        ...
    @property
    def verify_observations_px(*args, **kwargs):
        ...
    @verify_observations_px.setter
    def verify_observations_px(*args, **kwargs):
        ...
class RotationWeightingType:
    """
    Members:
    
      SCALAR
    
      TWO_VIEW_INFORMATION
    """
    SCALAR: typing.ClassVar[RotationWeightingType]  # value = <RotationWeightingType.SCALAR: 0>
    TWO_VIEW_INFORMATION: typing.ClassVar[RotationWeightingType]  # value = <RotationWeightingType.TWO_VIEW_INFORMATION: 1>
    __members__: typing.ClassVar[dict[str, RotationWeightingType]]  # value = {'SCALAR': <RotationWeightingType.SCALAR: 0>, 'TWO_VIEW_INFORMATION': <RotationWeightingType.TWO_VIEW_INFORMATION: 1>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class SequentialSim3Edge:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def measured_S_ji_log(*args, **kwargs):
        """
        Relative Sim3 S_ji as 7-vector lie algebra log
        """
    @measured_S_ji_log.setter
    def measured_S_ji_log(*args, **kwargs):
        ...
    @property
    def sqrt_information(*args, **kwargs):
        """
        7x7 sqrt-information for the relative Sim3 residual; tangent order [translation(3), rotation(3), scale(1)]
        """
    @sqrt_information.setter
    def sqrt_information(*args, **kwargs):
        ...
    @property
    def view_id_i(*args, **kwargs):
        ...
    @view_id_i.setter
    def view_id_i(*args, **kwargs):
        ...
    @property
    def view_id_j(*args, **kwargs):
        ...
    @view_id_j.setter
    def view_id_j(*args, **kwargs):
        ...
class Sim3AlignmentOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def clear_initial_sim3_params(*args, **kwargs):
        """
        Clear initial SIM3 parameters
        """
    @staticmethod
    def clear_point_weights(*args, **kwargs):
        """
        Clear point weights
        """
    @staticmethod
    def clear_target_normals(*args, **kwargs):
        """
        Clear target normals
        """
    @staticmethod
    def set_initial_sim3_params(*args, **kwargs):
        """
        Set initial SIM3 parameters
        """
    @staticmethod
    def set_point_weights(*args, **kwargs):
        """
        Set point weights
        """
    @staticmethod
    def set_target_normals(*args, **kwargs):
        """
        Set target normals for point-to-plane alignment
        """
    @property
    def alignment_type(*args, **kwargs):
        ...
    @alignment_type.setter
    def alignment_type(*args, **kwargs):
        ...
    @property
    def huber_threshold(*args, **kwargs):
        ...
    @huber_threshold.setter
    def huber_threshold(*args, **kwargs):
        ...
    @property
    def max_iterations(*args, **kwargs):
        ...
    @max_iterations.setter
    def max_iterations(*args, **kwargs):
        ...
    @property
    def outlier_threshold(*args, **kwargs):
        ...
    @outlier_threshold.setter
    def outlier_threshold(*args, **kwargs):
        ...
    @property
    def perform_optimization(*args, **kwargs):
        ...
    @perform_optimization.setter
    def perform_optimization(*args, **kwargs):
        ...
    @property
    def point_weight(*args, **kwargs):
        ...
    @point_weight.setter
    def point_weight(*args, **kwargs):
        ...
    @property
    def verbose(*args, **kwargs):
        ...
    @verbose.setter
    def verbose(*args, **kwargs):
        ...
class Sim3AlignmentSummary:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def alignment_error(*args, **kwargs):
        ...
    @alignment_error.setter
    def alignment_error(*args, **kwargs):
        ...
    @property
    def final_cost(*args, **kwargs):
        ...
    @final_cost.setter
    def final_cost(*args, **kwargs):
        ...
    @property
    def num_iterations(*args, **kwargs):
        ...
    @num_iterations.setter
    def num_iterations(*args, **kwargs):
        ...
    @property
    def sim3_params(*args, **kwargs):
        ...
    @sim3_params.setter
    def sim3_params(*args, **kwargs):
        ...
    @property
    def success(*args, **kwargs):
        ...
    @success.setter
    def success(*args, **kwargs):
        ...
class Sim3AlignmentType:
    """
    Members:
    
      POINT_TO_POINT
    
      ROBUST_POINT_TO_POINT
    
      POINT_TO_PLANE
    """
    POINT_TO_PLANE: typing.ClassVar[Sim3AlignmentType]  # value = <Sim3AlignmentType.POINT_TO_PLANE: 2>
    POINT_TO_POINT: typing.ClassVar[Sim3AlignmentType]  # value = <Sim3AlignmentType.POINT_TO_POINT: 0>
    ROBUST_POINT_TO_POINT: typing.ClassVar[Sim3AlignmentType]  # value = <Sim3AlignmentType.ROBUST_POINT_TO_POINT: 1>
    __members__: typing.ClassVar[dict[str, Sim3AlignmentType]]  # value = {'POINT_TO_POINT': <Sim3AlignmentType.POINT_TO_POINT: 0>, 'ROBUST_POINT_TO_POINT': <Sim3AlignmentType.ROBUST_POINT_TO_POINT: 1>, 'POINT_TO_PLANE': <Sim3AlignmentType.POINT_TO_PLANE: 2>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class SimilarityTransformation:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
    @property
    def scale(*args, **kwargs):
        ...
    @scale.setter
    def scale(*args, **kwargs):
        ...
    @property
    def translation(*args, **kwargs):
        ...
    @translation.setter
    def translation(*args, **kwargs):
        ...
class SparseLinearAlgebraLibraryType:
    """
    Members:
    
      SUITE_SPARSE
    
      EIGEN_SPARSE
    
      ACCELERATE_SPARSE
    """
    ACCELERATE_SPARSE: typing.ClassVar[SparseLinearAlgebraLibraryType]  # value = <SparseLinearAlgebraLibraryType.ACCELERATE_SPARSE: 2>
    EIGEN_SPARSE: typing.ClassVar[SparseLinearAlgebraLibraryType]  # value = <SparseLinearAlgebraLibraryType.EIGEN_SPARSE: 1>
    SUITE_SPARSE: typing.ClassVar[SparseLinearAlgebraLibraryType]  # value = <SparseLinearAlgebraLibraryType.SUITE_SPARSE: 0>
    __members__: typing.ClassVar[dict[str, SparseLinearAlgebraLibraryType]]  # value = {'SUITE_SPARSE': <SparseLinearAlgebraLibraryType.SUITE_SPARSE: 0>, 'EIGEN_SPARSE': <SparseLinearAlgebraLibraryType.EIGEN_SPARSE: 1>, 'ACCELERATE_SPARSE': <SparseLinearAlgebraLibraryType.ACCELERATE_SPARSE: 2>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class ThinPrismFisheyeCameraModel(CameraIntrinsicsModel):
    @staticmethod
    def AspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def CameraIntrinsicsPriorFromIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def GetCalibrationMatrix(*args, **kwargs):
        ...
    @staticmethod
    def GetSubsetFromOptimizeIntrinsicsType(*args, **kwargs):
        ...
    @staticmethod
    def NumParameters(*args, **kwargs):
        ...
    @staticmethod
    def PrintIntrinsics(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion3(*args, **kwargs):
        ...
    @staticmethod
    def RadialDistortion4(*args, **kwargs):
        ...
    @staticmethod
    def SetAspectRatio(*args, **kwargs):
        ...
    @staticmethod
    def SetFromCameraIntrinsicsPriors(*args, **kwargs):
        ...
    @staticmethod
    def SetRadialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetTangentialDistortion(*args, **kwargs):
        ...
    @staticmethod
    def SetThinPrismDistortion(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def TangentialDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def ThinPrismDistortion1(*args, **kwargs):
        ...
    @staticmethod
    def ThinPrismDistortion2(*args, **kwargs):
        ...
    @staticmethod
    def Type(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def kIntrinsicsSize(*args, **kwargs):
        ...
class Track:
    @staticmethod
    def AddView(*args, **kwargs):
        ...
    @staticmethod
    def Color(*args, **kwargs):
        ...
    @staticmethod
    def HasPositionPrior(*args, **kwargs):
        ...
    @staticmethod
    def InverseDepth(*args, **kwargs):
        ...
    @staticmethod
    def IsEstimated(*args, **kwargs):
        ...
    @staticmethod
    def NumViews(*args, **kwargs):
        ...
    @staticmethod
    def Point(*args, **kwargs):
        ...
    @staticmethod
    def PositionPrior(*args, **kwargs):
        ...
    @staticmethod
    def PositionPriorSqrtInformation(*args, **kwargs):
        ...
    @staticmethod
    def ReferenceBearingVector(*args, **kwargs):
        ...
    @staticmethod
    def ReferenceDescriptor(*args, **kwargs):
        ...
    @staticmethod
    def ReferenceViewId(*args, **kwargs):
        ...
    @staticmethod
    def RemovePositionPrior(*args, **kwargs):
        ...
    @staticmethod
    def RemoveView(*args, **kwargs):
        ...
    @staticmethod
    def SetColor(*args, **kwargs):
        ...
    @staticmethod
    def SetInverseDepth(*args, **kwargs):
        ...
    @staticmethod
    def SetIsEstimated(*args, **kwargs):
        ...
    @staticmethod
    def SetPoint(*args, **kwargs):
        ...
    @staticmethod
    def SetPositionPrior(*args, **kwargs):
        ...
    @staticmethod
    def SetPositionPriorCovariance(*args, **kwargs):
        ...
    @staticmethod
    def SetReferenceBearingVector(*args, **kwargs):
        ...
    @staticmethod
    def SetReferenceDescriptor(*args, **kwargs):
        ...
    @staticmethod
    def SetReferenceViewId(*args, **kwargs):
        ...
    @staticmethod
    def ViewIds(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class TrackBuilder:
    @staticmethod
    def AddFeatureCorrespondence(*args, **kwargs):
        ...
    @staticmethod
    def BuildTracks(*args, **kwargs):
        ...
    @staticmethod
    def BuildTracksIncremental(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class TrackEstimator:
    @staticmethod
    def EstimateAllTracks(*args, **kwargs):
        ...
    @staticmethod
    def EstimateTracks(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class TrackEstimatorOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def bundle_adjustment(*args, **kwargs):
        ...
    @bundle_adjustment.setter
    def bundle_adjustment(*args, **kwargs):
        ...
    @property
    def max_acceptable_reprojection_error_pixels(*args, **kwargs):
        ...
    @max_acceptable_reprojection_error_pixels.setter
    def max_acceptable_reprojection_error_pixels(*args, **kwargs):
        ...
    @property
    def min_triangulation_angle_degrees(*args, **kwargs):
        ...
    @min_triangulation_angle_degrees.setter
    def min_triangulation_angle_degrees(*args, **kwargs):
        ...
    @property
    def multithreaded_step_size(*args, **kwargs):
        ...
    @multithreaded_step_size.setter
    def multithreaded_step_size(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def triangulation_method(*args, **kwargs):
        ...
    @triangulation_method.setter
    def triangulation_method(*args, **kwargs):
        ...
class TrackEstimatorSummary:
    @property
    def estimated_tracks(*args, **kwargs):
        ...
    @estimated_tracks.setter
    def estimated_tracks(*args, **kwargs):
        ...
    @property
    def input_num_estimated_tracks(*args, **kwargs):
        ...
    @input_num_estimated_tracks.setter
    def input_num_estimated_tracks(*args, **kwargs):
        ...
    @property
    def num_triangulation_attempts(*args, **kwargs):
        ...
    @num_triangulation_attempts.setter
    def num_triangulation_attempts(*args, **kwargs):
        ...
class TrackParametrizationType:
    """
    Members:
    
      XYZW
    
      XYZW_MANIFOLD
    
      INVERSE_DEPTH
    """
    INVERSE_DEPTH: typing.ClassVar[TrackParametrizationType]  # value = <TrackParametrizationType.INVERSE_DEPTH: 2>
    XYZW: typing.ClassVar[TrackParametrizationType]  # value = <TrackParametrizationType.XYZW: 0>
    XYZW_MANIFOLD: typing.ClassVar[TrackParametrizationType]  # value = <TrackParametrizationType.XYZW_MANIFOLD: 1>
    __members__: typing.ClassVar[dict[str, TrackParametrizationType]]  # value = {'XYZW': <TrackParametrizationType.XYZW: 0>, 'XYZW_MANIFOLD': <TrackParametrizationType.XYZW_MANIFOLD: 1>, 'INVERSE_DEPTH': <TrackParametrizationType.INVERSE_DEPTH: 2>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class TriangulationMethodType:
    """
    Members:
    
      MIDPOINT
    
      SVD
    
      L2_MINIMIZATION
    """
    L2_MINIMIZATION: typing.ClassVar[TriangulationMethodType]  # value = <TriangulationMethodType.L2_MINIMIZATION: 2>
    MIDPOINT: typing.ClassVar[TriangulationMethodType]  # value = <TriangulationMethodType.MIDPOINT: 0>
    SVD: typing.ClassVar[TriangulationMethodType]  # value = <TriangulationMethodType.SVD: 1>
    __members__: typing.ClassVar[dict[str, TriangulationMethodType]]  # value = {'MIDPOINT': <TriangulationMethodType.MIDPOINT: 0>, 'SVD': <TriangulationMethodType.SVD: 1>, 'L2_MINIMIZATION': <TriangulationMethodType.L2_MINIMIZATION: 2>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class TwoViewBundleAdjustmentOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def ba_options(*args, **kwargs):
        ...
    @ba_options.setter
    def ba_options(*args, **kwargs):
        ...
    @property
    def constant_camera1_intrinsics(*args, **kwargs):
        ...
    @constant_camera1_intrinsics.setter
    def constant_camera1_intrinsics(*args, **kwargs):
        ...
    @property
    def constant_camera2_intrinsics(*args, **kwargs):
        ...
    @constant_camera2_intrinsics.setter
    def constant_camera2_intrinsics(*args, **kwargs):
        ...
class TwoViewInfo:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def focal_length_1(*args, **kwargs):
        ...
    @focal_length_1.setter
    def focal_length_1(*args, **kwargs):
        ...
    @property
    def focal_length_2(*args, **kwargs):
        ...
    @focal_length_2.setter
    def focal_length_2(*args, **kwargs):
        ...
    @property
    def num_homography_inliers(*args, **kwargs):
        ...
    @num_homography_inliers.setter
    def num_homography_inliers(*args, **kwargs):
        ...
    @property
    def num_verified_matches(*args, **kwargs):
        ...
    @num_verified_matches.setter
    def num_verified_matches(*args, **kwargs):
        ...
    @property
    def position_2(*args, **kwargs):
        ...
    @position_2.setter
    def position_2(*args, **kwargs):
        ...
    @property
    def rotation_2(*args, **kwargs):
        ...
    @rotation_2.setter
    def rotation_2(*args, **kwargs):
        ...
    @property
    def scale_estimate(*args, **kwargs):
        ...
    @scale_estimate.setter
    def scale_estimate(*args, **kwargs):
        ...
    @property
    def visibility_score(*args, **kwargs):
        ...
    @visibility_score.setter
    def visibility_score(*args, **kwargs):
        ...
class TwoViewRotationWeight:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def num_points(*args, **kwargs):
        ...
    @property
    def rotation_information(*args, **kwargs):
        ...
    @property
    def sqrt_weight(*args, **kwargs):
        ...
    @property
    def translation(*args, **kwargs):
        ...
class UncalibratedAbsolutePose:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def focal_length(*args, **kwargs):
        ...
    @focal_length.setter
    def focal_length(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
class UncalibratedRelativePose:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def focal_length1(*args, **kwargs):
        ...
    @focal_length1.setter
    def focal_length1(*args, **kwargs):
        ...
    @property
    def focal_length2(*args, **kwargs):
        ...
    @focal_length2.setter
    def focal_length2(*args, **kwargs):
        ...
    @property
    def fundamental_matrix(*args, **kwargs):
        ...
    @fundamental_matrix.setter
    def fundamental_matrix(*args, **kwargs):
        ...
    @property
    def position(*args, **kwargs):
        ...
    @position.setter
    def position(*args, **kwargs):
        ...
    @property
    def rotation(*args, **kwargs):
        ...
    @rotation.setter
    def rotation(*args, **kwargs):
        ...
class VarProOptions:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def function_tolerance(*args, **kwargs):
        ...
    @function_tolerance.setter
    def function_tolerance(*args, **kwargs):
        ...
    @property
    def initial_lambda(*args, **kwargs):
        ...
    @initial_lambda.setter
    def initial_lambda(*args, **kwargs):
        ...
    @property
    def lambda_decrease_factor(*args, **kwargs):
        ...
    @lambda_decrease_factor.setter
    def lambda_decrease_factor(*args, **kwargs):
        ...
    @property
    def lambda_increase_factor(*args, **kwargs):
        ...
    @lambda_increase_factor.setter
    def lambda_increase_factor(*args, **kwargs):
        ...
    @property
    def linear_solver_type(*args, **kwargs):
        ...
    @linear_solver_type.setter
    def linear_solver_type(*args, **kwargs):
        ...
    @property
    def max_lambda(*args, **kwargs):
        ...
    @max_lambda.setter
    def max_lambda(*args, **kwargs):
        ...
    @property
    def max_num_iterations(*args, **kwargs):
        ...
    @max_num_iterations.setter
    def max_num_iterations(*args, **kwargs):
        ...
    @property
    def min_lambda(*args, **kwargs):
        ...
    @min_lambda.setter
    def min_lambda(*args, **kwargs):
        ...
    @property
    def num_threads(*args, **kwargs):
        ...
    @num_threads.setter
    def num_threads(*args, **kwargs):
        ...
    @property
    def parameter_tolerance(*args, **kwargs):
        ...
    @parameter_tolerance.setter
    def parameter_tolerance(*args, **kwargs):
        ...
    @property
    def point_ridge(*args, **kwargs):
        ...
    @point_ridge.setter
    def point_ridge(*args, **kwargs):
        ...
    @property
    def power_series_max_iterations(*args, **kwargs):
        ...
    @power_series_max_iterations.setter
    def power_series_max_iterations(*args, **kwargs):
        ...
    @property
    def power_series_tolerance(*args, **kwargs):
        ...
    @power_series_tolerance.setter
    def power_series_tolerance(*args, **kwargs):
        ...
    @property
    def robust_loss_scale(*args, **kwargs):
        ...
    @robust_loss_scale.setter
    def robust_loss_scale(*args, **kwargs):
        ...
    @property
    def robust_loss_type(*args, **kwargs):
        ...
    @robust_loss_type.setter
    def robust_loss_type(*args, **kwargs):
        ...
    @property
    def verbose(*args, **kwargs):
        ...
    @verbose.setter
    def verbose(*args, **kwargs):
        ...
class VarProRobustLossType:
    """
    Members:
    
      NONE
    
      CAUCHY
    """
    CAUCHY: typing.ClassVar[VarProRobustLossType]  # value = <VarProRobustLossType.CAUCHY: 1>
    NONE: typing.ClassVar[VarProRobustLossType]  # value = <VarProRobustLossType.NONE: 0>
    __members__: typing.ClassVar[dict[str, VarProRobustLossType]]  # value = {'NONE': <VarProRobustLossType.NONE: 0>, 'CAUCHY': <VarProRobustLossType.CAUCHY: 1>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class View:
    @staticmethod
    def AddFeature(*args, **kwargs):
        ...
    @staticmethod
    def Camera(*args, **kwargs):
        """
        Camera class object
        """
    @staticmethod
    def CameraIntrinsicsPrior(*args, **kwargs):
        ...
    @staticmethod
    def GetFeature(*args, **kwargs):
        """
        Returns a copy of the feature observed for track_id, or None. Use UpdateFeature to modify the feature stored in the view.
        """
    @staticmethod
    def GetGravityPrior(*args, **kwargs):
        ...
    @staticmethod
    def GetGravityPriorSqrtInformation(*args, **kwargs):
        ...
    @staticmethod
    def GetOrientationPrior(*args, **kwargs):
        ...
    @staticmethod
    def GetOrientationPriorSqrtInformation(*args, **kwargs):
        ...
    @staticmethod
    def GetPositionPrior(*args, **kwargs):
        ...
    @staticmethod
    def GetPositionPriorSqrtInformation(*args, **kwargs):
        ...
    @staticmethod
    def GetTimestamp(*args, **kwargs):
        ...
    @staticmethod
    def GetTrack(*args, **kwargs):
        ...
    @staticmethod
    def HasGravityPrior(*args, **kwargs):
        ...
    @staticmethod
    def HasOrientationPrior(*args, **kwargs):
        ...
    @staticmethod
    def HasPositionPrior(*args, **kwargs):
        ...
    @staticmethod
    def IsEstimated(*args, **kwargs):
        ...
    @staticmethod
    def MutableCamera(*args, **kwargs):
        ...
    @staticmethod
    def MutableCameraIntrinsicsPrior(*args, **kwargs):
        ...
    @staticmethod
    def Name(*args, **kwargs):
        ...
    @staticmethod
    def NumFeatures(*args, **kwargs):
        ...
    @staticmethod
    def RemoveFeature(*args, **kwargs):
        ...
    @staticmethod
    def SetCameraIntrinsicsPrior(*args, **kwargs):
        ...
    @staticmethod
    def SetGravityPrior(*args, **kwargs):
        """
        Set the gravity prior. NOTE: despite its name, the matrix argument is the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), which bundle adjustment uses directly as the residual weight.
        """
    @staticmethod
    def SetIsEstimated(*args, **kwargs):
        ...
    @staticmethod
    def SetOrientationPrior(*args, **kwargs):
        """
        Set the orientation prior. NOTE: despite its name, the matrix argument is the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), which bundle adjustment uses directly as the residual weight.
        """
    @staticmethod
    def SetPositionPrior(*args, **kwargs):
        """
        Set the position prior. NOTE: despite its name, the matrix argument is the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), which bundle adjustment uses directly as the residual weight.
        """
    @staticmethod
    def TrackIds(*args, **kwargs):
        ...
    @staticmethod
    def UpdateFeature(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class ViewGraph:
    @staticmethod
    def AddEdge(*args, **kwargs):
        ...
    @staticmethod
    def GetAllEdges(*args, **kwargs):
        ...
    @staticmethod
    def GetEdge(*args, **kwargs):
        ...
    @staticmethod
    def GetNeighborIdsForView(*args, **kwargs):
        ...
    @staticmethod
    def HasEdge(*args, **kwargs):
        ...
    @staticmethod
    def HasView(*args, **kwargs):
        ...
    @staticmethod
    def NumEdges(*args, **kwargs):
        ...
    @staticmethod
    def NumViews(*args, **kwargs):
        ...
    @staticmethod
    def ReadFromDisk(*args, **kwargs):
        ...
    @staticmethod
    def RemoveEdge(*args, **kwargs):
        ...
    @staticmethod
    def RemoveView(*args, **kwargs):
        ...
    @staticmethod
    def WriteToDisk(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
class ViewRigMembership:
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @property
    def capture_id(*args, **kwargs):
        ...
    @capture_id.setter
    def capture_id(*args, **kwargs):
        ...
    @property
    def rig_camera_id(*args, **kwargs):
        ...
    @rig_camera_id.setter
    def rig_camera_id(*args, **kwargs):
        ...
    @property
    def rig_id(*args, **kwargs):
        ...
    @rig_id.setter
    def rig_id(*args, **kwargs):
        ...
class VisibilityClusteringType:
    """
    Members:
    
      SINGLE_LINKAGE
    
      CANONICAL_VIEWS
    """
    CANONICAL_VIEWS: typing.ClassVar[VisibilityClusteringType]  # value = <VisibilityClusteringType.CANONICAL_VIEWS: 0>
    SINGLE_LINKAGE: typing.ClassVar[VisibilityClusteringType]  # value = <VisibilityClusteringType.SINGLE_LINKAGE: 1>
    __members__: typing.ClassVar[dict[str, VisibilityClusteringType]]  # value = {'SINGLE_LINKAGE': <VisibilityClusteringType.SINGLE_LINKAGE: 1>, 'CANONICAL_VIEWS': <VisibilityClusteringType.CANONICAL_VIEWS: 0>}
    @staticmethod
    def __eq__(*args, **kwargs):
        ...
    @staticmethod
    def __getstate__(*args, **kwargs):
        ...
    @staticmethod
    def __hash__(*args, **kwargs):
        ...
    @staticmethod
    def __index__(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
    @staticmethod
    def __int__(*args, **kwargs):
        ...
    @staticmethod
    def __ne__(*args, **kwargs):
        ...
    @staticmethod
    def __repr__(*args, **kwargs):
        ...
    @staticmethod
    def __setstate__(*args, **kwargs):
        ...
    @staticmethod
    def __str__(*args, **kwargs):
        ...
    @property
    def name(*args, **kwargs):
        ...
    @property
    def value(*args, **kwargs):
        ...
class VisibilityPyramid:
    @staticmethod
    def AddPoint(*args, **kwargs):
        ...
    @staticmethod
    def ComputeScore(*args, **kwargs):
        ...
    @staticmethod
    def __init__(*args, **kwargs):
        ...
def AddFeatureCorrespondencesToTrackBuilder(*args, **kwargs):
    ...
def AddFullFeatureCorrespondencesToTrackBuilder(*args, **kwargs):
    ...
def AddObservations(*args, **kwargs):
    ...
def AddTracks(*args, **kwargs):
    ...
def AlignPointCloudsUmeyama(*args, **kwargs):
    ...
def AlignPointCloudsUmeyamaWithWeights(*args, **kwargs):
    ...
def AlignReconstructions(*args, **kwargs):
    ...
def AlignReconstructionsRobust(*args, **kwargs):
    ...
def AlignReconstructionsWithPoseGraph(*args, **kwargs):
    """
    Align variable_reconstruction to fixed via Sim(3) pose graph; returns (ok, CrossReconstructionPoseGraphSummary).
    """
def AlignRotations(*args, **kwargs):
    ...
def BuildCaptureViewGraph(*args, **kwargs):
    ...
def BuildOseProblem(*args, **kwargs):
    """
    Builds an OseProblem. view_graph may be None (not for POSE_ROT or DOSE). DOSE needs a positive depth prior on at least one observation (Feature(pixel, depth)). Returns (success, problem, error).
    """
def BulkAddViewGraphEdgesAndCorrespondences(*args, **kwargs):
    ...
def BulkEstimateTwoViewInfo(*args, **kwargs):
    ...
def BundleAdjustBALFile(*args, **kwargs):
    ...
def BundleAdjustPartialReconstruction(*args, **kwargs):
    ...
def BundleAdjustPartialViewsConstant(*args, **kwargs):
    ...
def BundleAdjustPartialViewsConstantWithRelativePoseEdges(*args, **kwargs):
    ...
def BundleAdjustReconstruction(*args, **kwargs):
    ...
def BundleAdjustReconstructionWithConstantTracks(*args, **kwargs):
    ...
def BundleAdjustReconstructionWithRelativePoseEdges(*args, **kwargs):
    ...
def BundleAdjustRigReconstruction(*args, **kwargs):
    ...
def BundleAdjustTrack(*args, **kwargs):
    ...
def BundleAdjustTrackWithCov(*args, **kwargs):
    ...
def BundleAdjustTracks(*args, **kwargs):
    ...
def BundleAdjustTracksWithCov(*args, **kwargs):
    ...
def BundleAdjustTwoViewsAngular(*args, **kwargs):
    ...
def BundleAdjustView(*args, **kwargs):
    ...
def BundleAdjustViewWithCov(*args, **kwargs):
    ...
def BundleAdjustViews(*args, **kwargs):
    ...
def BundleAdjustViewsWithCov(*args, **kwargs):
    ...
def CalibrationMatrixToIntrinsics(*args, **kwargs):
    ...
def ColorizeReconstruction(*args, **kwargs):
    ...
def ComposeFundamentalMatrix(*args, **kwargs):
    ...
def ComposeProjectionMatrix(*args, **kwargs):
    ...
def ComputeMeanReprojectionError(*args, **kwargs):
    """
    Mean L2 pixel reprojection error over estimated views and tracks.
    """
def ComputeTripletBaselineRatios(*args, **kwargs):
    ...
def ComputeTwoViewRotationWeight(*args, **kwargs):
    """
    9x9 rotation weight of Olsson & Nilsson for one view pair with x_a = R_ab x_b + t_ab (2 x N normalized observations; t_ab = 0 estimates the translation direction). Returns (success, weight).
    """
def CreateEstimatedSubreconstruction(*args, **kwargs):
    ...
def CudaReducedCameraSolverAvailable(*args, **kwargs):
    """
    True if pytheia was built with -DTHEIA_WITH_CUDA_SOLVERS=ON and a CUDA device is visible.
    """
def DecomposeEssentialMatrix(*args, **kwargs):
    ...
def DecomposeProjectionMatrix(*args, **kwargs):
    ...
def DlsPnp(*args, **kwargs):
    ...
def EssentialMatrixFromFundamentalMatrix(*args, **kwargs):
    ...
def EssentialMatrixFromTwoProjectionMatrices(*args, **kwargs):
    ...
def EstimateAbsolutePoseWithKnownOrientation(*args, **kwargs):
    ...
def EstimateCalibratedAbsolutePose(*args, **kwargs):
    ...
def EstimateDominantPlaneFromPoints(*args, **kwargs):
    ...
def EstimateEssentialMatrix(*args, **kwargs):
    ...
def EstimateFundamentalMatrix(*args, **kwargs):
    ...
def EstimateHomography(*args, **kwargs):
    ...
def EstimateMetricEdgeScales(*args, **kwargs):
    """
    Sets TwoViewInfo.scale_estimate on same-sensor capture edges from rig geometry. Returns the number of edges that received a scale.
    """
def EstimateMonoDepthRelativePose(*args, **kwargs):
    ...
def EstimateMonoDepthRelativePoseSharedFocal(*args, **kwargs):
    ...
def EstimateMonoDepthRelativePoseVaryingFocal(*args, **kwargs):
    ...
def EstimateRadialDistUncalibratedAbsolutePose(*args, **kwargs):
    ...
def EstimateRadialHomographyMatrix(*args, **kwargs):
    ...
def EstimateRelativePose(*args, **kwargs):
    ...
def EstimateRelativePoseWithKnownOrientation(*args, **kwargs):
    ...
def EstimateRelativeRigInfo(*args, **kwargs):
    ...
def EstimateRelativeRigInfoUpright(*args, **kwargs):
    ...
def EstimateRigidTransformation2D3D(*args, **kwargs):
    ...
def EstimateRigidTransformation2D3DNormalized(*args, **kwargs):
    ...
def EstimateSimilarityTransformation2D3D(*args, **kwargs):
    ...
def EstimateTriangulation(*args, **kwargs):
    ...
def EstimateTwoViewInfo(*args, **kwargs):
    ...
def EstimateUncalibratedAbsolutePose(*args, **kwargs):
    ...
def EstimateUncalibratedRelativePose(*args, **kwargs):
    ...
def EvaluateOseCost(*args, **kwargs):
    """
    Solves the points for fixed cameras. Returns (cost, points).
    """
def ExtractMaximallyParallelRigidSubgraph(*args, **kwargs):
    ...
def FilterViewGraphByRelativeInliers(*args, **kwargs):
    """
    Remove edges with fewer verified matches than min_relative_inliers times the strongest edge of either endpoint view. Returns the number of removed edges. 0 disables.
    """
def FilterViewGraphCyclesByRotation(*args, **kwargs):
    ...
def FilterViewPairsFromOrientation(*args, **kwargs):
    ...
def FilterViewPairsFromRelativeTranslation(*args, **kwargs):
    ...
def FindCommonTracksByFeatureInReconstructions(*args, **kwargs):
    ...
def FindCommonTracksInViews(*args, **kwargs):
    ...
def FindCommonViewsByName(*args, **kwargs):
    ...
def FivePointFocalLengthRadialDistortion(*args, **kwargs):
    ...
def FivePointOnePointGeneralizedRelativePose(*args, **kwargs):
    ...
def FivePointRelativePose(*args, **kwargs):
    ...
def FocalLengthsFromFundamentalMatrix(*args, **kwargs):
    ...
def FourPointHomography(*args, **kwargs):
    ...
def FourPointPoseAndFocalLength(*args, **kwargs):
    ...
def FourPointRelativePosePartialRotation(*args, **kwargs):
    ...
def FourPointUprightGeneralizedRelativePose(*args, **kwargs):
    ...
def FourPointsPoseFocalLengthRadialDistortion(*args, **kwargs):
    ...
def FundamentalMatrixFromProjectionMatrices(*args, **kwargs):
    ...
def GdlsSimilarityTransform(*args, **kwargs):
    ...
def GetBestPoseFromEssentialMatrix(*args, **kwargs):
    ...
def GetEstimatedTracksFromReconstruction(*args, **kwargs):
    ...
def GetEstimatedViewsFromReconstruction(*args, **kwargs):
    ...
def GetSim3LieFromView(*args, **kwargs):
    """
    Sim(3) camera pose as 7-vector lie algebra log (Sophus convention).
    """
def IntrinsicsToCalibrationMatrix(*args, **kwargs):
    ...
def IsTriangulatedPointInFrontOfCameras(*args, **kwargs):
    ...
def LocalizeViewToReconstruction(*args, **kwargs):
    ...
def MLPnP(*args, **kwargs):
    """
    Maximum-likelihood PnP. Requires at least six normalized 2D-3D correspondences (see kMLPnPMinimumPoints).
    """
def NormalizedEightPointFundamentalMatrix(*args, **kwargs):
    ...
def NumEstimatedTracks(*args, **kwargs):
    ...
def NumEstimatedViews(*args, **kwargs):
    ...
def OptimizeAbsolutePoseOnNormFeatures(*args, **kwargs):
    ...
def OptimizeAlignmentSim3(*args, **kwargs):
    ...
def OptimizeRelativePositionWithKnownRotation(*args, **kwargs):
    ...
def PlanarUncalibratedOrthographicPose(*args, **kwargs):
    ...
def PoseFromThreePoints(*args, **kwargs):
    ...
def PositionFromTwoRays(*args, **kwargs):
    ...
def ProjectionMatricesFromFundamentalMatrix(*args, **kwargs):
    ...
def ProjectiveRmsError(*args, **kwargs):
    ...
def PropagateAllEstimatedCapturePoses(*args, **kwargs):
    ...
def PropagateCameraPosesForCapture(*args, **kwargs):
    ...
def PruneTracksToViewGraph(*args, **kwargs):
    """
    Remove track observations whose view has no remaining view graph edge to another view of the track; removes tracks with < 2 views. Returns the number of removed observations.
    """
def RefineDoseReconstruction(*args, **kwargs):
    """
    Joint metric refinement after DOSE with per-image depth scales (Euclidean cameras, camera 0 fixed). cameras: 3x4 [R | t] per problem camera; points: 3 x N Cartesian. Requires problem.focal_lengths and problem.observation_depths. Returns (success, result); result.depth_scales are the alpha_i with D = alpha_i * d_ij, result.observation_inlier marks observations with reprojection error <= outlier_threshold_px.
    """
def RefineProjectiveReconstruction(*args, **kwargs):
    """
    Projective bundle adjustment. points: 3 x N (Cartesian) or 4 x N (homogeneous). Returns (success, result).
    """
def RefineRotationsWithRotationOnlyError(*args, **kwargs):
    ...
def RelativePoseFromTwoPointsWithKnownRotation(*args, **kwargs):
    ...
def RelativeRotationsFromViewGraph(*args, **kwargs):
    ...
def RelativeSim3BetweenViews(*args, **kwargs):
    """
    Relative Sim(3) S_i^{-1} S_j as 7-vector lie log.
    """
def RemoveDisconnectedViewPairs(*args, **kwargs):
    ...
def RunProjectiveStages(*args, **kwargs):
    """
    Runs options.num_random_restarts random starts of the OSE stage and (if enabled) projective refinement. Returns (success, best, diagnostics, error); best.points are homogeneous (4 x N).
    """
def SQPnP(*args, **kwargs):
    ...
def SampleInitialCameras(*args, **kwargs):
    ...
def SelectGoodTracksForBundleAdjustment(*args, **kwargs):
    ...
def SetCameraIntrinsicsFromPriors(*args, **kwargs):
    ...
def SetOutlierTracksToUnestimated(*args, **kwargs):
    ...
def SetReconstructionFromEstimatedPoses(*args, **kwargs):
    ...
def SetUnderconstrainedTracksToUnestimated(*args, **kwargs):
    ...
def SetUnderconstrainedViewsToUnestimated(*args, **kwargs):
    ...
def SevenPointFundamentalMatrix(*args, **kwargs):
    ...
def SharedFocalLengthsFromFundamentalMatrix(*args, **kwargs):
    ...
def Sim3FromRotationTranslationScale(*args, **kwargs):
    ...
def Sim3ToHomogeneousMatrix(*args, **kwargs):
    ...
def Sim3ToRotationTranslationScale(*args, **kwargs):
    ...
def SimTransformPartialRotation(*args, **kwargs):
    ...
def SolveOse(*args, **kwargs):
    """
    Runs VarPro from the given 3x4 cameras. For DOSE it runs the staged depth-weight continuation (dose_depth_weight_schedule, dose_iterations_per_stage) and returns the last stage. Returns (success, solution).
    """
def SufficientTriangulationAngle(*args, **kwargs):
    ...
def SwapCameras(*args, **kwargs):
    ...
def ThreePointRelativePosePartialRotation(*args, **kwargs):
    ...
def TransformReconstruction(*args, **kwargs):
    ...
def TransformReconstruction4(*args, **kwargs):
    ...
def Triangulate(*args, **kwargs):
    ...
def TriangulateDLT(*args, **kwargs):
    ...
def TriangulateMidpoint(*args, **kwargs):
    ...
def TriangulateNView(*args, **kwargs):
    ...
def TriangulateNViewSVD(*args, **kwargs):
    ...
def TwoPointPosePartialRotation(*args, **kwargs):
    ...
def UPMLPnP(*args, **kwargs):
    """
    Upright maximum-likelihood PnP with gravity and per-feature uncertainty. Requires at least three normalized 2D-3D correspondences (see kUPMLPnPMinimumPoints).
    """
def UPMLPnPWithCovariance(*args, **kwargs):
    """
    UPMLPnP with a 6x6 posterior pose covariance (Laplace approximation).
    """
def UpdateFeaturesInView(*args, **kwargs):
    ...
def UpgradeToMetric(*args, **kwargs):
    """
    Metric upgrade by self-calibration: K = I for CALIBRATED_RAYS, one focal length per camera (in observation units) for PIXEL_ISOTROPIC. points: 3 x N or 4 x N. Returns (success, result, error).
    """
def UpgradeToMetricCalibrated(*args, **kwargs):
    """
    Linear metric upgrade for normalized (calibrated) observations. points: 3 x N (Cartesian) or 4 x N (homogeneous). Returns (success, result, error).
    """
ACCELERATE_SPARSE: SparseLinearAlgebraLibraryType  # value = <SparseLinearAlgebraLibraryType.ACCELERATE_SPARSE: 2>
ALL: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.ALL: 63>
ARCTAN: LossFunctionType  # value = <LossFunctionType.ARCTAN: 4>
ART: GlobalPositionEstimatorType  # value = <GlobalPositionEstimatorType.ART: 5>
ASPECT_RATIO: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.ASPECT_RATIO: 2>
AUTO: BundleAdjustmentBackend  # value = <BundleAdjustmentBackend.AUTO: 2>
CANONICAL_VIEWS: VisibilityClusteringType  # value = <VisibilityClusteringType.CANONICAL_VIEWS: 0>
CAUCHY: LossFunctionType  # value = <LossFunctionType.CAUCHY: 3>
CERES: BundleAdjustmentBackend  # value = <BundleAdjustmentBackend.GENERAL: 0>
CGNR: LinearSolverType  # value = <LinearSolverType.CGNR: 6>
CLUSTER_JACOBI: PreconditionerType  # value = <PreconditionerType.CLUSTER_JACOBI: 3>
CLUSTER_TRIDIAGONAL: PreconditionerType  # value = <PreconditionerType.CLUSTER_TRIDIAGONAL: 4>
DENSE_NORMAL_CHOLESKY: LinearSolverType  # value = <LinearSolverType.DENSE_NORMAL_CHOLESKY: 0>
DENSE_QR: LinearSolverType  # value = <LinearSolverType.DENSE_QR: 1>
DENSE_SCHUR: LinearSolverType  # value = <LinearSolverType.DENSE_SCHUR: 3>
DIRECTION_CROSS: GravityPriorErrorType  # value = <GravityPriorErrorType.DIRECTION_CROSS: 1>
DISTORTION: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.DISTORTION: 48>
DIVISION_UNDISTORTION: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.DIVISION_UNDISTORTION: 4>
DLS: PnPType  # value = <PnPType.DLS: 2>
DOUBLE_SPHERE: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.DOUBLE_SPHERE: 5>
EIGEN: DenseLinearAlgebraLibraryType  # value = <DenseLinearAlgebraLibraryType.EIGEN: 0>
EIGEN_SPARSE: SparseLinearAlgebraLibraryType  # value = <SparseLinearAlgebraLibraryType.EIGEN_SPARSE: 1>
EXHAUSTIVE: RansacType  # value = <RansacType.EXHAUSTIVE: 3>
EXTENDED_UNIFIED: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.EXTENDED_UNIFIED: 6>
FAST_NATIVE: BundleAdjustmentBackend  # value = <BundleAdjustmentBackend.FAST_NATIVE: 1>
FISHEYE: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.FISHEYE: 2>
FOCAL_LENGTH: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.FOCAL_LENGTH: 1>
FOCAL_LENGTH_DISTORTION: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.FOCAL_LENGTH_DISTORTION: 49>
FOCAL_LENGTH_RADIAL_DISTORTION: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION: 17>
FOV: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.FOV: 3>
FULL_OPENCV: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.FULL_OPENCV: 8>
GENERAL: BundleAdjustmentBackend  # value = <BundleAdjustmentBackend.GENERAL: 0>
GLOBAL: ReconstructionEstimatorType  # value = <ReconstructionEstimatorType.GLOBAL: 0>
GLOMAP: GlobalPositionEstimatorType  # value = <GlobalPositionEstimatorType.GLOMAP: 4>
HUBER: LossFunctionType  # value = <LossFunctionType.HUBER: 1>
HYBRID: GlobalRotationEstimatorType  # value = <GlobalRotationEstimatorType.HYBRID: 4>
IDENTITY: PreconditionerType  # value = <PreconditionerType.IDENTITY: 0>
INCREMENTAL: ReconstructionEstimatorType  # value = <ReconstructionEstimatorType.INCREMENTAL: 1>
INIT_FREE: ReconstructionEstimatorType  # value = <ReconstructionEstimatorType.INIT_FREE: 3>
INVALID: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.INVALID: -1>
INVERSE_DEPTH: TrackParametrizationType  # value = <TrackParametrizationType.INVERSE_DEPTH: 2>
ITERATIVE_SCHUR: LinearSolverType  # value = <LinearSolverType.ITERATIVE_SCHUR: 5>
JACOBI: PreconditionerType  # value = <PreconditionerType.JACOBI: 1>
KNEIP: PnPType  # value = <PnPType.KNEIP: 0>
L2_MINIMIZATION: TriangulationMethodType  # value = <TriangulationMethodType.L2_MINIMIZATION: 2>
LAGRANGE_DUAL: GlobalRotationEstimatorType  # value = <GlobalRotationEstimatorType.LAGRANGE_DUAL: 3>
LAPACK: DenseLinearAlgebraLibraryType  # value = <DenseLinearAlgebraLibraryType.LAPACK: 1>
LEAST_UNSQUARED_DEVIATION: GlobalPositionEstimatorType  # value = <GlobalPositionEstimatorType.LEAST_UNSQUARED_DEVIATION: 2>
LIGT: GlobalPositionEstimatorType  # value = <GlobalPositionEstimatorType.LIGT: 3>
LINEAR: GlobalRotationEstimatorType  # value = <GlobalRotationEstimatorType.LINEAR: 2>
LINEAR_TRIPLET: GlobalPositionEstimatorType  # value = <GlobalPositionEstimatorType.LINEAR_TRIPLET: 1>
LMED: RansacType  # value = <RansacType.LMED: 2>
MIDPOINT: TriangulationMethodType  # value = <TriangulationMethodType.MIDPOINT: 0>
NONE: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.NONE: 0>
NONLINEAR: GlobalRotationEstimatorType  # value = <GlobalRotationEstimatorType.NONLINEAR: 1>
ORTHOGRAPHIC: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.ORTHOGRAPHIC: 7>
PINHOLE: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.PINHOLE: 0>
PINHOLE_RADIAL_TANGENTIAL: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL: 1>
POINT_TO_PLANE: Sim3AlignmentType  # value = <Sim3AlignmentType.POINT_TO_PLANE: 2>
POINT_TO_POINT: Sim3AlignmentType  # value = <Sim3AlignmentType.POINT_TO_POINT: 0>
PRINCIPAL_POINTS: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.PRINCIPAL_POINTS: 8>
PROSAC: RansacType  # value = <RansacType.PROSAC: 1>
RADIAL_DISTORTION: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.RADIAL_DISTORTION: 16>
RADIAL_FISHEYE: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.RADIAL_FISHEYE: 9>
RAD_TAN_THIN_PRISM_FISHEYE: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE: 11>
RANSAC: RansacType  # value = <RansacType.RANSAC: 0>
ROBUST_L1L2: GlobalRotationEstimatorType  # value = <GlobalRotationEstimatorType.ROBUST_L1L2: 0>
ROBUST_POINT_TO_POINT: Sim3AlignmentType  # value = <Sim3AlignmentType.ROBUST_POINT_TO_POINT: 1>
SCHUR_JACOBI: PreconditionerType  # value = <PreconditionerType.SCHUR_JACOBI: 2>
SINGLE_LINKAGE: VisibilityClusteringType  # value = <VisibilityClusteringType.SINGLE_LINKAGE: 1>
SKEW: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.SKEW: 4>
SOFTLONE: LossFunctionType  # value = <LossFunctionType.SOFTLONE: 2>
SPARSE_NORMAL_CHOLESKY: LinearSolverType  # value = <LinearSolverType.SPARSE_NORMAL_CHOLESKY: 2>
SPARSE_SCHUR: LinearSolverType  # value = <LinearSolverType.SPARSE_SCHUR: 4>
SUITE_SPARSE: SparseLinearAlgebraLibraryType  # value = <SparseLinearAlgebraLibraryType.SUITE_SPARSE: 0>
SVD: TriangulationMethodType  # value = <TriangulationMethodType.SVD: 1>
TANGENTIAL_DISTORTION: OptimizeIntrinsicsType  # value = <OptimizeIntrinsicsType.TANGENTIAL_DISTORTION: 32>
THIN_PRISM_FISHEYE: CameraIntrinsicsModelType  # value = <CameraIntrinsicsModelType.THIN_PRISM_FISHEYE: 10>
TRIVIAL: LossFunctionType  # value = <LossFunctionType.TRIVIAL: 0>
TUKEY: LossFunctionType  # value = <LossFunctionType.TUKEY: 5>
VECTOR_DIFF: GravityPriorErrorType  # value = <GravityPriorErrorType.VECTOR_DIFF: 0>
XYZW: TrackParametrizationType  # value = <TrackParametrizationType.XYZW: 0>
XYZW_MANIFOLD: TrackParametrizationType  # value = <TrackParametrizationType.XYZW_MANIFOLD: 1>
kInvalidTrackId: int = 4294967295
kInvalidViewId: int = 4294967295
