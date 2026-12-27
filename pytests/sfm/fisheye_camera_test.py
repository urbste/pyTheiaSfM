
import pytheia as pt
import numpy as np
from test_utils import Reprojection


def test_InternalParameterGetterandSetter():

    camera = pt.sfm.FisheyeCameraModel()
    assert camera.Type() == pt.sfm.CameraIntrinsicsModelType.FISHEYE

    # Check that default values are set
    assert camera.FocalLength() == 1.0
    assert camera.AspectRatio() == 1.0
    assert camera.Skew() == 0.0
    assert camera.PrincipalPointX() == 0.0
    assert camera.PrincipalPointY() == 0.0
    assert camera.RadialDistortion1() == 0.0
    assert camera.RadialDistortion2() == 0.0
    assert camera.RadialDistortion3() == 0.0
    assert camera.RadialDistortion4() == 0.0

    # Set parameters to different values.
    camera.SetFocalLength(600.0)
    camera.SetAspectRatio(0.9)
    camera.SetSkew (0.01)
    camera.SetPrincipalPoint(300.0, 400.0)
    camera.SetRadialDistortion(0.01, 0.001, 0.002, 0.003)

    # Check the values are updated
    assert camera.FocalLength() == 600.0
    assert camera.AspectRatio() == 0.9
    assert camera.Skew() == 0.01
    assert camera.PrincipalPointX() == 300.0
    assert camera.PrincipalPointY() == 400.0
    assert camera.RadialDistortion1() == 0.01
    assert camera.RadialDistortion2() == 0.001
    assert camera.RadialDistortion3() == 0.002
    assert camera.RadialDistortion4() == 0.003


# Test to ensure that the camera intrinsics are being set appropriately.

def SetFromCameraintrinsicsPrior(prior):
    default_camera = pt.sfm.FisheyeCameraModel()
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFromCameraIntrinsicsPriors(prior)

    if(prior.focal_length.is_set):
        assert camera.FocalLength() == prior.focal_length.value[0]
    else:
        assert camera.FocalLength() == default_camera.FocalLength()

    if(prior.aspect_ratio.is_set):
        assert camera.AspectRatio() == prior.aspect_ratio.value[0]
    else:
        assert camera.AspectRatio() == default_camera.AspectRatio()

    if(prior.skew.is_set):
        assert camera.Skew() == prior.skew.value[0]
    else:
        assert camera.Skew() == default_camera.Skew()

    if(prior.principal_point.is_set):
        assert camera.PrincipalPointX() == prior.principal_point.value[0]
        assert camera.PrincipalPointY() == prior.principal_point.value[1]
    else:
        assert camera.PrincipalPointX() == default_camera.PrincipalPointX()
        assert camera.PrincipalPointY() == default_camera.PrincipalPointY()

    if(prior.radial_distortion.is_set):
        assert camera.RadialDistortion1() == prior.radial_distortion.value[0]
        assert camera.RadialDistortion2() == prior.radial_distortion.value[1]
        assert camera.RadialDistortion3() == prior.radial_distortion.value[2]
        assert camera.RadialDistortion4() == prior.radial_distortion.value[3]
    else:
        assert camera.RadialDistortion1() == default_camera.RadialDistortion1()
        assert camera.RadialDistortion2() == default_camera.RadialDistortion2()
        assert camera.RadialDistortion3() == default_camera.RadialDistortion3()
        assert camera.RadialDistortion4() == default_camera.RadialDistortion4()


'''
Gradually add one prior at a time and ensure that the method still works. We
test before and after setting the "is_set" member variable to true to ensure
that setting the value of priors when is_set=false is handled properly.
'''


def test_SetFromCameraIntrinsicsPriors():
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.focal_length.value = np.array([1000.0])
    prior.principal_point.value = np.array([400.0, 300.0])
    prior.aspect_ratio.value = np.array([1.01])
    prior.skew.value = np.array([0.01])
    prior.radial_distortion.value = np.array([0.01, 0.001, 0.001, 0.001])

    SetFromCameraintrinsicsPrior(prior)

    prior.focal_length.is_set = True
    SetFromCameraintrinsicsPrior(prior)

    prior.principal_point.is_set = True
    SetFromCameraintrinsicsPrior(prior)

    prior.aspect_ratio.is_set = True
    SetFromCameraintrinsicsPrior(prior)

    prior.skew.is_set = True
    SetFromCameraintrinsicsPrior(prior)

    prior.radial_distortion.is_set = True
    SetFromCameraintrinsicsPrior(prior)


def test_reprejection_nodistortion():

    kPrincipalPoint = np.array([600.0, 400.0])
    kFocalLength = 1200
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFocalLength(kFocalLength)
    camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1])
    camera.SetRadialDistortion(0, 0, 0, 0)
    Reprojection(camera)


def test_reprejection_onedistortion():
    kPrincipalPoint = np.array([600.0, 400.0])
    kFocalLength = 1200
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFocalLength(kFocalLength)
    camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1])
    camera.SetRadialDistortion(0.01, 0, 0, 0)
    Reprojection(camera)


def test_reprejection_twodistortion():
    kPrincipalPoint = np.array([600.0, 400.0])
    kFocalLength = 1200
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFocalLength(kFocalLength)
    camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1])
    camera.SetRadialDistortion(0.01, 0.001, 0, 0)
    Reprojection(camera)


def test_reprejection_threedistortion():
    kPrincipalPoint = np.array([600.0, 400.0])
    kFocalLength = 1200
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFocalLength(kFocalLength)
    camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1])
    camera.SetRadialDistortion(0.01, 0.001, 0.001, 0)
    Reprojection(camera)


def test_reprejection_fourdistortion():
    kPrincipalPoint = np.array([600.0, 400.0])
    kFocalLength = 1200
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFocalLength(kFocalLength)
    camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1])
    camera.SetRadialDistortion(0.01, 0.001, 0.001, 0.001)
    Reprojection(camera)


def NearAxisCamera():
    camera = pt.sfm.FisheyeCameraModel()
    camera.SetFocalLength(1000.0)
    camera.SetAspectRatio(1.1)
    camera.SetSkew(0.01)
    camera.SetPrincipalPoint(600.0, 400.0)
    camera.SetRadialDistortion(0.01, 0.001, 0.001, 0.001)
    return camera


def test_projection_independent_of_ray_length():
    camera = NearAxisCamera()
    # Rays (x / z, y / z) on, near and away from the optical axis.
    rays = [(0.0, 0.0), (1e-10, 0.0), (2e-9, -3e-9), (3e-8, 1e-8),
            (3e-5, -4e-5), (0.05, 0.0), (0.5, -0.3)]
    scales = [1e-6, 1e-4, 0.0019, 0.0021, 1.0, 1e3, 1e6]
    for x, y in rays:
        point = np.array([x, y, 1.0])
        expected = camera.CameraToImageCoordinates(point)
        for scale in scales:
            # A negative scale gives a point with z < 0 on the same line.
            for sign in [1.0, -1.0]:
                pixel = camera.CameraToImageCoordinates(sign * scale * point)
                assert np.linalg.norm(pixel - expected) < 1e-8

    # The camera center has no projection and maps to the principal point.
    pixel = camera.CameraToImageCoordinates(np.zeros(3))
    assert np.all(pixel == np.array([600.0, 400.0]))


def test_continuous_across_near_axis_threshold():
    camera = NearAxisCamera()
    for z in [1e-3, 1.0, 1e3, -1.0]:
        threshold = 1e-8 * abs(z)
        direction = np.array([0.6, 0.8, 0.0]) * threshold
        axis = np.array([0.0, 0.0, z])
        inside = camera.CameraToImageCoordinates(direction * (1 - 1e-6) + axis)
        outside = camera.CameraToImageCoordinates(direction * (1 + 1e-6) + axis)
        assert np.linalg.norm(inside - outside) < 1e-9


if __name__ == "__main__":
    test_InternalParameterGetterandSetter()
    test_SetFromCameraIntrinsicsPriors()
    test_reprejection_nodistortion()
    test_reprejection_onedistortion()
    test_reprejection_twodistortion()
    test_reprejection_threedistortion()
    test_reprejection_fourdistortion()
    test_projection_independent_of_ray_length()
    test_continuous_across_near_axis_threshold()
