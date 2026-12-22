"""Features returned by View.GetFeature must stay valid when the view changes."""

import numpy as np
import pytheia as pt


def _view(num_features):
    view = pt.sfm.View("view")
    for track_id in range(num_features):
        view.AddFeature(track_id, pt.sfm.Feature(np.array([float(track_id), 1.0])))
    return view


def test_get_feature_missing_track_returns_none():
    assert _view(2).GetFeature(99) is None


def test_get_feature_survives_removal():
    view = _view(8)
    feature = view.GetFeature(0)
    point = np.asarray(view.GetFeature(1).point)
    # Removing a feature moves the last one (track 7) into the freed slot.
    assert view.RemoveFeature(0)
    assert view.RemoveFeature(1)
    np.testing.assert_array_equal(feature.point, [0.0, 1.0])
    np.testing.assert_array_equal(point, [1.0, 1.0])
    assert view.GetFeature(0) is None
    for track_id in range(2, 8):
        np.testing.assert_array_equal(
            view.GetFeature(track_id).point, [float(track_id), 1.0])


def test_get_feature_survives_growth():
    view = _view(4)
    feature = view.GetFeature(3)
    point = np.asarray(view.GetFeature(2).point)
    for track_id in range(100, 5000):
        view.AddFeature(track_id, pt.sfm.Feature(np.array([float(track_id), 0.0])))
    np.testing.assert_array_equal(feature.point, [3.0, 1.0])
    np.testing.assert_array_equal(point, [2.0, 1.0])


def test_update_feature_changes_the_stored_feature():
    view = _view(3)
    view.UpdateFeature(1, pt.sfm.Feature(np.array([5.0, 6.0])))
    np.testing.assert_array_equal(view.GetFeature(1).point, [5.0, 6.0])


def test_update_feature_stores_changes_that_keep_the_point():
    view = _view(2)
    covariance = np.array([[2.0, 0.1], [0.1, 3.0]])
    feature = view.GetFeature(1)
    feature.depth_prior = 5.0
    feature.depth_prior_variance = 0.25
    feature.covariance = covariance
    view.UpdateFeature(1, feature)
    stored = view.GetFeature(1)
    assert stored.depth_prior == 5.0
    assert stored.depth_prior_variance == 0.25
    np.testing.assert_array_equal(stored.covariance, covariance)
    np.testing.assert_array_equal(stored.point, [1.0, 1.0])
