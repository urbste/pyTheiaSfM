"""Reading and writing files reports bad input instead of aborting."""

import pytheia as pt


def _write_bundler(directory, names):
    lists_file = directory / "list.txt"
    lists_file.write_text("".join(f"{name} 0 {500 + i}\n" for i, name in enumerate(names)))
    camera = "500 0 0\n1 0 0\n0 1 0\n0 0 1\n0 0 0\n"
    bundle_file = directory / "bundle.out"
    # The reader needs a point, here one seen by the first two cameras.
    point = "0 0 -5\n0 0 0\n2 0 0 1 1 1 0 2 2\n"
    bundle_file.write_text(f"# Bundle file v0.3\n{len(names)} 1\n" + camera * len(names) + point)
    return str(lists_file), str(bundle_file)


def _view_names(reconstruction):
    return [reconstruction.View(i).Name() for i in sorted(reconstruction.ViewIds())]


def test_bundler_images_with_the_same_file_name(tmp_path):
    files = _write_bundler(tmp_path, ["x/a.jpg", "y/a.jpg", "y/b.jpg"])
    success, reconstruction = pt.io.ReadBundlerFiles(*files)
    assert success
    assert _view_names(reconstruction) == ["a.jpg", "y/a.jpg", "b.jpg"]


def test_bundler_same_image_listed_twice(tmp_path):
    files = _write_bundler(tmp_path, ["a.jpg", "a.jpg"])
    success, _ = pt.io.ReadBundlerFiles(*files)
    assert not success


def test_write_json_to_unwritable_path(tmp_path):
    path = str(tmp_path / "missing" / "reconstruction.json")
    assert not pt.io.WriteReconstructionJson(pt.sfm.Reconstruction(), path)
