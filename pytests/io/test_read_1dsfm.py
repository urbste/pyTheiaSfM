"""Reading a 1DSfM problem."""

import pytest
import pytheia as pt

IDENTITY = "1 0 0 0 1 0 0 0 1"


def _write(path, eg_end):
    (path / "cc.txt").write_text("0\n1\n2\n")
    (path / "list.txt").write_text("".join(f"images/{i}.jpg 0 1000\n" for i in range(3)))
    coords = ""
    for i in range(3):
        coords += f"#index = {i}, name = {i}.jpg keys = 2, px = 500, py = 500, focal = 1000\n"
        coords += "".join(f"{k} {100 * i + k} {50 * k} 0 0 10 20 30\n" for k in range(2))
    (path / "coords.txt").write_text(coords)
    (path / "tracks.txt").write_text("2\n3 0 0 1 0 2 0\n3 0 1 1 1 2 1\n")
    pairs = [(0, 1, "1 0 0"), (0, 2, "0 1 0"), (1, 2, "0 0 1")]
    egs = "\n".join(f"{i} {j} {IDENTITY} {t}" for i, j, t in pairs)
    (path / "EGs.txt").write_text(egs + eg_end)


@pytest.mark.parametrize("eg_end", ["", "\n"])
def test_every_view_pair_is_read(tmp_path, eg_end):
    _write(tmp_path, eg_end)
    ok, recon, graph = pt.io.Read1DSFM(str(tmp_path))
    assert ok
    assert recon.NumViews() == 3 and graph.NumEdges() == 3
    edges = graph.GetAllEdges()
    # Positions are converted from Bundler's camera axes (y and z flipped).
    for pair, position in {(0, 1): [1, 0, 0], (0, 2): [0, -1, 0], (1, 2): [0, 0, -1]}.items():
        assert list(edges[pair].position_2) == position
        assert list(edges[pair].rotation_2) == [0, 0, 0]
        assert edges[pair].num_verified_matches == 2


@pytest.mark.parametrize("eg_end", ["\n2", "\n1 2 1 0 0\n", "\nx\n"])
def test_a_truncated_record_is_an_error(tmp_path, eg_end):
    _write(tmp_path, eg_end)
    assert not pt.io.Read1DSFM(str(tmp_path))[0]
