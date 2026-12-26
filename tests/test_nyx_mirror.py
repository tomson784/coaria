"""Mesh conversion of the experimental Nyx mirror (no Genesis / Nyx needed)."""
import numpy as np
import pytest

trimesh = pytest.importorskip("trimesh")

from coaria.backends.nyx_mirror import face_soup
from coaria.backends.raytrace_mirror import palette_mesh


@pytest.mark.parametrize("posed", [False, True])
def test_face_soup_matches_the_luisa_mirror(posed):
    m = trimesh.creation.icosphere(subdivisions=2)
    m.visual.vertex_colors = np.random.default_rng(0).integers(0, 256, (len(m.vertices), 4),
                                                               dtype=np.uint8)
    T = trimesh.transformations.rotation_matrix(0.7, (1, 2, 3), (0.1, 0.2, 0.3)) if posed else None
    verts, uvs = face_soup(m, T)
    want_v, _, _, want_uv = palette_mesh(m, T)
    assert verts.dtype == uvs.dtype == np.float32
    np.testing.assert_allclose(verts, want_v, atol=1e-5)
    np.testing.assert_allclose(uvs, want_uv, atol=1e-6)


def test_mesh_without_colours_is_grey():
    m = trimesh.Trimesh([[0, 0, 0], [1, 0, 0], [0, 1, 0]], [[0, 1, 2]], process=False)
    verts, uvs = face_soup(m)
    assert verts.shape == (3, 3) and np.ptp(uvs, axis=0).max() == 0
