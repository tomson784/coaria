"""Display helpers: compacted grid mesh and dirty-tile terrain redraw (no renderer needed)."""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("trimesh")

from coaria.backends.scene_assets import TerrainTiles, grid_mesh


def test_grid_mesh_drops_unused_vertices_and_returns_none_when_empty():
    X, Y = np.meshgrid(np.arange(10.0), np.arange(8.0), indexing="ij")
    Z = np.zeros_like(X)
    col = np.full(X.shape + (3,), 0.5)
    m = np.zeros(X.shape, bool)
    assert grid_mesh(X, Y, Z, col, mask=m) is None
    m[4, 4] = True
    mesh = grid_mesh(X, Y, Z, col, mask=m)
    assert len(mesh.faces) == 8 and len(mesh.vertices) == 9  # 4 quads around one vertex
    assert len(grid_mesh(X, Y, Z, col).vertices) == 80


def test_terrain_tiles_redraw_only_changed_tiles_and_share_edges():
    h = np.zeros((65, 65))
    tiles = TerrainTiles(h.shape, tile=32)
    assert len(tiles.dirty(h)) == 4  # first draw: everything
    assert tiles.dirty(h) == []
    h[10, 10] = 0.1
    assert [k for k, _ in tiles.dirty(h)] == ["terrain_0"]
    h[32, 50] = 0.1  # on the shared edge of two tiles -> both redraw (no crack)
    assert len(tiles.dirty(h)) == 2
    # changes below eps accumulate against the last drawn heights (no silent drift)
    h[50, 10] += 0.6e-4
    assert tiles.dirty(h) == []
    h[50, 10] += 0.6e-4
    assert [k for k, _ in tiles.dirty(h)] == ["terrain_2"]


def test_river_field_floor_banks_and_water():
    """Former-river gravel pit: flat working floor at z = 0 around the centre (room for the
    machines and truck lanes of the open-pit field), flood plain about 5 m higher, no hole in
    the collision crop (the flooded pond lies outside it), water only over lower ground."""
    from coaria.backends.scene_assets import (
        RIVER_PLAIN_Z,
        field_heights,
        quarry_floor_radius,
        river_pit_field,
    )
    ctr = (40.0, -10.0)
    xs, ys, Z = field_heights("river", ctr)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    ang = np.arctan2(Y - ctr[1], X - ctr[0])
    r = np.hypot(X - ctr[0], Y - ctr[1])
    pit_toe = quarry_floor_radius(ctr, 38.0, ctr[0] + np.cos(ang), ctr[1] + np.sin(ang))
    assert np.all(Z[r < pit_toe * 0.95] == 0.0)  # wherever the pit floor was, still floor
    crop = (np.abs(X - ctr[0]) <= 75) & (np.abs(Y - ctr[1]) <= 75)
    assert Z[crop].min() >= 0.0
    far = (r > 110) & (np.abs(Y - ctr[1]) < 60)
    assert abs(np.median(Z[far]) - RIVER_PLAIN_Z) < 1.0
    *_, info = river_pit_field(ctr)
    wet = np.isfinite(info["water"])
    assert wet.any() and np.all(Z[wet & (Z < info["water"])] < info["water"][wet & (Z < info["water"])])


def test_field_scenery_pit_unchanged_and_river_coloured():
    from coaria.backends import scene_assets as A
    piles = [((-14.0, 22.0), 8.0, 4.5, (0.55, 0.53, 0.50))]
    pit = A.field_scenery("pit", (8.0, 0.0), 0, piles, plant=True)
    ref = [A.quarry_pit(seed=0), A.quarry_floor(seed=1),
           A.stockpile((-14.0, 22.0), 8.0, 4.5, (0.55, 0.53, 0.50), 2), A.crusher_plant()]
    for a, b in zip(pit, ref, strict=True):
        assert np.array_equal(a.vertices, b.vertices)
        assert np.array_equal(a.visual.vertex_colors, b.visual.vertex_colors)
    river = A.field_scenery("river", (8.0, 0.0), 0, piles, plant=True)
    assert len(river) == 6  # banks, floor, water, trees, pile, plant
    for m in river:
        assert len(m.faces) and m.visual.vertex_colors.shape == (len(m.vertices), 4)
    with pytest.raises(ValueError):
        A.field_scenery("lake", (0.0, 0.0), 0, [])
