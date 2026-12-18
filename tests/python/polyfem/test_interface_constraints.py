"""Tier 1 — make_interface_constraint artifacts on a synthetic 3D mesh,
plus a self-check of the gap metric the separation test relies on."""
import numpy as np
import h5py
import pytest

from wildmeshing.polyfem_ops import constraints as mic

from geo import min_separation_3d

SIDES = ["tag_0 & ambient", "tag_1 & ambient"]


@pytest.fixture()
def artifacts(boxes3d, tmp_path):
    out = tmp_path / "constraints"
    out.mkdir()
    mic.make_interface_constraint(
        mesh_path=str(boxes3d), sides=SIDES, out_dir=str(out),
        normalize=False, scale=1.0)
    return out


def test_skin_face_counts(boxes3d):
    # Each body is a 1x2x2 box fully interior to the ambient grid; its skin
    # is 16 unit quads = 32 triangles under the Freudenthal split.
    (_, _, _, _, dim, faces, _, _, face_tags) = mic.load_mesh(
        str(boxes3d), sides=SIDES)
    assert dim == 3
    ids = np.array([t[0] for t in face_tags])
    assert (ids == 1).sum() == 32
    assert (ids == 2).sum() == 32


def test_gap_metric_on_input(boxes3d):
    # Bodies sit at x in [1,2] and [3,4]: the true surface gap is exactly 1.
    assert min_separation_3d(boxes3d, "tag_0", "tag_1") == pytest.approx(1.0)


def test_the_laplacian_is_the_only_constraint_written(artifacts):
    # No fitting constraint any more: the Laplacian's file, the collision proxy, its map and ids.
    assert sorted(p.name for p in artifacts.iterdir()) == [
        "collision_body_ids.txt", "interface_collision.obj", "interface_constraint_laplacian.hdf5",
        "interface_linear_map.hdf5"]


def test_laplacian_rows_sum_to_zero(artifacts):
    import scipy.sparse as sp
    with h5py.File(artifacts / "interface_constraint_laplacian.hdf5") as f:
        shape = f["A_triplets/shape"][()]
        L = sp.coo_matrix(
            (f["A_triplets/values"][()],
             (f["A_triplets/rows"][()], f["A_triplets/cols"][()])),
            shape=tuple(shape)).tocsr()
    assert np.allclose(np.asarray(L.sum(axis=1)).ravel(), 0.0, atol=1e-10)


def test_collision_proxy_outward_and_body_ids(artifacts, boxes3d):
    verts, faces = [], []
    for line in open(artifacts / "interface_collision.obj"):
        p = line.split()
        if p and p[0] == "v":
            verts.append([float(x) for x in p[1:4]])
        elif p and p[0] == "f":
            faces.append([int(x.split("/")[0]) - 1 for x in p[1:4]])
    V, F = np.array(verts), np.array(faces)
    ids = [[int(x) for x in ln.split()]
           for ln in open(artifacts / "collision_body_ids.txt")]
    assert len(ids) == len(F) == 64
    assert {i for row in ids for i in row} == {1, 2}

    # Normals must point away from each body's interior (bodies are convex).
    centers = {1: np.array([1.5, 2.0, 2.0]), 2: np.array([3.5, 2.0, 2.0])}
    for f, row in zip(F, ids):
        a, b, c = V[f]
        n = np.cross(b - a, c - a)
        assert np.dot(n, (a + b + c) / 3.0 - centers[row[0]]) > 0


def test_a_union_side_selects_both_skins(boxes3d):
    # One side of both bodies: (tag_0 | tag_1) facing ambient = both skins, one id.
    (_, _, _, _, _, faces, _, _, tags) = mic.load_mesh(
        boxes3d, sides=["(tag_0 | tag_1) & ambient"])
    assert len(faces) == 64
    assert all(t == [1] for t in tags)


def test_a_body_alone_holds_on_its_whole_boundary(boxes3d):
    # Fully interior body: all of its boundary faces ambient.
    whole = mic.load_mesh(boxes3d, sides=["tag_0"])[5]
    facing = mic.load_mesh(boxes3d, sides=["tag_0 & ambient"])[5]
    assert sorted(map(sorted, whole)) == sorted(map(sorted, facing))


def test_underscore_rejected(boxes3d):
    with pytest.raises(ValueError, match="ambient"):
        mic.load_mesh(boxes3d, sides=["tag_0 & _"])


def _circle(n, r):
    """A closed polygon of n vertices on the circle of radius r, as interface edges."""
    t = 2 * np.pi * np.arange(n) / n
    coords = r * np.stack([np.cos(t), np.sin(t)], axis=1)
    return np.arange(n, dtype=np.int32), coords, [(i, (i + 1) % n) for i in range(n)]


def _rest_energy(**kwargs):
    """(1/2) ||A u - b||^2 at rest (u = 0): (1/2) ||b||^2, the positions' penalty."""
    data = mic.laplacian_constraint(normalize=True, smooth_positions=True, **kwargs)
    return 0.5 * float((data["b"] ** 2).sum())


@pytest.mark.parametrize("n", [16, 64])
@pytest.mark.parametrize("r", [1.0, 10.0])
@pytest.mark.parametrize("scale", [1e-3, 1.0])
def test_the_laplacian_penalty_is_dimensionless_and_resolution_free(n, r, scale):
    # On a regular n-gon on a circle of radius r the discrete Laplacian is exactly 1/r at every
    # vertex, so (1/2) R^2 / |Gamma| * sum m_i |Lx_i|^2 = (1/2) (R / r)^2, R = the bounding box's
    # diagonal, 2 sqrt(2) r: 4, whatever the resolution, the size and the scale.
    ids, coords, edges = _circle(n, r)
    assert _rest_energy(node_ids=ids, coords=coords, interface_edges=edges,
                        scale=scale) == pytest.approx(4.0, rel=1e-12)


@pytest.mark.parametrize("r", [1.0, 10.0])
def test_the_graph_laplacian_penalty_is_dimensionless(r):
    # Graph mode (unit weights, mass 1): (1/2) ||S x||^2 / (N R^2); on the n-gon
    # |(S x)_i| = 4 r sin^2(pi / n), so it is sin^4(pi / n), whatever the size.
    n = 16
    ids, coords, edges = _circle(n, r)
    assert _rest_energy(node_ids=ids, coords=coords, interface_edges=edges, graph=True,
                        scale=1e-3) == pytest.approx(np.sin(np.pi / n) ** 4, rel=1e-12)


def test_the_displacement_penalty_acts_in_solver_units():
    # b = 0 for the displacements; A divides by the scale, so a displacement of the positions
    # by s * x (solver units) costs what the positions x cost.
    ids, coords, edges = _circle(16, 1.0)
    data = mic.laplacian_constraint(ids, coords, edges, scale=1e-3, normalize=True)
    assert not data["b"].any()
    import scipy.sparse as sp
    A = sp.coo_matrix((data["A_triplets/values"], (data["A_triplets/rows"],
                                                   data["A_triplets/cols"])),
                      shape=tuple(data["A_triplets/shape"])).tocsr()
    u = 1e-3 * coords
    assert 0.5 * float(((A @ u) ** 2).sum()) == pytest.approx(4.0, rel=1e-12)
