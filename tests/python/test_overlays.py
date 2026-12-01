"""Overlay tags (simwild's overlay_tags): a tag laid over what is there instead of displacing it.

The scene, 2D: a body square [0,1]^2 and a box [0.5,1.5]x[0.25,0.75], half over the body and half
over empty space. With the box an overlay, its cells over empty space are the background (ambient)
and the box; over the body, the body and the box. A cell is the background iff it carries no tag
but overlays, and every stage keeps that: the kind travels with the mesh, in memory and in .msh.
"""
import numpy as np
import pytest

import wildmeshing as wm

BODY = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
BOX = [(0.5, 0.25), (1.5, 0.25), (1.5, 0.75), (0.5, 0.75), (0.5, 0.25)]
ISLAND = [(1.2, 0.4), (1.3, 0.4), (1.3, 0.5), (1.2, 0.5), (1.2, 0.4)]  # inside the box, off the body
GEN = {"dimension": "2", "simplify": False, "eps_rel": 1e-2, "max_iterations": 2, "num_threads": 1}


def curves(tmp_path, name, *loops):
    """One input of closed polylines: an OBJ 'l' record per loop."""
    path = tmp_path / f"{name}.obj"
    lines, n = [], 0
    for pts in loops:
        lines += [f"v {x} {y} 0" for x, y in pts]
        lines.append("l " + " ".join(str(n + 1 + i) for i in range(len(pts))))
        n += len(pts)
    path.write_text("\n".join(lines) + "\n")
    return wm.read_mesh(str(path))


def generate(tmp_path, overlays=("box",), island=False):
    """The body (with the island as a second loop of the same input: two inputs of one name are
    two tags, body and body_) and the box."""
    body = curves(tmp_path, "body", BODY, ISLAND) if island else curves(tmp_path, "body", BODY)
    inputs = {"body": body, "box": curves(tmp_path, "box", BOX)}
    return wm.simwild({**GEN, "input": ["body", "box"], "input_names": ["body", "box"],
                       "overlay_tags": list(overlays)}, inputs)[0]["mesh"]


def tags(mesh):
    t = mesh["cells"]["triangle"]["attributes"]["tags"]
    return t["labels"], np.asarray(t["values"]) != 0, t.get("overlays", [])


def column(mesh, label):
    labels, member, _ = tags(mesh)
    return member[:, labels.index(label)]


def op(mesh, **options):
    return wm.simwild({"dimension": "2", "num_threads": 1, "input": ["m"], **options},
                      {"m": mesh})[0]["mesh"]


def test_an_overlay_keeps_the_background_under_it(tmp_path):
    m = generate(tmp_path)
    labels, member, overlays = tags(m)
    assert labels == ["body", "box", "ambient"] and overlays == ["box"]
    body, box, ambient = column(m, "body"), column(m, "box"), column(m, "ambient")
    assert (box & ~body).any() and (box & body).any()
    assert ambient[box & ~body].all()  # the box over empty space is the background too
    assert not ambient[body].any()  # the background never shares a cell with a body
    assert (ambient == ~body).all()


def test_without_the_overlay_the_box_is_a_body(tmp_path):
    m = generate(tmp_path, overlays=())
    assert tags(m)[2] == []
    assert not column(m, "ambient")[column(m, "box")].any()


def test_the_kind_travels_through_a_file_and_the_next_stage(tmp_path):
    m = generate(tmp_path)
    path = str(tmp_path / "m.msh")
    wm.write_mesh(path, m)
    back = wm.read_mesh(path)
    assert tags(back)[2] == ["box"]
    np.testing.assert_array_equal(tags(back)[1], tags(m)[1])
    remeshed = op(back, max_iterations=1, simplify=False)  # no overlay_tags given here
    assert tags(remeshed)[2] == ["box"]
    assert (column(remeshed, "ambient") == ~column(remeshed, "body")).all()


def test_a_body_removed_under_an_overlay_leaves_the_background(tmp_path):
    """keep_lcc keeps the body's largest piece: the island inside the box loses the body tag,
    and its cells, the box alone, are the background."""
    m = generate(tmp_path, island=True)
    island = column(m, "body") & column(m, "box") & (m["V"][m["cells"]["triangle"]["connectivity"]]
                                                       .mean(1)[:, 0] > 1.1)
    assert island.any()
    kept = op(m, operation="keep_lcc", keep_lcc_tags=["body"])
    centres = kept["V"][kept["cells"]["triangle"]["connectivity"]].mean(1)
    off_body = centres[:, 0] > 1.1
    assert not column(kept, "body")[off_body].any()
    assert column(kept, "ambient")[off_body & column(kept, "box")].all()


def test_ambient_written_by_replace_tags_keeps_the_overlay(tmp_path):
    m = generate(tmp_path)
    out = op(m, operation="replace_tags", replace_tags_in=["body"], replace_tags_out=["ambient"])
    assert not column(out, "body").any()
    assert column(out, "ambient").all()
    assert column(out, "box").sum() == column(m, "box").sum()  # the overlay stays


def test_fill_holes_of_the_background_removes_the_bodies_it_encloses(tmp_path):
    """The background's holes are the bodies it encloses: the square and the island, neither on
    the domain's wall. Filled with the background, they lose the body tag; the box stays."""
    m = generate(tmp_path, island=True)
    out = op(m, operation="fill_holes_topo", fill_holes_tags=["ambient"])
    assert not column(out, "body").any()  # every body piece is enclosed by the background
    assert column(out, "box").sum() == column(m, "box").sum()


def test_keep_lcc_of_the_background_changes_nothing(tmp_path):
    m = generate(tmp_path)
    out = op(m, operation="keep_lcc", keep_lcc_tags=["ambient"])
    np.testing.assert_array_equal(tags(out)[1], tags(m)[1])


@pytest.mark.parametrize("options, message", [
    ({"operation": "keep_lcc", "keep_lcc_tags": ["_"]}, "written 'ambient'"),
    ({"operation": "resolve_overlaps", "resolve_overlaps_tags": [["body", "ambient"]]},
     "never overlaps a body"),
    ({"operation": "remeshing", "overlay_tags": ["ambient"]}, "no tag to lay over"),
    ({"operation": "remeshing", "overlay_tags": ["lid"]}, "no tag of the mesh's cells"),
])
def test_refusals(tmp_path, options, message):
    m = generate(tmp_path)
    with pytest.raises(Exception, match=message):
        op(m, **options)


def test_ambient_is_no_input_name(tmp_path):
    with pytest.raises(Exception, match="reserved"):
        wm.simwild({**GEN, "input": ["body"], "input_names": ["ambient"]},
                   {"body": curves(tmp_path, "body", BODY)})


def offset(mesh, output_tags, **extra):
    return wm.topological_offset({"input": "m", "num_threads": 1, "optimize_offset": False,
                                  "offsets": [{"selection": "body", "output_tags": output_tags,
                                               "target_distance": 0.05}], **extra},
                                 {"m": mesh})[0]["mesh"]


def test_an_offset_band_keeps_the_overlays_it_covers(tmp_path):
    """The band around the body, written ["ambient"]: the background, with the box kept over it
    where the box is and nowhere else. The overlay travels through the offset, and every cell is
    the background or a body."""
    out = offset(generate(tmp_path), ["ambient"])
    labels, member, overlays = tags(out)
    assert overlays == ["box"]
    body, box, ambient = column(out, "body"), column(out, "box"), column(out, "ambient")
    assert (ambient == ~body).all()
    assert (ambient & box).any()
    # By centroid, clear of the box's outline by more than the envelope (eps_rel 1e-2): the band
    # right of the body, x in (1, 1.05), carries the box at y = 0.5 and not at y = 0.1.
    F = np.asarray(out["cells"]["triangle"]["connectivity"])
    x, y = np.asarray(out["V"])[F].mean(axis=1)[:, :2].T
    m = 0.05
    inside = (x > 0.5 + m) & (x < 1.5 - m) & (y > 0.25 + m) & (y < 0.75 - m)
    outside = (x < 0.5 - m) | (x > 1.5 + m) | (y < 0.25 - m) | (y > 0.75 + m)
    assert box[inside].all() and not box[outside].any()
    assert (inside & ambient & (x > 1) & (x < 1.05)).any()


BOX3_F = [(0, 3, 2), (0, 2, 1), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
          (3, 7, 6), (3, 6, 2), (0, 4, 7), (0, 7, 3), (1, 2, 6), (1, 6, 5)]


def box3(lo, hi):
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    V = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    return {"V": np.asarray(V, float), "cells": {"triangle": {"connectivity": np.asarray(BOX3_F, np.int64)}}}


def test_a_3d_offset_band_keeps_the_overlays_it_covers():
    """The 2D test above in 3D: a body cube and a box laid over half of it and half of the empty
    space beside it; the band around the body, written ["ambient"], keeps the box where the box is
    and nowhere else."""
    m = wm.simwild({"input": ["body", "box"], "input_names": ["body", "box"],
                    "input_type": ["volume", "volume"], "overlay_tags": ["box"],
                    "simplify": False, "eps_rel": 1e-2, "max_iterations": 2, "num_threads": 1},
                   {"body": box3((0, 0, 0), (1, 1, 1)),
                    "box": box3((0.5, 0.25, 0.25), (1.5, 0.75, 0.75))})[0]["mesh"]
    out = wm.topological_offset({"input": "m", "num_threads": 1, "optimize_offset": False,
                                 "offsets": [{"selection": "body", "output_tags": ["ambient"],
                                              "target_distance": 0.05}]}, {"m": m})[0]["mesh"]
    t = out["cells"]["tetrahedron"]["attributes"]["tags"]
    labels, member = list(t["labels"]), np.asarray(t["values"]) != 0
    assert t.get("overlays", []) == ["box"]
    body, box, ambient = (member[:, labels.index(n)] for n in ("body", "box", "ambient"))
    assert (ambient == ~body).all()
    T = np.asarray(out["cells"]["tetrahedron"]["connectivity"])
    x, y, z = np.asarray(out["V"])[T].mean(axis=1).T
    m_ = 0.05
    inside = (x > 0.5 + m_) & (x < 1.5 - m_) & (abs(y - 0.5) < 0.25 - m_) & (abs(z - 0.5) < 0.25 - m_)
    outside = (x < 0.5 - m_) | (x > 1.5 + m_) | (abs(y - 0.5) > 0.25 + m_) | (abs(z - 0.5) > 0.25 + m_)
    assert box[inside].all() and not box[outside].any()
    assert (inside & ambient & (x > 1) & (x < 1.05)).any()


@pytest.mark.parametrize("output_tags, message", [
    ([], "output_tags is empty"),
    (["ambient", "body"], "ambient beside a body tag"),
    (["box"], "name the overlay box"),
    (["ambient", "box"], "name the overlay box"),
])
def test_an_offset_names_its_band_in_full(tmp_path, output_tags, message):
    with pytest.raises(Exception, match=message):
        offset(generate(tmp_path), output_tags)


def test_an_offset_cannot_protect_the_background(tmp_path):
    """The band grows into the background, so protecting it is refused (as #1208)."""
    with pytest.raises(Exception, match="'ambient' cannot be protected"):
        offset(generate(tmp_path), ["band"], protected_tags="ambient")
