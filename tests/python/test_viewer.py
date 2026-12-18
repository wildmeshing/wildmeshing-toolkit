"""wildmeshing.viewer registers every layer of a chain without a window (polyscope's mock
backend): volume tags on tets and on a prism, surface, curve and vertex tags, and a labelled
envelope."""
import numpy as np
import pytest

polyscope = pytest.importorskip("polyscope")
from wildmeshing import viewer  # noqa: E402

# The unit cube in six tets around its diagonal, two regions; a prism beside it.
V = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0, 0, 1], [1, 0, 1], [0, 1, 1],
              [1, 1, 1], [2, 0, 0], [3, 0, 0], [2, 1, 0], [2, 0, 1], [3, 0, 1], [2, 1, 1]], float)
TETS = np.array([[0, 1, 3, 7], [0, 1, 7, 5], [0, 2, 7, 3], [0, 2, 6, 7], [0, 4, 5, 7],
                 [0, 4, 7, 6]], np.int64)


def tags(values, labels):
    return {"tags": {"values": np.asarray(values, np.uint8), "labels": labels}}


def stage():
    region = np.array([[1, 0], [1, 0], [1, 0], [0, 1], [0, 1], [0, 1]])
    mesh = {"V": V, "cells": {
        "tetrahedron": {"connectivity": TETS, "attributes": {
            **tags(region, ["a", "b"]), "quality": {"values": np.arange(6, dtype=float)}}},
        "prism": {"connectivity": np.array([[8, 9, 10, 11, 12, 13]], np.int64),
                  "attributes": tags([[1, 0]], ["a", "b"])},
        "triangle": {"connectivity": np.array([[0, 1, 7], [0, 3, 7]], np.int64),
                     "attributes": tags([[1], [1]], ["sheet"])},
        "edge": {"connectivity": np.array([[0, 7]], np.int64),
                 "attributes": tags([[1]], ["feature_0"])}}}
    envelope = {"V": V, "cells": {
        "triangle": {"connectivity": np.array([[0, 1, 7], [0, 3, 7]], np.int64),
                     "attributes": tags([[1, 0], [0, 1]], ["sheet", "a"])}}}
    return {"mesh": mesh, "envelope": envelope}


def test_view_registers_every_layer():
    viewer.view([("first", stage()), ("second", {"mesh": stage()["mesh"]})], screenshots="mock")
    for name in ["first volume a tets", "first volume a prisms", "first volume b tets",
                 "first surface sheet", "first curve feature_0",
                 "first surface sheet envelope triangles", "first volume a envelope triangles",
                 "second volume a tets"]:
        assert polyscope.has_surface_mesh(name) or polyscope.has_volume_mesh(name) \
            or polyscope.has_curve_network(name), name
    assert not polyscope.has_surface_mesh("second surface sheet envelope triangles")


def test_only_the_highest_group_shows_at_first():
    """A volume mesh shows its volume tags at first, the background aside, its surface, curve and
    vertex tags hidden (shown on demand); a surface, a curve or a point set shows itself."""
    polyscope.init("openGL_mock")
    mesh = stage()["mesh"]
    mesh["cells"]["point"] = {"connectivity": np.array([[2]], np.int64),
                              "attributes": tags([[1]], ["balls"])}
    items = viewer._stage_items(polyscope, "volume", {"mesh": mesh}, (np.zeros(3), 1.0), [])
    shown = {(group, label): item["show"] for group, labels in items.items()
             for label, item in labels.items()}
    assert shown == {("volume tags", "a"): True, ("volume tags", "b"): True,
                     ("surface tags", "sheet"): False, ("curve tags", "feature_0"): False,
                     ("vertex tags", "balls"): False}
    assert all(item["default"] == item["show"] for labels in items.values()
               for item in labels.values())  # what "reset" restores
    surface = {"V": V[:8], "cells": {"triangle": {"connectivity": np.array([[0, 1, 7]],
                                                                           np.int64)}}}
    curve = {"V": V[:8], "cells": {"edge": {"connectivity": np.array([[0, 7]], np.int64)}}}
    for name, own, group in (("surface", surface, "surface tags"), ("curve", curve, "curve tags"),
                             ("points", {"V": V[:5], "cells": {}}, "vertex tags")):
        items = viewer._stage_items(polyscope, name, {"mesh": own}, (np.zeros(3), 1.0), [])
        assert items[group][viewer.UNTAGGED]["show"], name


def test_vertex_tags_and_a_point_set_are_points():
    """A mesh's tagged points are its vertex tags; a mesh of vertices alone (an OBJ of "v" lines)
    has every vertex a point, untagged, coloured as its stage's name."""
    polyscope.init("openGL_mock")
    mesh = stage()["mesh"]
    mesh["cells"]["point"] = {"connectivity": np.array([[2], [9]], np.int64),
                              "attributes": tags([[1], [1]], ["balls"])}
    colour = viewer._ColourMap()
    items = viewer._stage_items(polyscope, "points", {"mesh": mesh}, (np.zeros(3), 1.0), [],
                                colour)
    assert len(items["vertex tags"]["balls"]["layers"]) == 1
    assert polyscope.has_point_cloud("points vertex balls")
    assert list(items["vertex tags"]["balls"]["used"]) == [2, 9]
    points = {"V": V[:5], "cells": {}}
    items = viewer._stage_items(polyscope, "centres", {"mesh": points}, (np.zeros(3), 1.0), [],
                                colour)
    (layer,) = items["vertex tags"][viewer.UNTAGGED]["layers"]
    assert polyscope.has_point_cloud("centres vertex (untagged)")
    assert np.allclose(layer.get_color(), colour("centres"))


def test_a_2d_mesh_lists_its_triangles_as_its_volume_and_ambient_has_its_own_colour():
    """A 2D mesh's triangles are its volume tags and it has no surface tags. Ambient is off-white
    in 2D and light grey in 3D, colours no label of the palette takes, whatever its order."""
    polyscope.init("openGL_mock")
    flat = {"V": np.array([[0.0, 0.0], [2.0, 0.0], [0.0, 1.0], [2.0, 1.0]]), "cells": {
        "triangle": {"connectivity": np.array([[0, 1, 2], [1, 3, 2]], np.int64),
                     "attributes": tags([[0, 1], [1, 0]], ["ambient", "a"])}}}
    colour = viewer._ColourMap()
    items = viewer._stage_items(polyscope, "flat2d", {"mesh": flat}, (np.zeros(3), 1.0), [],
                                colour)
    assert set(items["volume tags"]) == {"ambient", "a"} and not items["surface tags"]
    (ambient,) = items["volume tags"]["ambient"]["layers"]
    assert np.allclose(ambient.get_color(), viewer.AMBIENT_2D)
    assert items["volume tags"]["ambient"]["show"]  # the background starts shown in 2D
    mesh = stage()["mesh"]
    mesh["cells"]["tetrahedron"]["attributes"]["tags"] = {
        "values": np.array([[1, 0]] * 3 + [[0, 1]] * 3, np.uint8), "labels": ["ambient", "b"]}
    items = viewer._stage_items(polyscope, "cube3d", {"mesh": mesh}, (np.zeros(3), 1.0), [],
                                colour)
    (ambient,) = items["volume tags"]["ambient"]["layers"]
    assert np.allclose(ambient.get_color(), viewer.AMBIENT_3D)
    # The interior faces, which show through at transparency 0.5, too: not polyscope's default.
    assert np.allclose(ambient.get_interior_color(), viewer.AMBIENT_3D)
    assert not items["volume tags"]["ambient"]["show"]  # and hidden in 3D
    assert "ambient" not in colour.colours  # it takes no palette colour
    for ambient_colour in (viewer.AMBIENT_2D, viewer.AMBIENT_3D):
        assert all(not np.allclose(c, ambient_colour, atol=0.1) for c in viewer.PALETTE)


def test_labels_take_the_palette_in_order_and_an_input_matches_its_tag():
    """The first labels shown take the palette's first colours, each its own; an untagged input
    takes its name's, so the tag named after it, in a later stage, has the same colour."""
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    v = viewer.Viewer(polyscope, imgui)
    box = {"V": V[:8], "cells": {"triangle": {"connectivity": np.array([[0, 1, 3]], np.int64)}}}
    v.set_stage("box", {"mesh": box})
    v.set_stage("mesh", stage())
    assert [v.colour(label) for label in ("box", "a", "b")] == viewer.PALETTE[:3]
    (input_layer,) = v.stages[0]["items"]["surface tags"][viewer.UNTAGGED]["layers"]
    assert np.allclose(input_layer.get_color(), v.colour("box"))


def test_invert_turns_the_slice_plane_around_where_it_is(monkeypatch):
    """"invert" beside "slice" turns the plane's normal around and keeps its centre; twice, it is
    as it was. Off, the plane is turned around all the same, though polyscope reports no pose for
    a disabled plane."""
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    v = viewer.Viewer(polyscope, imgui)
    v.set_stage("mesh", stage())
    v.gizmos["slice"] = True
    v.apply()
    v.plane.set_pose((0.25, 0.5, 0.0), (0.0, 1.0, 0.0))
    button, clicks = imgui.SmallButton, []

    def click(label):  # "invert", once
        if label == "invert##slice" and not clicks:
            clicks.append(label)
            return True
        return button(label)
    monkeypatch.setattr(imgui, "SmallButton", click)
    polyscope.set_user_callback(v.panel)
    polyscope.show(1)
    assert clicks == ["invert##slice"]
    np.testing.assert_allclose(v.plane.get_normal(), (0.0, -1.0, 0.0), atol=1e-12)
    np.testing.assert_allclose(v.plane.get_center(), (0.25, 0.5, 0.0), atol=1e-12)
    v.invert_slice()
    np.testing.assert_allclose(v.plane.get_normal(), (0.0, 1.0, 0.0), atol=1e-12)
    np.testing.assert_allclose(v.plane.get_center(), (0.25, 0.5, 0.0), atol=1e-12)
    v.gizmos["slice"] = False
    v.apply()
    v.invert_slice()
    assert not v.plane.get_enabled()
    v.gizmos["slice"] = True
    v.apply()
    np.testing.assert_allclose(v.plane.get_normal(), (0.0, -1.0, 0.0), atol=1e-12)
    np.testing.assert_allclose(v.plane.get_center(), (0.25, 0.5, 0.0), atol=1e-12)
    polyscope.clear_user_callback()


def test_the_stages_are_listed_in_the_pipeline_order():
    """A stage added between two others is set after them, and listed between them, as its
    number says; the unnumbered ones (the GUI's inputs) come first."""
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    order = ["A", "B"]
    v = viewer.Viewer(polyscope, imgui,
                      number=lambda name: order.index(name) + 1 if name in order else None)
    for name in ["A", "B", "input"]:
        v.set_stage(name, {"mesh": stage()["mesh"]})
    order.insert(1, "C")
    v.set_stage("C", {"mesh": stage()["mesh"]})
    assert [s["name"] for s in v.stages] == ["input", "A", "C", "B"]
    order[:] = ["C", "A", "B"]  # C moved up: the next frame lists it first
    polyscope.set_user_callback(v.panel)
    polyscope.show(1)
    polyscope.clear_user_callback()
    assert [s["name"] for s in v.stages] == ["input", "C", "A", "B"]


def test_attributes_are_listed_once_per_column_with_their_range():
    mesh = stage()["mesh"]
    mesh["vertex_attributes"] = {"distance": {"values": np.r_[np.nan, np.arange(13.0)]},
                                 "unset": {"values": np.full((14, 1), np.nan)}}
    mesh["cells"]["triangle"]["attributes"]["uv"] = {"values": np.arange(4.0).reshape(2, 2)}
    found = {a["label"]: a for a in viewer._attributes(mesh)}
    assert set(found) == {"vertex distance", "vertex unset", "tetrahedron quality",
                          "triangle uv[0]", "triangle uv[1]"}  # the tags are not attributes
    assert found["vertex distance"]["range"] == (0.0, 12.0)
    assert "1 of 14 not finite" in found["vertex distance"]["text"]
    assert found["vertex unset"]["range"] is None  # nothing to colour by
    assert list(found["triangle uv[1]"]["values"]) == [1.0, 3.0]


def test_colour_by_puts_one_quantity_on_the_layers_it_lives_on():
    polyscope.init("openGL_mock")
    mesh = stage()["mesh"]
    mesh["vertex_attributes"] = {"distance": {"values": np.arange(14.0)}}
    targets = []
    viewer._stage_items(polyscope, "colour", {"mesh": mesh}, (np.zeros(3), 1.0), targets)
    found = {a["label"]: a for a in viewer._attributes(mesh)}
    viewer._colour_by(targets, found["vertex distance"])
    assert all(t["quantity"] == "vertex distance" for t in targets)  # tets, prism, sheet, curve
    viewer._colour_by(targets, found["tetrahedron quality"])
    assert {t["kind"] for t in targets if t.get("quantity")} == {"tetrahedron"}
    for t in targets:  # the earlier quantity is gone from polyscope too
        with pytest.raises(Exception):
            t["structure"].remove_quantity("vertex distance", error_if_absent=True)
    viewer._colour_by(targets, None)
    assert not any(t.get("quantity") for t in targets)


def test_offset_correspondence_joins_each_front_vertex_to_its_input_vertex():
    mesh = {"V": V[:4], "cells": {}, "vertex_attributes": {
        "vid": {"values": np.array([[10], [11], [12], [13]])},
        "corr_input_vid": {"values": np.array([[-1], [10], [-1], [12]])}}}
    (d,) = viewer._offset_correspondence(mesh)["directions"]
    assert np.array_equal(d["A"], V[[1, 3]]) and np.array_equal(d["B"], V[[0, 2]])


def test_history_correspondence_maps_both_ways():
    wm = pytest.importorskip("wildmeshing")
    F = np.array([(1, 4, 3), (1, 3, 2), (5, 6, 7), (5, 7, 8), (1, 2, 6), (1, 6, 5), (4, 8, 7),
                  (4, 7, 3), (1, 5, 8), (1, 8, 4), (2, 3, 7), (2, 7, 6)], np.int64) - 1
    box = {"V": V[:8], "cells": {"triangle": {"connectivity": F}}}
    outputs, report = wm.isotropic_remeshing({"input": "box", "eps_rel": 1e-2, "length_rel": 0.2,
                                              "max_iterations": 2, "history_output": "history"},
                                             {"box": box})
    built = viewer._history_correspondence(box, outputs["mesh"], report["history"])
    to_out, to_in = built["directions"]
    assert len(to_out["A"]) == 8 and len(to_in["A"]) == len(outputs["mesh"]["V"])
    assert not np.isnan(to_out["B"]).any() and not np.isnan(to_in["B"]).any()
    assert built["warnings"] == "map warnings: none"
    polyscope.init("openGL_mock")
    viewer._correspondence_layers(polyscope, "box", built, (np.zeros(3), 1.0))
    assert polyscope.has_curve_network("box input -> output")
    assert polyscope.has_point_cloud("box output -> input images")
    with pytest.raises(ValueError):  # not the surface the history starts from
        viewer._history_correspondence(outputs["mesh"], outputs["mesh"], report["history"])


def test_a_2d_chain_is_seen_from_above_and_a_3d_one_from_the_side():
    """A chain whose vertices all lie at one z (a 2D one) is shown as image-simulation's
    scene_setup shows it: orthographic, panned and zoomed in its plane, x right and y up -- the
    first stage the pipeline GUI shows sets it, as view() does. A 3D chain keeps z up."""
    imgui = pytest.importorskip("polyscope.imgui")
    flat = {"mesh": {"V": np.array([[0.0, 0.0], [2.0, 0.0], [0.0, 1.0]]), "cells": {
        "triangle": {"connectivity": np.array([[0, 1, 2]], np.int64),
                     "attributes": tags([[1]], ["a"])}}}}

    def seen_from_above():
        camera = polyscope.get_view_camera_parameters()
        return (polyscope.get_navigation_style() == "planar"
                and polyscope.get_view_projection_mode() == "orthographic"
                and np.allclose(camera.get_look_dir(), [0, 0, -1])
                and np.allclose(camera.get_up_dir(), [0, 1, 0])
                and np.allclose(camera.get_right_dir(), [1, 0, 0]))

    viewer.start(polyscope, "mock")
    viewer.Viewer(polyscope, imgui).set_stage("plane", flat)  # the GUI's first stage
    assert seen_from_above()
    viewer.view([("cube", stage())], screenshots="mock")
    assert polyscope.get_up_dir() == "z_up" and polyscope.get_navigation_style() == "free"
    assert polyscope.get_view_projection_mode() == "perspective"
    viewer.view([("plane", flat)], screenshots="mock")
    assert seen_from_above()


def test_a_simulation_plays_its_frames():
    """A mesh with vertex attributes displacement_<step> has frames, not attributes to colour by:
    a frame moves every layer to the rest positions plus that frame's displacements; playing, each
    frame drawn shows the frame the clock has reached at the speed set, back to the first after
    the last."""
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    mesh = stage()["mesh"]
    U = [np.zeros((14, 3)), np.tile([0.0, 0.0, 0.5], (14, 1)), np.tile([1.0, 0.0, 0.0], (14, 1))]
    mesh["vertex_attributes"] = {f"displacement_{2 * k}": u for k, u in enumerate(U)}
    v = viewer.Viewer(polyscope, imgui)
    v.set_stage("sim", {"mesh": mesh}, {"time": [0.0, 0.02, 0.04]})
    s = v.stages[0]
    assert s["frames"]["steps"] == [0, 2, 4]
    assert [a["label"] for a in s["attributes"]] == ["tetrahedron quality"]  # no frame
    moved = []
    for item in v._items(s):
        for layer in item["layers"]:
            update = next(getattr(layer, u) for u in ("update_vertex_positions",
                                                      "update_node_positions",
                                                      "update_point_positions")
                          if hasattr(layer, u))

            def spy(P, update=update, layer=layer):
                moved.append((layer, np.array(P)))
                update(P)
            for u in ("update_vertex_positions", "update_node_positions",
                      "update_point_positions"):
                if hasattr(layer, u):
                    setattr(layer, u, spy)
    v._frame(s, 0)
    rest = dict((id(layer), P) for layer, P in moved)
    moved.clear()
    v._frame(s, 1)
    k = v.transform[1]
    assert len(moved) == len(rest) >= 6  # tets, prism faces, sheet, curve and its ends
    for layer, P in moved:
        np.testing.assert_allclose(P - rest[id(layer)], np.tile([0, 0, 0.5 * k], (len(P), 1)))
    t = [0.0]
    v.clock = lambda: t[0]
    assert v.speed == 1  # real time
    v.play(s)  # from frame 1, at time 0.02
    polyscope.set_user_callback(v.panel)
    t[0] = 0.025  # time 0.045: frame 2 (0.04)
    polyscope.show(1)
    assert s["frames"]["frame"] == 2
    t[0] = 0.045  # time 0.065: past the last frame's interval, back to the first
    polyscope.show(1)
    assert s["frames"]["frame"] == 0
    polyscope.clear_user_callback()


def test_the_playback_line_plays_pauses_and_sets_the_speed(monkeypatch):
    """"play" turns into "pause"; the speed is a factor of the simulation's time, "<<" and ">>"
    halve and double it, and one typed in its box is kept within SPEEDS; at each change a playing
    stage goes on from the time it has reached."""
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    monkeypatch.setattr(viewer, "OPEN_ALL", True)
    mesh = stage()["mesh"]
    mesh["vertex_attributes"] = {f"displacement_{k}": np.zeros((14, 3)) for k in range(5)}
    v = viewer.Viewer(polyscope, imgui)
    v.set_stage("sim", {"mesh": mesh}, {"time": [0.0, 0.1, 0.2, 0.3, 0.4]})
    frames = v.stages[0]["frames"]
    t = [0.0]
    v.clock = lambda: t[0]
    press, typed, drawn = [], {}, []
    button, field = imgui.Button, imgui.InputDouble

    def click(label, *args):
        drawn.append(label)
        if label in press:
            press.remove(label)
            return True
        return button(label, *args)

    def type_in(label, value, *args, **kwargs):
        if label in typed:
            return True, typed.pop(label)
        return field(label, value, *args, **kwargs)
    monkeypatch.setattr(imgui, "Button", click)
    monkeypatch.setattr(imgui, "InputDouble", type_in)
    polyscope.set_user_callback(v.panel)

    press.append("play##playsim")
    polyscope.show(1)
    assert frames["playing"] and v.speed == viewer.SPEED == 1
    t[0] = 0.25  # at 1x, time 0.25: frame 2
    drawn.clear()
    polyscope.show(1)
    assert frames["frame"] == 2 and "pause##playsim" in drawn
    press.append(">>##fastersim")
    polyscope.show(1)
    assert v.speed == 2
    t[0] += 0.04  # at 2x from time 0.25: time 0.33, frame 3
    polyscope.show(1)
    assert frames["frame"] == 3
    press.append("<<##slowersim")
    polyscope.show(1)
    assert v.speed == 1
    for value, kept in [(5000.0, viewer.SPEEDS[1]), (0.0, viewer.SPEEDS[0]), (12.0, 12.0)]:
        typed["##speedsim"] = value
        polyscope.show(1)
        assert v.speed == kept
    press.append("pause##playsim")
    polyscope.show(1)
    shown = frames["frame"]
    t[0] += 10.0
    polyscope.show(1)
    assert not frames["playing"] and frames["frame"] == shown
    polyscope.clear_user_callback()


def test_frames_without_times_play_at_the_frame_rate():
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    mesh = stage()["mesh"]
    mesh["vertex_attributes"] = {f"displacement_{k}": np.zeros((14, 3)) for k in range(5)}
    v = viewer.Viewer(polyscope, imgui)
    v.set_stage("sim", {"mesh": mesh})  # no report: no times
    frames = v.stages[0]["frames"]
    t = [0.0]
    v.clock = lambda: t[0]
    v.play(v.stages[0])
    polyscope.set_user_callback(v.panel)
    t[0] = 2.5 / viewer.FRAME_RATE  # 2.5 frames at 1x
    polyscope.show(1)
    assert frames["frame"] == 2
    polyscope.clear_user_callback()


def test_a_running_simulation_gains_its_frames_and_its_result_keeps_the_frame_shown():
    """add_frame() puts each frame on the slider as it is solved, drawing the newest while the
    slider is on the last one, not once it is moved; the result, set in place of the frames so
    far, shows the frame they showed."""
    imgui = pytest.importorskip("polyscope.imgui")
    polyscope.init("openGL_mock")
    mesh = stage()["mesh"]
    v = viewer.Viewer(polyscope, imgui)
    v.set_stage("sim", {"mesh": mesh}, {})  # at rest, no frames yet
    s = v.stages[0]
    assert s["frames"] is None
    U = [np.tile([0.0, 0.0, 0.1 * k], (14, 1)) for k in range(4)]
    for k in range(3):
        v.add_frame("sim", 2 * k, 0.01 * k, U[k])
        assert s["frames"]["frame"] == k  # following the newest
    assert s["frames"]["steps"] == [0, 2, 4] and s["frames"]["time"] == [0.0, 0.01, 0.02]
    v._frame(s, 1)  # moved
    v.add_frame("sim", 6, 0.03, U[3])
    assert s["frames"]["frame"] == 1 and len(s["frames"]["steps"]) == 4
    done = dict(mesh, vertex_attributes={f"displacement_{2 * k}": u for k, u in enumerate(U)})
    v.set_stage("sim", {"mesh": done}, {"time": [0.0, 0.01, 0.02, 0.03]})
    assert v.stages[0]["frames"]["frame"] == 1 and v.stages[0]["frames"]["steps"] == [0, 2, 4, 6]
    polyscope.set_user_callback(v.panel)
    polyscope.show(1)  # the slider drawn
    polyscope.clear_user_callback()
