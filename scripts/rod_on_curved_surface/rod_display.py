"""Material identity is separate from the success of local prism reconstruction."""

import copy
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


def annotate(mesh, rod_ids, joint_ids):
    result = copy.deepcopy(mesh)
    for kind, block in result["cells"].items():
        r = np.asarray(rod_ids[kind], np.int64).reshape(-1)
        j = np.asarray(joint_ids[kind], np.int64).reshape(-1)
        if len(r) != len(block["connectivity"]) or len(j) != len(r):
            raise ValueError("cell identity length mismatch")
        if np.any((j > 0) & (r == 0)):
            raise ValueError("a rod joint must retain its rod identity")
        a = block.setdefault("attributes", {})
        region = np.asarray(a.get("region", dict(values=np.full(len(r), 2)))["values"]).reshape(-1)
        bg = region == 3
        r = np.where(bg, 0, r)
        j = np.where(bg, 0, j)
        component = np.where(bg, 0, np.where(j > 0, 3, np.where(r > 0, 2, 1))).astype(np.int64)
        for name, v in [
            ("rod_id", r),
            ("joint_id", j),
            ("rod", r > 0),
            ("joint", j > 0),
            ("shell", (r == 0) & ~bg),
            ("component", component),
        ]:
            a[name] = dict(values=np.asarray(v, np.int64))
        a["tags"] = dict(
            values=np.column_stack([bg, (r == 0) & ~bg, r > 0, j > 0]).astype(np.uint8),
            labels=["ambient", "shell", "rod", "joint"],
        )
    return result


def without_background(mesh):
    result = copy.deepcopy(mesh)
    result["cells"] = {}
    for kind, block in mesh["cells"].items():
        region = np.asarray(block["attributes"]["region"]["values"]).reshape(-1)
        keep = region != 3
        if not keep.any():
            continue
        b = copy.deepcopy(block)
        b["connectivity"] = np.asarray(b["connectivity"])[keep]
        for a in b["attributes"].values():
            a["values"] = np.asarray(a["values"])[keep]
        result["cells"][kind] = b
    return compact_view(result)


def compact_view(mesh):
    result = copy.deepcopy(mesh)
    used = np.unique(
        np.concatenate([b["connectivity"].reshape(-1) for b in result["cells"].values()])
    )
    remap = np.full(len(mesh["V"]), -1, np.int64)
    remap[used] = np.arange(len(used))
    result["V"] = np.asarray(mesh["V"])[used]
    for b in result["cells"].values():
        b["connectivity"] = remap[b["connectivity"]]
    for a in result.get("vertex_attributes", {}).values():
        a["values"] = np.asarray(a["values"])[used]
    return result


VTK_CELL_TYPES = {
    "point": 1,
    "edge": 3,
    "triangle": 5,
    "quad": 9,
    "tetrahedron": 10,
    "hexahedron": 12,
    "prism": 13,
    "pyramid": 14,
}


def with_cell_types(mesh):
    result = copy.deepcopy(mesh)
    for kind, block in result["cells"].items():
        attributes = block.setdefault("attributes", {})
        count = len(block["connectivity"])
        attributes["cell_type"] = dict(values=np.full(count, VTK_CELL_TYPES[kind], np.int64))
        region = np.asarray(
            attributes.get("region", dict(values=np.zeros(count, np.int64)))["values"]
        ).reshape(-1)
        attributes["bg"] = dict(values=(region == 3).astype(np.int64))
    return result


def write_view(prefix, mesh, scalars="rod_id"):
    import wildmeshing as wm

    mesh = with_cell_types(mesh)
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    wm.write_mesh(str(prefix.with_suffix(".msh")), mesh)
    vtu = copy.deepcopy(mesh)
    for b in vtu["cells"].values():
        b["attributes"].pop("tags", None)
    if "prism" in vtu["cells"]:
        vtu["cells"]["prism"]["connectivity"] = np.asarray(vtu["cells"]["prism"]["connectivity"])[
            :, [0, 2, 1, 3, 5, 4]
        ]
    filename = prefix.with_suffix(".vtu")
    wm.write_mesh(str(filename), vtu)
    tree = ET.parse(filename)
    for data in tree.findall(".//CellData"):
        data.set("Scalars", scalars)
    tree.write(filename, encoding="utf-8", xml_declaration=True)
