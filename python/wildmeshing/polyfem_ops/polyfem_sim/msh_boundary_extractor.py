import gmsh

from ..mesh_core import assign_selection_ids, parse_expression
import numpy as np
import json
import os
import sys
import argparse
from collections import defaultdict
from itertools import combinations


def analyze_mesh(input_path: str) -> None:
    """Print a summary of a .msh (entities, physical groups, elements, views)
    to stdout."""
    gmsh.initialize()
    gmsh.open(input_path)

    print("\n" + "=" * 60)
    print(f"MESH ANALYSIS: {input_path}")
    print("=" * 60)

    entities = gmsh.model.getEntities()
    dims = {}
    for dim, tag in entities:
        dims.setdefault(dim, []).append(tag)

    dim_names = {0: "Points", 1: "Curves", 2: "Surfaces", 3: "Volumes"}
    print(f"\nEntities: {len(entities)}")
    for dim in sorted(dims.keys()):
        print(f"  {dim_names.get(dim, f'Dim {dim}')}: {len(dims[dim])}")

    physical_groups = gmsh.model.getPhysicalGroups()
    print(f"\nPhysical Groups: {len(physical_groups)}")
    for dim, ptag in physical_groups:
        name = gmsh.model.getPhysicalName(dim, ptag)
        ents = gmsh.model.getEntitiesForPhysicalGroup(dim, ptag)
        print(f"  '{name}' (phys_tag={ptag}, dim={dim}): {len(ents)} entities")

    print(f"\nMesh:")
    print(f"  Nodes: {len(gmsh.model.mesh.getNodes()[0])}")
    total = 0
    for etype in gmsh.model.mesh.getElementTypes():
        ename = gmsh.model.mesh.getElementProperties(etype)[0]
        n = len(gmsh.model.mesh.getElementsByType(etype)[0])
        total += n
        print(f"  {ename}: {n}")
    print(f"  Total: {total}")

    views = gmsh.view.getTags()
    print(f"\nViews: {len(views)}")
    for vt in views:
        vname = gmsh.option.getString(f'View[{gmsh.view.getIndex(vt)}].Name')
        print(f"  View {vt}: {vname}")

    print("=" * 60 + "\n")
    gmsh.finalize()


def _sel_desc(sel: dict) -> str:
    """id_map / log rendering of a selection: region='...' [filter='...']."""
    desc = f"region='{sel['region']}'"
    if sel.get("filter") is not None:
        desc += f" filter='{sel['filter']}'"
    return desc


def simulation_mesh(mesh: dict, bodies: list, selections: list, verbose: bool = True) -> dict:
    """The simulation mesh of a tagged mesh dictionary (wm.read_mesh, wm.load):
    the cells of `bodies`, their vertices renumbered in order, and the faces
    (2D: edges) of each selection as a tag named _sel_desc(selection).

    Faces are selected as extract_boundary_selection_from_groups selects them:
    interior faces whose inside cell satisfies `region`, whose outside cell
    does not and, when a filter is given, satisfies `filter`. wm.write_mesh
    writes every tag as a physical group, which PolyFEM reads as body ids
    (cells) and boundary ids (faces); polyfem_sim finds both by name, so no
    selection file or id map is needed. A selection takes no "id": the
    writer numbers the groups. verbose: print each selection's and the
    bodies' counts.
    """
    if "tetrahedron" in mesh["cells"]:
        cell, face_cell, k = "tetrahedron", "triangle", 3
    elif "triangle" in mesh["cells"]:
        cell, face_cell, k = "triangle", "edge", 2
    else:
        raise ValueError("simulation_mesh: the mesh has no tetrahedra or triangles")
    block = mesh["cells"][cell]
    C = np.asarray(block["connectivity"], dtype=np.int64)
    labels = list(block["attributes"]["tags"]["labels"])
    M = np.asarray(block["attributes"]["tags"]["values"]) != 0

    if any(isinstance(s, dict) and "id" in s for s in selections):
        raise ValueError("simulation_mesh: a selection takes no 'id'; the mesh's "
                         "physical groups number the selections")
    selections, _ = assign_selection_ids(selections)
    names = set(bodies)
    for sel in selections:
        sel["_region"], region_names = parse_expression(sel["region"])
        sel["_filter"], filter_names = (parse_expression(sel["filter"])
                                        if sel["filter"] is not None else (None, set()))
        names |= region_names | filter_names
    unknown = sorted(names - set(labels))
    if unknown:
        raise ValueError(f"simulation_mesh: {unknown} are not tags of the mesh; tags: {labels}")

    body_cols = [labels.index(b) for b in bodies]
    in_bodies = M[:, body_cols].sum(axis=1)
    if (in_bodies > 1).any():
        raise ValueError(f"simulation_mesh: {int((in_bodies > 1).sum())} cells are in two bodies")
    keep = in_bodies == 1
    used = np.unique(C[keep])
    new_id = np.full(len(mesh["V"]), -1, dtype=np.int64)
    new_id[used] = np.arange(len(used))

    # Every face of every cell, in the extractor's vertex order; an interior
    # face is a sorted vertex set that two cells have.
    local = list(combinations(range(C.shape[1]), k))
    F = C[:, local].reshape(-1, k)
    owner = np.repeat(np.arange(len(C)), len(local))
    _, inv, count = np.unique(np.sort(F, axis=1), axis=0,
                              return_inverse=True, return_counts=True)
    order = np.argsort(inv.reshape(-1), kind="stable")
    start = np.cumsum(count) - count
    interior = np.flatnonzero(count == 2)
    a, b = owner[order[start[interior]]], owner[order[start[interior] + 1]]
    rep = F[order[start[interior]]]
    whole = (new_id[rep] >= 0).all(axis=1)

    # The predicates once per distinct tag set; a mesh has few.
    sets, cell_set = np.unique(M, axis=0, return_inverse=True)
    cell_set = cell_set.reshape(-1)
    set_names = [{labels[j] for j in np.flatnonzero(row)} for row in sets]
    member = np.zeros((len(interior), len(selections)), dtype=np.uint8)
    for i, sel in enumerate(selections):
        r = np.array([sel["_region"](n) for n in set_names])[cell_set]
        f = (np.ones(len(C), dtype=bool) if sel["_filter"] is None
             else np.array([sel["_filter"](n) for n in set_names])[cell_set])
        member[:, i] = ((r[a] & ~r[b] & f[b]) | (r[b] & ~r[a] & f[a])) & whole
        if verbose:
            print(f"  Selection ({_sel_desc(sel)}): {int(member[:, i].sum())} "
                  f"{'facets' if k == 3 else 'edges'}")
    faces = member.any(axis=1)

    if verbose:
        print(f"  Bodies {list(bodies)}: {int(keep.sum())} of {len(C)} cells, "
              f"{len(used)} of {len(mesh['V'])} vertices")
    cells = {cell: {"connectivity": new_id[C[keep]],
                    "attributes": {"tags": {"values": M[keep][:, body_cols].astype(np.uint8),
                                            "labels": list(bodies)}}}}
    if selections:
        cells[face_cell] = {"connectivity": new_id[rep[faces]],
                            "attributes": {"tags": {"values": member[faces],
                                                    "labels": [_sel_desc(s) for s in selections]}}}
    return {"V": np.asarray(mesh["V"])[used], "vertex_attributes": {}, "cells": cells}


def obstacle_surfaces(mesh: dict, bodies: list, obstacles: list) -> tuple:
    """The contact surfaces of `obstacles`, tags of a tagged mesh dictionary held
    fixed while the cells of `bodies` are simulated, and the bodies' faces (2D:
    edges) glued to them.

    An obstacle's contact surface is the boundary of all the obstacles' cells
    where it lies on that obstacle's cells (a face two obstacles share is left
    out: PolyFEM's obstacles do not collide with each other), less every face
    with a vertex that a body's cell has too: there the body would start at
    contact distance 0, which contact cannot start from. A vertex a body shares
    with an obstacle must be on a face they share, a glued face; a body that
    touches an obstacle at a vertex or (3D) an edge alone is refused.

    Returns (surfaces, glued). surfaces: {obstacle: {"vertices": (n, dim),
    "edges" (2D) or "faces" (3D): (m, dim) rows of vertex indices}}, PolyFEM's
    surface mesh group, in `obstacles`' order; an obstacle with no face left is
    not in it. glued: [(body, obstacle, number of faces they share)] for each
    pair that shares faces, the faces selection {"region": body, "filter":
    obstacle} names.
    """
    if "tetrahedron" in mesh["cells"]:
        cell, k = "tetrahedron", 3
    elif "triangle" in mesh["cells"]:
        cell, k = "triangle", 2
    else:
        raise ValueError("obstacle_surfaces: the mesh has no tetrahedra or triangles")
    block = mesh["cells"][cell]
    C = np.asarray(block["connectivity"], dtype=np.int64)
    labels = list(block["attributes"]["tags"]["labels"])
    M = np.asarray(block["attributes"]["tags"]["values"]) != 0
    V = np.asarray(mesh["V"], dtype=float)

    both = sorted(set(bodies) & set(obstacles))
    if both:
        raise ValueError(f"obstacle_surfaces: {both} are both bodies and obstacles")
    unknown = sorted((set(bodies) | set(obstacles)) - set(labels))
    if unknown:
        raise ValueError(f"obstacle_surfaces: {unknown} are not tags of the mesh; tags: {labels}")
    B = M[:, [labels.index(b) for b in bodies]]
    O = M[:, [labels.index(o) for o in obstacles]]
    in_body, in_obstacles = B.any(axis=1), O.sum(axis=1)
    if (in_obstacles > 1).any():
        raise ValueError(f"obstacle_surfaces: {int((in_obstacles > 1).sum())} cells are in two "
                         "obstacles")
    if (in_body & (in_obstacles > 0)).any():
        raise ValueError(f"obstacle_surfaces: {int((in_body & (in_obstacles > 0)).sum())} cells "
                         "are in a body and an obstacle")
    body_of = np.where(in_body, B.argmax(axis=1), -1)
    obstacle_of = np.where(in_obstacles > 0, O.argmax(axis=1), -1)

    # Every face once, with the cell it was found in first (a) and the other one (b, -1 on the
    # mesh's boundary), in the extractor's vertex order.
    local = list(combinations(range(C.shape[1]), k))
    F = C[:, local].reshape(-1, k)
    owner = np.repeat(np.arange(len(C)), len(local))
    _, inv, count = np.unique(np.sort(F, axis=1), axis=0,
                              return_inverse=True, return_counts=True)
    order = np.argsort(inv.reshape(-1), kind="stable")
    start = np.cumsum(count) - count
    a = owner[order[start]]
    b = np.where(count == 2, owner[order[np.minimum(start + 1, len(order) - 1)]], -1)
    rep = F[order[start]]
    oa = obstacle_of[a]
    ob = np.where(b >= 0, obstacle_of[np.maximum(b, 0)], -1)
    ba = body_of[a]
    bb = np.where(b >= 0, body_of[np.maximum(b, 0)], -1)

    # Glued: a body's cell on one side, an obstacle's on the other.
    glued_ab, glued_ba = (ba >= 0) & (ob >= 0), (bb >= 0) & (oa >= 0)
    glued_body = np.where(glued_ab, ba, bb)[glued_ab | glued_ba]
    glued_obstacle = np.where(glued_ab, ob, oa)[glued_ab | glued_ba]
    shared = np.intersect1d(np.unique(C[in_body]), np.unique(C[in_obstacles > 0]))
    loose = np.setdiff1d(shared, np.unique(rep[glued_ab | glued_ba]))
    if loose.size:
        v = loose[0]
        tags = sorted({labels[j] for c in np.flatnonzero((C == v).any(axis=1))
                       for j in np.flatnonzero(M[c]) if labels[j] in set(bodies) | set(obstacles)})
        raise ValueError(
            f"obstacle_surfaces: {loose.size} vertices of a body touch an obstacle without a "
            f"face (2D: edge) they share, e.g. vertex {int(v)} at {V[v].tolist()} ({tags}): "
            "contact cannot start at distance 0; separate them, or simulate the obstacle")

    # The obstacles' boundary, on the obstacle whose cell it is on, less the faces at a body.
    boundary = (oa >= 0) != (ob >= 0)
    at_body = np.isin(rep, shared).any(axis=1)
    on = np.maximum(oa, ob)
    surfaces = {}
    for j, name in enumerate(obstacles):
        faces = rep[boundary & ~at_body & (on == j)]
        if not len(faces):
            continue
        used = np.unique(faces)
        new_id = np.full(len(V), -1, dtype=np.int64)
        new_id[used] = np.arange(len(used))
        surfaces[name] = {"vertices": V[used][:, :k],
                          ("faces" if k == 3 else "edges"): new_id[faces]}
    glued = []
    for bi, j in sorted(set(zip(glued_body.tolist(), glued_obstacle.tolist()))):
        n = int(((glued_body == bi) & (glued_obstacle == j)).sum())
        glued.append((bodies[bi], obstacles[j], n))
    return surfaces, glued


def extract_boundary_selection_from_groups(
        input_path: str,
        boundary_output: str,
        selections: list,
        is_2d: bool = False,
        output_mesh: str = None,
        output_groups: list = None,
        skip_tags: list = None) -> None:
    """Extract interface boundary selections from a physical-groups .msh.

    Each selection is {"region": expr, "filter": expr?, "id": int} (see
    mesh_core: the boundary of `region`, kept where the outside cell
    satisfies `filter`; a bare region string is not allowed here because the
    BC surface id must be explicit). Interior faces only. A face between
    adjacent cells is selected iff the inside satisfies `region`, the
    outside does not, and (when given) the outside satisfies `filter`.
    Cells sharing a
    node-set across groups (WMTK's write_msh_groups duplicate-tet pattern) are
    merged into one logical tet carrying the union of their tags, so interface
    faces aren't dropped as non-manifold.

    Writes one face per line to boundary_output — "{id} v1 v2 v3" (2D edges:
    "{id} v1 v2"), 0-indexed node IDs — plus an *_id_map.txt alongside. If
    output_mesh is given (requires output_groups: [{"group": str, "id": int}]),
    also writes a stripped mesh with consecutively renumbered nodes that the
    boundary node IDs are consistent with. Groups in skip_tags (default
    ["ambient"]) are dropped unless a selection or output_group needs them.
    """
    if not selections:
        print("Warning: no selections specified, nothing to do.")
        return
    if output_mesh and not output_groups:
        raise ValueError("output_groups is required when output_mesh is specified")

    # Normalize {"region", "filter", "id"} specs (ids required for BCs) and
    # pre-compile the expressions.
    selections, _ = assign_selection_ids(selections, require_ids=True)
    for sel in selections:
        sel["_region"], region_names = parse_expression(sel["region"])
        if sel["filter"] is not None:
            sel["_filter"], filter_names = parse_expression(sel["filter"])
        else:
            sel["_filter"], filter_names = None, set()
        sel["_names"] = region_names | filter_names

    skip_tags = set(skip_tags) if skip_tags else {"ambient"}

    mesh_dim = 2 if is_2d else 3
    target_elem_name = "Triangle" if is_2d else "Tetra"
    nodes_per_face = 2 if is_2d else 3
    boundary_type = "edges" if is_2d else "facets"

    # Group names we must load. Unfiltered or negated selections can touch
    # any group's cells on the outside, so load everything in those cases;
    # otherwise the named groups suffice (skip_tags may drop the rest).
    load_all = any(sel["_filter"] is None
                   or "!" in sel["region"] + (sel["filter"] or "")
                   for sel in selections)
    needed_groups = set(n for sel in selections for n in sel["_names"])
    if output_groups:
        needed_groups |= {og["group"] for og in output_groups}

    # ------------------------------------------------------------------ #
    # 1. Load mesh from gmsh
    # ------------------------------------------------------------------ #
    gmsh.initialize()
    gmsh.open(input_path)

    physical_groups = gmsh.model.getPhysicalGroups(mesh_dim)
    name_to_entities = {}
    for dim, ptag in physical_groups:
        name = gmsh.model.getPhysicalName(dim, ptag)
        name_to_entities[name] = list(gmsh.model.getEntitiesForPhysicalGroup(dim, ptag))

    if load_all:
        needed_groups |= set(name_to_entities)
    unused_skipped = [n for n in name_to_entities if n in skip_tags and n not in needed_groups]
    if unused_skipped:
        print(f"  Skipping unused groups: {unused_skipped}")
    print(f"  Loading groups: {sorted(needed_groups & set(name_to_entities))}")

    # Find volume element type
    elem_type = None
    for etype in gmsh.model.mesh.getElementTypes():
        if target_elem_name in gmsh.model.mesh.getElementProperties(etype)[0]:
            elem_type = etype
            break
    if elem_type is None:
        print(f"Error: no {target_elem_name} elements found")
        gmsh.finalize()
        return
    nodes_per_elem = gmsh.model.mesh.getElementProperties(elem_type)[3]

    # Load all node coords
    node_tags_all, coords_flat, _ = gmsh.model.mesh.getNodes()
    all_coords = np.array(coords_flat, dtype=float).reshape(-1, 3)
    orig_node_id_to_row = {int(t): i for i, t in enumerate(node_tags_all)}

    # Load elements per group, build tet_tag → tag_set and tet_tag → nodes
    tet_to_tags = defaultdict(set)   # elem_tag → set of group names
    tet_to_nodes = {}                # elem_tag → array of orig node tags
    group_to_etags = {}              # group name → elem_tag array (for mesh writing)
    group_to_ntags = {}              # group name → Nx(nodes_per_elem) node array

    for name in needed_groups:
        if name not in name_to_entities:
            print(f"  Warning: group '{name}' not found in mesh")
            continue
        etag_rows, ntag_rows = [], []
        for entity in name_to_entities[name]:
            try:
                etags, ntags = gmsh.model.mesh.getElementsByType(elem_type, entity)
            except Exception:
                continue
            if len(etags) == 0:
                continue
            etag_rows.append(np.array(etags, dtype=np.int64))
            ntag_rows.append(np.array(ntags, dtype=np.int64).reshape(-1, nodes_per_elem))

        if not etag_rows:
            print(f"  Group '{name}': no elements found")
            continue

        etags_arr = np.concatenate(etag_rows)
        ntags_arr = np.vstack(ntag_rows)
        group_to_etags[name] = etags_arr
        group_to_ntags[name] = ntags_arr
        for i, et in enumerate(etags_arr):
            et = int(et)
            tet_to_tags[et].add(name)
            tet_to_nodes[et] = ntags_arr[i]
        print(f"  Group '{name}': {len(etags_arr)} elements")

    gmsh.finalize()

    # ------------------------------------------------------------------ #
    # 2. Merge duplicate-tet rows (same sorted node-set in different groups)
    #    into logical tets carrying the union of group names. Then build
    #    face → [adjacent logical-tet keys] map.
    #
    #    logical_key : tuple of sorted orig node IDs (one per logical tet)
    #    face_key    : frozenset of orig node IDs (size nodes_per_face)
    #    face_repr   : ordered tuple from first tet seen (stable output order)
    # ------------------------------------------------------------------ #
    logical_tags: dict[tuple, set] = defaultdict(set)
    logical_nodes: dict[tuple, list] = {}
    for et, nodes in tet_to_nodes.items():
        nodes_list = [int(v) for v in nodes.tolist()]
        lkey = tuple(sorted(nodes_list))
        logical_tags[lkey] |= tet_to_tags[et]
        if lkey not in logical_nodes:
            logical_nodes[lkey] = nodes_list

    face_to_tets = defaultdict(list)   # face_key → [logical_key, ...]
    face_repr    = {}                  # face_key → ordered tuple of orig node IDs

    for lkey, nodes_list in logical_nodes.items():
        for face_nodes in combinations(nodes_list, nodes_per_face):
            key = frozenset(face_nodes)
            face_to_tets[key].append(lkey)
            if key not in face_repr:
                face_repr[key] = tuple(face_nodes)

    interior_faces = {k: v for k, v in face_to_tets.items() if len(v) == 2}
    print(f"  Interior faces: {len(interior_faces)}, boundary faces (skipped): "
          f"{sum(1 for v in face_to_tets.values() if len(v) == 1)}")

    # ------------------------------------------------------------------ #
    # 3. Node renumbering for output mesh
    #    Keep only nodes used by output_groups tets, sorted for determinism.
    # ------------------------------------------------------------------ #
    keep_group_names = ({og["group"] for og in output_groups}
                        if output_groups else set(group_to_ntags.keys()))

    used_orig_tags = set()
    for name in keep_group_names:
        if name in group_to_ntags:
            used_orig_tags.update(group_to_ntags[name].flatten().tolist())

    sorted_orig_tags = sorted(used_orig_tags)
    orig_to_new = {orig: new1 for new1, orig in enumerate(sorted_orig_tags, start=1)}
    print(f"  Nodes: {len(node_tags_all)} total → {len(sorted_orig_tags)} kept")

    # ------------------------------------------------------------------ #
    # 4. Write stripped output mesh (optional)
    # ------------------------------------------------------------------ #
    if output_mesh:
        gmsh.initialize()
        gmsh.model.add("stripped")

        # All kept nodes in one global entity to avoid duplicate-node issues
        # when groups share interface nodes
        NODE_ENTITY = 0
        gmsh.model.addDiscreteEntity(0, NODE_ENTITY)
        new_ids   = [orig_to_new[o] for o in sorted_orig_tags]
        new_coords = [c for o in sorted_orig_tags
                      for c in all_coords[orig_node_id_to_row[o]].tolist()]
        gmsh.model.mesh.addNodes(0, NODE_ENTITY, new_ids, new_coords)
        print(f"  Added {len(new_ids)} nodes to output mesh")

        for og in output_groups:
            name, phys_id = og["group"], og["id"]
            if name not in group_to_etags:
                print(f"  Warning: output group '{name}' has no elements, skipping")
                continue
            etags = group_to_etags[name]
            ntags = group_to_ntags[name]
            gmsh.model.addDiscreteEntity(mesh_dim, phys_id)
            renumbered = np.vectorize(orig_to_new.__getitem__)(ntags).astype(np.int64)
            gmsh.model.mesh.addElementsByType(
                phys_id, elem_type, etags.tolist(), renumbered.flatten().tolist())
            gmsh.model.addPhysicalGroup(mesh_dim, [phys_id], phys_id)
            gmsh.model.setPhysicalName(mesh_dim, phys_id, name)
            print(f"  Output mesh: '{name}' → phys_tag={phys_id}, {len(etags)} elements")

        gmsh.option.setNumber("Mesh.SaveAll", 1)
        gmsh.write(output_mesh)
        gmsh.finalize()
        print(f"  Wrote stripped mesh: {output_mesh}")

    # ------------------------------------------------------------------ #
    # 5. Extract interface faces per selection and write boundary file
    # ------------------------------------------------------------------ #
    output_lines = []

    for sel in selections:
        out_id = sel["id"]
        region, filt = sel["_region"], sel["_filter"]

        interface_keys = set()
        for face_key, (a_key, b_key) in (
                (k, (v[0], v[1])) for k, v in interior_faces.items()):
            A = logical_tags[a_key]
            B = logical_tags[b_key]
            for inside, outside in ((A, B), (B, A)):
                if region(inside) and not region(outside) and (
                        filt is None or filt(outside)):
                    interface_keys.add(face_key)
                    break

        desc = _sel_desc(sel)
        print(f"  Selection id={out_id} ({desc}): {len(interface_keys)} {boundary_type}")

        for key in interface_keys:
            nodes_orig = face_repr[key]
            # Map to 0-indexed new IDs; skip face if any node not in kept set
            try:
                verts = [orig_to_new[v] - 1 for v in nodes_orig]
            except KeyError:
                continue
            if is_2d:
                output_lines.append(f"{out_id} {verts[0]} {verts[1]}\n")
            else:
                output_lines.append(f"{out_id} {verts[0]} {verts[1]} {verts[2]}\n")

    if not output_lines:
        print(f"\nWarning: no boundary {boundary_type} to write.")
        return

    with open(boundary_output, "w") as f:
        f.writelines(output_lines)
    print(f"\nWrote {len(output_lines)} {boundary_type} to: {boundary_output}")

    # Write ID map alongside boundary output
    map_path = os.path.splitext(boundary_output)[0] + "_id_map.txt"
    lines = []
    if output_groups:
        lines.append("# Body IDs  (polyfem materials[].id  ←  mesh physical group tag)\n")
        for og in output_groups:
            lines.append(f"  {og['id']:>4}  ←  '{og['group']}'\n")
        lines.append("\n")
    lines.append("# Surface selection IDs  (polyfem boundary_conditions[].id  ←  selection)\n")
    for sel in selections:
        lines.append(f"  {sel['id']:>4}  ←  {_sel_desc(sel)}\n")
    with open(map_path, "w") as f:
        f.writelines(lines)
    print(f"Wrote ID map to: {map_path}")


# ------------------------------------------------------------------ #
# CLI
# ------------------------------------------------------------------ #
if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Extract interface boundary selection from WMTK _groups.msh files.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Example JSON config:
{
  "input": "m3_groups.msh",
  "boundary_output": "m3_bdry_selection.txt",
  "output_mesh": "m3_sim.msh",
  "output_groups": [
    {"group": "tag_0", "id": 1},
    {"group": "tag_1", "id": 2}
  ],
  "selections": [
    {"region": "tag_0", "filter": "ambient", "id": 1},
    {"region": "tag_1", "filter": "ambient", "id": 2},
    {"region": "tag_0", "filter": "tag_1",   "id": 3}
  ],
  "skip_tags": ["ambient"],
  "is_2d": false,
  "analyze": false
}

Each selection is the boundary of `region`, kept where the outside cell
satisfies `filter` (wmtk Boolean expressions; filter optional = whole
boundary). Outer mesh boundary faces (with only one adjacent tet) are
always excluded.
""")
    parser.add_argument("-j", "--json", required=True, help="JSON config file")
    args = parser.parse_args()

    if not os.path.exists(args.json):
        print(f"Error: config not found: {args.json}", file=sys.stderr)
        sys.exit(1)

    json_dir = os.path.dirname(os.path.abspath(args.json))
    with open(args.json) as f:
        config = json.load(f)

    VALID_KEYS = {"input", "boundary_output", "output_mesh", "output_groups",
                  "selections", "skip_tags", "is_2d", "analyze"}
    unknown = set(config) - VALID_KEYS
    if unknown:
        print(f"Error: unknown field(s): {sorted(unknown)}", file=sys.stderr)
        sys.exit(1)

    if "input" not in config:
        print("Error: 'input' required", file=sys.stderr); sys.exit(1)
    if "selections" not in config or not config["selections"]:
        print("Error: 'selections' required and non-empty", file=sys.stderr); sys.exit(1)
    if "output_mesh" in config and "output_groups" not in config:
        print("Error: 'output_groups' required with 'output_mesh'", file=sys.stderr)
        sys.exit(1)

    for i, sel in enumerate(config["selections"]):
        if "region" not in sel or "id" not in sel:
            print(f"Error: selections[{i}] needs 'region' and 'id'", file=sys.stderr)
            sys.exit(1)
        if not isinstance(sel["id"], int):
            print(f"Error: selections[{i}].id must be int", file=sys.stderr); sys.exit(1)

    input_path = config["input"]
    if not os.path.isabs(input_path):
        input_path = os.path.join(json_dir, input_path)
    if not input_path.endswith(".msh") or not os.path.exists(input_path):
        print(f"Error: .msh not found: {input_path}", file=sys.stderr); sys.exit(1)

    is_2d = config.get("is_2d", False)

    boundary_output = config.get("boundary_output")
    if boundary_output and not os.path.isabs(boundary_output):
        boundary_output = os.path.join(json_dir, boundary_output)
    if boundary_output is None:
        boundary_output = os.path.splitext(input_path)[0] + "_bdry_selection.txt"

    output_mesh = config.get("output_mesh")
    if output_mesh and not os.path.isabs(output_mesh):
        output_mesh = os.path.join(json_dir, output_mesh)

    print("Configuration:")
    print(f"  Input:            {input_path}")
    print(f"  Boundary output:  {boundary_output}")
    if output_mesh:
        print(f"  Output mesh:      {output_mesh}")
        for og in config["output_groups"]:
            print(f"    '{og['group']}' → phys_tag={og['id']}")
    print(f"  Skip tags:        {config.get('skip_tags', ['ambient'])}")
    print(f"  Mesh dimension:   {'2D' if is_2d else '3D'}")
    print(f"  Selections:")
    for sel in config["selections"]:
        print(f"    id={sel['id']}  {_sel_desc(sel)}")

    if config.get("analyze", False):
        analyze_mesh(input_path)

    print("\n" + "=" * 60)
    print("EXTRACTING BOUNDARY SELECTION")
    print("=" * 60 + "\n")
    extract_boundary_selection_from_groups(
        input_path=input_path,
        boundary_output=boundary_output,
        selections=config["selections"],
        is_2d=is_2d,
        output_mesh=output_mesh,
        output_groups=config.get("output_groups"),
        skip_tags=config.get("skip_tags", ["ambient"]),
    )
    print("\n" + "=" * 60 + "\n")
