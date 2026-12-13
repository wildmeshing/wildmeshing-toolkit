"""wildmeshing.polyfem_ops — the polyfem-backed pipeline stages.

Shared:
    mesh_core       : TaggedMesh, tag expressions (via the wildmeshing
                      bindings' Expression), region/filter face selection
    constraints     : interface selection -> polyfem constraint artifacts
    surface_selection: what laplacian_smoothing smooths (one tag expression's
                      surfaces, or its curves at codimension 2) and the
                      vertices it holds fixed
    polyfem_utils   : process runner + convergence check, mesh queries,
                      optimization-JSON builder, 2-body mesh reduction,
                      solve steps, deformed-mesh write-back, deep merge
    spec            : validator for the per-op spec.json rule files

Ops (one package each, spec.json alongside the runner):
    minimum_separation, laplacian_smoothing, polyfem_sim (+ its
    msh_boundary_extractor preprocessing).

minimum_separation's selections use the region/filter format from
mesh_core; laplacian_smoothing's is one tag expression (surface_selection).
"""
