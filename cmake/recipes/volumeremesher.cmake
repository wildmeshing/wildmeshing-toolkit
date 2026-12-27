# VolumeMesher (From Marco Attene)

if(TARGET VolumeRemesher::VolumeRemesher)
    return()
endif()

message(STATUS "Third-party: creating target 'VolumeRemesher::VolumeRemesher'")

# wildmeshing/VolumeRemesher main. Carries the 2D pipeline
# (vol_rem::embed_seg_in_tri_mesh in VolumeRemesher/2d/embed2d.h, used by triwild to
# insert its input segments) and fetches and pins its exact-arithmetic and Delaunay
# dependencies itself: NFG (number types), Indirect_Predicates (predicates) and, since
# PR #26, Delaunay3D (the 3D tetrahedrization, which used to be built in).
#
# All three define everything inside their own namespaces -- NFG, IPs and Del3D -- and
# VolumeRemesher includes them unwrapped, so the number type its API returns is
# `NFG::bigrational` and its Delaunay mesh is `vol_rem::TetMesh`, a typedef for
# `Del3D::TetMesh_t<basicVec3d>` (VolumeRemesher/delaunay3d_wrapper.h). fast-envelope
# fetches NFG and Indirect_Predicates under the same names; FetchContent keeps the first
# declaration, which is VolumeRemesher's, so the two pins must stay identical (see
# fenvelope.cmake).
#
# Exact-arithmetic backend: VOLUMEREMESHER_WITH_GMP defaults to OFF, so
# `NFG::bigrational` is upstream's built-in bignum rather than mpq_class and
# USE_GNU_GMP_CLASSES is not defined. That selects the `init_from_bin(get_str())`
# branch of the arrangement-vertex conversions in tetwild, simwild and triwild, which
# is exact: the built-in bigrational::get_str() emits the fraction in base 2, the base
# init_from_bin parses. init_from_bin is mpq_set_str with no mpq_canonicalize, so it relies
# on VolumeRemesher returning every coordinate in lowest terms (GMP requires canonical
# operands; see PR #27 below).
#
# Pinned at main, 846eaa0. Since the previous pin (fc72cc0) came PRs #29 and #30:
#
#   - PR #29: embed_tri_in_poly_mesh frees the BSPcomplex it builds. It used to leak it, so
#     the whole arrangement stayed allocated for the rest of the run: about 1 GB of tetwild's
#     3.1 GB peak on Thingi10K 46024, 400 MB on 1017020.
#   - PR #30 pins NFG to wildmeshing/NFG#1 (05f99ea), which is 9b7635a plus
#     bignatural::trimMemoryPool(). NFG's thread-local bignatural pool only grows, so the
#     arrangement's high-water mark stayed allocated too (171 MB on 46024, 52 MB of a 245 MB
#     2D peak on 193153); embed_triangles_in_tets and embed_segments now return it once the
#     coordinates are converted. fast-envelope #11 pins the same NFG commit.
#
# Neither changes any output.
#
# Before that (48b200f -> fc72cc0) came PR #28, which pins NFG to
# upstream 9b7635a -- MarcoAttene/NFG#4 merged, see below -- so NFG and Indirect_Predicates
# are upstream's latest, and VolumeRemesher and fast-envelope declare identical commits of
# both. Nothing changes on GCC or Clang.
#
# Before that (75a70dc -> 48b200f) came PR #27: the exact
# coordinates returned by embed_tri_in_poly_mesh and embed_seg_in_tri_mesh are in lowest
# terms again, and are computed in parallel. NFG ecd60a8 (pinned since 75a70dc) stopped
# reducing bigrational products, so at 75a70dc those functions returned x = lx / d
# unreduced (3/6, not 1/2), and Rational's operator== -- mpq_equal, which compares
# numerator and denominator directly -- said false for equal values. That changed tetwild's
# output on some inputs: 2 of the 11 registered tetwild configs (thingi_1344050,
# thingi_229953) and several of the challenging ones. Wherever the output moved with #27, it
# is byte-identical to what canonicalizing every coordinate on this side gives, and every
# other output we measured is unchanged.
#
# Before that (609e32c4 -> 75a70dc):
#
#   - PR #26 replaced the built-in 3D Delaunay with Delaunay3D. It produces a different,
#     equally valid tetrahedrization, so every 3D output moves -- tetwild and simwild here,
#     and all 28 of VolumeRemesher's own 3D reference hashes. The 2D pipeline has its own
#     kernel and is unaffected. `vertex_t::original_index` is gone: Delaunay3D does not
#     permute the vertices it is given (src/wmtk/utils/Delaunay.cpp).
#   - NFG, Indirect_Predicates and Delaunay3D moved into namespaces, and
#     include/VolumeRemesher/{numerics,implicit_point,indirect_predicates}.h -- the shims
#     that wrapped them in vol_rem -- were deleted.
#   - Indirect_Predicates is back on MarcoAttene upstream: the fix the wildmeshing fork
#     carried is upstream #15, merged.
#
# Before that (64c52aa5 -> 609e32c4) came VolumeRemesher PR #25, which stores cached
# orient3D results in a `signed char` rather than a `char`. That is a correctness fix for Linux on arm64, where
# `char` is unsigned (AAPCS64) and a cached -1 read back as 255: every constraint was then
# judged not to split its cell and the input surface was silently never embedded. It has no
# effect on x86-64 or on macOS, where `char` is already signed.
#
# Before that (ba8a7329 -> 64c52aa5) came PR #24, which added an output to
# embed_tri_in_poly_mesh -- out_triangle_group, mapping each input triangle to its coplanar
# group, i.e. to its index into out_triangle_provenance. Nothing existing changed behaviour,
# but the signature grew, so every caller of that function had to be updated in the same
# commit.
#
# NFG#4 is why the NFG pin matters on Windows. NFG picks how `NFG::interval_number` stores
# its bounds by preprocessor: as `__m128d interval` (high, then min_low) when it detects SSE2
# or AVX2, as `double min_low, high` otherwise -- the same two values in the opposite order.
# Before #4 it detected SSE2 with __SSE2__ alone, which MSVC never defines, so on Windows
# VolumeRemesher's translation units (built with /arch:AVX2, which defines __AVX2__) got the
# SIMD layout while fast-envelope's and the toolkit's (built without it, since this file
# strips it from consumers) got the scalar one, and since all three share NFG:: the linker
# kept one copy of each inline member: intervals built on one side were read with swapped
# bounds on the other. Symptom, Windows Release only: tetwild splits rejected as "produced a
# surface segment outside the envelope" in an endless retry loop, split max energy around
# 1e102. #4 also accepts _M_X64 as SSE2, so every MSVC x64 translation unit gets the SIMD
# layout. Until it merged, this file declared `nfg` from a wildmeshing fork carrying it, ahead
# of VolumeRemesher, to override VolumeRemesher's and fast-envelope's pins.
#
# #31 (merged as 9e74ca7) fixes forced points and edges (tetwild's input_edges / input_points): a
# forced vertex at an input vertex's position was mapped to the background's coincident copy,
# which insertion evicts from every tet (stack-buffer overflow in
# intersections_TetVrtOnConstraintSide), and forcing-triangle corners could land outside the
# background mesh. It also pins NFG a35198d and Delaunay3D c9b3eec (wildmeshing forks).
# FetchContent keeps VolumeRemesher's NFG declaration, so fast-envelope builds against a35198d
# too; its own recipe still names the older commit until fast-envelope follows.
#
# Then #32 and #33. Neither changes any output here: all 50 registered configs are
# byte-identical across them.
#
#   - #32 (c8329b3) adds the Python bindings: the CLI's writers are split into in-memory
#     snapshots (BSPcomplex::extractSurface/extractVolume), parallel_blocks rethrows a worker's
#     exception on the calling thread, and NFG moves to 2330267 -- upstream main
#     (MarcoAttene/NFG#6 merged) plus MarcoAttene/NFG#7, under which ip_error throws when
#     NFG_IP_ERROR_THROWS is defined. Nothing here defines it, and embed_tri_in_poly_mesh /
#     embed_seg_in_tri_mesh call none of the rewritten writers. fast-envelope builds against
#     2330267 too (VolumeRemesher's declaration wins).
#   - #33 (57e7753) moves Delaunay3D to upstream main e18e96a, which inserts the vertices of
#     tetrahedrize() in Morton order above 1150 of them, plus MarcoAttene/Delaunay3D#2 and #3
#     (wildmeshing/Delaunay3D f1c7c19); #3 breaks ties between points in the same Morton cell
#     by index, so the insertion order does not depend on the standard library's sort. It
#     changes the order the tets are created in, not which tets are created: symbolic
#     perturbation makes the set order-independent. VolumeRemesher's embedding never calls
#     tetrahedrize() (it inserts into our background mesh), and our own delaunay3D -- the
#     tetwild/simwild background grid, src/wmtk/utils/Delaunay.cpp -- sorts the tets it
#     returns, so neither sees the new order. Measured on crown, octocat and thingi 36075, the
#     background-grid Delaunay is 10-30 ms faster.
#
# Then #34 (45f72ed), which does move output. Delaunay3D does not support inserting a point at
# an existing vertex's position (MarcoAttene/Delaunay3D#2), and the embedding did exactly that
# for every surface vertex: tetwild and simwild build the background from the surface vertices
# plus a lattice (init_from_delaunay_box_mesh, delaunay_box_mesh), and embed_tri_in_poly_mesh
# then inserted the same vertices again. VolumeRemesher now skips a vertex that coincides with
# one of the tet mesh and moves its constraints onto that vertex; Delaunay3D moves to 22bd3fe,
# where #2 is reduced to the point overload of searchTetrahedron. The tets are the same, but
# the copy of each surface vertex that survives is now the background's, so the output is
# numbered differently: the 12 tetwild configs and simwild's two double-sphere embeds move,
# the other 36 registered configs stay byte-identical. All of them still pass their checks
# (every vertex rounded, Hausdorff 0.46-0.57 of eps, Euler characteristic where checked);
# tetwild's iterations total 57 -> 39 over the registered set, and max energy moves both ways.
#
# Then #35 (8d5aac6): both forks are merged upstream, so NFG is MarcoAttene/NFG aeec975 (the same
# numerics.h as 2330267) and Delaunay3D is MarcoAttene/Delaunay3D 362502e. The one difference
# from 22bd3fe is upstream 60d00a8: tetrahedrize() returns no tets, instead of stopping in
# ip_error, when the vertices do not span a volume. Our delaunay3D checks that before calling
# it (spans_a_volume, src/wmtk/utils/Delaunay.cpp). No output changes: all 50 registered
# configs are byte-identical to #34. fast-envelope #12 pins the same NFG (fenvelope.cmake).
#
# Then #36 (7af2cc6): place_virtual_constraints skipped the last half-edge in sorted order
# (`he < num_half_edges - 1`), so when that half-edge was a boundary edge of the input, and not
# already an edge of the background, it got no virtual constraint: the cells along it were not
# split, and faces on the input's plane straddled the edge and were tracked as input surface.
# On a flat square of 2 triangles, 54 of the 408 tracked faces reached past its edge, up to 4.9
# eps; on a cube cut by a tilted open sheet, after simplification, up to 19.7 eps. VolumeRemesher
# had fixed this bound in 2023 (0a1d5ca, f12f9b4); its re-import in 29390c9 brought it back. Of
# 15 tetwild configs (the 12 registered + Thingi10K 101954, 103197, 1017012), 13 are
# byte-identical; thingi_100827 and features change (each gains exactly that one virtual
# constraint) and still pass their checks.
#
# Then #37-#41 (0258037). embed.h, embed.cpp and the 2D pipeline are untouched, and NFG,
# Indirect_Predicates and Delaunay3D keep their pins; what moves is the work inside
# embed_tri_in_poly_mesh, which is now mostly parallel:
#
#   - #38 and #40: the BSP complex is built from the background tets, and makeTetrahedra emits
#     its tets and tracks face provenance, on parallel_blocks, at offsets that keep the serial
#     order.
#   - #37: parallel_blocks takes its thread count from vol_rem::set_num_threads, else
#     VOLUMEREMESHER_NUM_THREADS, else the affinity mask (Linux) or every CPU. Nothing here calls
#     set_num_threads, so as before the remesher ignores tetwild's num_threads.
#   - #39: face_provenance and round_vertices options, read only by the mesh_generator drivers.
#   - #41: the inside/outside cell classifier is a winding number, and the graph cut (GCO is
#     research-only, maxflow GPL) is compiled only with VOLUMEREMESHER_WITH_GRAPHCUT, which stays
#     OFF here, so that code is no longer in the toolkit's binaries. The embedding classifies no
#     cells (remakePolyhedralMesh with no_class), so the classifier change does not reach us.
#
# No output changes. Run serially, 48 of the 50 registered configs and Thingi10K 101168 and
# 1017012 are byte-identical; tetwild_octocat and tetwild_crown run on 10 threads and already
# differ at the input simplification, before the remesher. The insertion is 15% faster over the
# registered tetwild configs (5.7 s -> 4.9 s) and 32% over the 15 challenging tetwild models at
# 8 threads (29.4 s -> 20.1 s, every model faster). Peak memory, on the byte-identical runs,
# moves between -47 MB (1017012, 502 -> 455 MB) and +9 MB (tetwild_double_sphere, 66 -> 75 MB).
#
# Then #42-#44 (c10f917):
#
#   - #42 and #43: the graph-cut classifier uses an LGPL max-flow vendored from VolumeMesher and is
#     always compiled (VOLUMEREMESHER_WITH_GRAPHCUT is gone), so it is in the toolkit's binaries
#     again. The embedding still classifies no cells.
#   - #44: a forced feature gets forcing triangles only where the arrangement does not have it
#     already. A point gets none (it is inserted as a vertex); an edge of the surface gets none
#     when it is a crease or a boundary edge, one when it is inside a flat region, and every
#     other edge two, as before. On a cube axis-aligned up to 1e-15 with its edges as a curve
#     (tetwild-curve-on-near-axis-aligned-cube-round-trip), the axis-aligned forcing triangles,
#     a hair off the faces, had left 1,685 facets 1e-17 wide and 284 of 62,832 round-trip points
#     off; now the curve changes nothing.
#
# Of the 21 registered tetwild and simwild 3D configs, 18 are byte-identical. tetwild_features
# moves (its points lose their forcing triangles: 7270 -> 7319 vertices, Hausdorff 0.0018 ->
# 0.0014, every vertex rounded, Euler characteristic 2), and tetwild_crown and tetwild_octocat,
# on 10 threads, differ from run to run anyway.
#
# Then #46: NFG moves to upstream 554012a, for tight (recipes/tight.cmake). It is aeec975 plus two
# fixes. MarcoAttene/NFG#8: bigrational::get_d() keeps the sign of a value too large for a double
# and returns a subnormal or zero, not an infinity, for one too small; only tight and
# VolumeRemesher's round_vertices option, which is not used here, call it. MarcoAttene/NFG#9:
# doubles below 2^-1022 become bigfloat and bigrational exactly, not a different number.
# fast-envelope #19 pins the same NFG (fenvelope.cmake).
include(CPM)
CPMAddPackage(
    NAME VolumeRemesher
    GITHUB_REPOSITORY wildmeshing/VolumeRemesher
    GIT_TAG 531edcab40cd5433e08adb35dabd821a2b2a24f6
    OPTIONS
    "VOLUMEREMESHER_BUILD_TESTS OFF"
)

set_target_properties(mesh_generator_lib PROPERTIES FOLDER third-party)

# VolumeRemesher marks its SIMD flags (-mavx2/-mfma on GCC/Clang, /arch:AVX2 on
# MSVC) as PUBLIC, so they propagate to every target that links it. Mixing AVX and
# non-AVX translation units gives Eigen inconsistent vector alignment (32 vs 16
# bytes) across the binary -- an ODR violation that leads to a misaligned AVX access
# and a crash in unrelated Eigen code (e.g. polysolve's dense LDLT during simwild
# smoothing). Keep the flags for VR's own compilation, but stop propagating them.
get_target_property(_vr_iface_opts mesh_generator_lib INTERFACE_COMPILE_OPTIONS)
if(_vr_iface_opts)
    list(REMOVE_ITEM _vr_iface_opts "-mavx2" "-mfma" "-msse2" "/arch:AVX2")
    set_target_properties(mesh_generator_lib PROPERTIES INTERFACE_COMPILE_OPTIONS "${_vr_iface_opts}")
endif()