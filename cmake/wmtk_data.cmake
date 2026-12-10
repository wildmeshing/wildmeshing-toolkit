# data
# License: MIT

if(TARGET wmtk::data)
    return()
endif()

include(ExternalProject)
include(FetchContent)

set(WMTK_DATA_ROOT "${PROJECT_SOURCE_DIR}/data/" CACHE PATH "Where should the toolkit download and look for test data?")

# Create a dummy target for convenience
add_library(wmtk_data INTERFACE)
add_library(wmtk::data ALIAS wmtk_data)

target_compile_definitions(wmtk_data INTERFACE WMTK_DATA_DIR=\"${WMTK_DATA_ROOT}\")

# Only tests read the data (WMTK_DATA_DIR appears in test sources alone), so a build without them
# does not download it -- among them the Python package, which configures with BUILD_TESTING=OFF
# (pyproject.toml) and would otherwise clone all of data2 into every `pip install`. BUILD_TESTING
# is CTest's option: undefined here means a first configure that will take CTest's default, ON.
if(DEFINED BUILD_TESTING AND NOT BUILD_TESTING)
    return()
endif()

ExternalProject_Add(
    wmtk_data_download
    PREFIX "${FETCHCONTENT_BASE_DIR}/wmtk-test-data"
    SOURCE_DIR ${WMTK_DATA_ROOT}

    GIT_REPOSITORY https://github.com/wildmeshing/data2.git
    # The topological_offset cases live in their own group, topological_offset_models.json, which
    # the hidden ([.]) "topological-offset-models" test case reads -- NOT in integration_tests.json,
    # so they never run in CI. They fail every Release job: two threw at construction on a check
    # since fixed here, and all of them became far more expensive when the offset moved to the
    # alternating A/B optimization -- up to ab_max_rounds phases of a full mesh_improvement each,
    # where it used to run one, enough for topological_offset_3d alone to exceed the suite's
    # 7200 s budget.
    #
    # At 99c36d4 (data2 PRs #6 and #7, 2026-08-28) the SIX 2D cases are registered and run --
    # topological_offset_2d, _two_circles, _annots_tag4_in, _vertex_input, _dragon and the new
    # _two_overlap (models/two_overlap_crossing.msh, two overlapping disks, the minimal form of the
    # dragon's defect). The group asserts only that a case runs without throwing; dragon and
    # two_overlap are fixtures for the open wall problem (input boundaries inside the offset
    # distance) and are kept as regression fixtures, not as converging cases. The three 3D cases
    # stay parked. Keys the spec no longer has (pre_optimize_sizing_from_edges as a default,
    # sizing_propagate_min, the old phase_b_conv_rel default) were dropped from the fixtures.
    # At 0514682 (2026-09-01) _annots_tag4_in drops its front_conv_rel 0.001 override -- it predates
    # the rule that offset_envelope_rel may not exceed front_conv_rel, and the run refused to start;
    # with the default accuracy 0.025 the case converges.
    # At 1a130a3 (2026-09-07) _dragon moves from target_distance_rel 0.01 to 0.001: at 0.01 the front
    # grazes the released tag_0 boundary at the pinch and the final quality pass stalls; at 0.001 the
    # case converges in 4 turns with max AMIPS under the stop energy.
    # At ddf5cb1 (2026-09-08) _dragon is back at 0.01 with throw_on_nonconvergence: under the wall +
    # input-complex envelope setup the final quality pass gets under stop_energy, and the fixture
    # now asserts convergence (front placed AND final quality) instead of merely running.
    # At b59e130 (2026-09-08) every case listed in topological_offset_models.json sets the flag.
    # At 9c2144c (2026-09-08) _two_circles moves to absolute target 0.15 with spec defaults (converges
    # through a 15-iteration final pass), and _dragon_held is added: the dragon at 1e-3 with
    # deform_others false, a converging case for the per-tag envelope setup.
    # At 3734b13 (2026-09-09) the manifold_extraction cases move to manifold_extraction_models.json,
    # read by the hidden [manifold] group; manifold_extraction_3d leaves integration_tests.json.
    # At e19ece6 (2026-09-15) the seven 2D cases above are GONE, and with them the three models only
    # they used (dragon_rectangle, two_circles, two_overlap_crossing). In their place: nine cases on
    # three simple shapes -- circle_2d, square_2d, triangle_2d, each at target_distance_rel 5e-2,
    # 1e-2 and 1e-3 -- all on front_conv_criterion "residual_error" (which lands in this repo in the
    # same push; the fixtures cannot pass without it) and all with throw_on_nonconvergence, so the
    # group now asserts convergence rather than merely that a case runs. Each was run locally first:
    # 4 turns for the large cases, 6-7 for the medium, 9 for the small, all under 2 s. The small
    # cases override envelope_size_rel to 1e-4 because that key is relative to the bounding-box
    # diagonal and not to target_distance, so the default is a full delta wide at 1e-3 and the
    # triangle does not converge at it. The dragon and two_overlap wall-problem fixtures are gone
    # with the rest; the open problem they stood for is recorded in .claude/CLAUDE.md, not here.
    # At 3755d39 (2026-10-15, data2 #5) two feature-preservation cases join the list:
    # tetwild_features (a cube with forced edges and points; every anchor retained) and
    # triwild_free_points (a curve with free points; 12/12 retained). The same commit raises
    # tetwild_thingi_111388_stall's max_expected_iterations from 20 to 25 for the open-boundary
    # erosion fixes (#1096), which protect the open-boundary edges TetWild's simplification leaves
    # on that model; nothing else changes.
    # At 1a7cbf5 (2026-10-15, branch uday/36075-cap off 3755d39) tetwild_thingi_36075_stall's
    # max_expected_iterations goes from 20 to 25 as well: with the open-boundary erosion fixes
    # (#1096) this model, whose input has its own open boundary (7 open edges), takes 21
    # iterations on Windows Release; on macOS its output is byte-identical to main.
    # At 89911f5 (2026-10-23, branch uday/crown-sample-simplify off 1a7cbf5) tetwild_crown sets
    # simplify_use_sample_envelope true. The input simplification now uses the exact envelope by
    # default in tetwild, triwild and simwild, and on crown (171k faces) the exact simplification
    # alone takes 54 minutes at 16 threads, against 8 s sampled; this case opts back into the
    # sampled one.
    # At c91a67a (2026-10-30, data2 #12, branch danielepanozzo/stale-options off 89911f5) ten
    # configs drop options the specs no longer have: front_conv_criterion from the nine 2D
    # topological_offset cases (topological_offset_models.json, not run in CI) and w_smooth from
    # simwild_energies_2d, which simwild ignored. No registered case changes.
    # At c11305f (2026-10-30, data2 main) four simwild tight_seal_geom cases join the list --
    # explicit and detected, 2D and 3D, the detected 3D one on the new
    # models/tight_seal_geom_bars_3d.msh -- each with tight_seal_geom_sanity on, so the op throws
    # if it fills a concave feature of one body. cad_remeshing_rings becomes
    # isotropic_remeshing_rings: the cad_remeshing component never reached the toolkit (#1090,
    # superseded by #1123), and the case keeps the model's curves and corners through
    # isotropic_remeshing's features (models/rings_iso_features.json). The pin also takes in what
    # data2 main gained since 89911f5: c91a67a's dropped options and the 3D cube offset cases.
    # At 5e6a19c (2026-11-01, data2 main) the two explicit tight_seal_geom cases drop
    # tight_seal_geom_growth, which simwild no longer has (and rejects as an unknown key).
    # At 00e090e (2026-11-01, data2 main) the explicit 3D tight_seal_geom case uses d = 1.0
    # (was 0.5): at 0.5 no cell of double_sphere_hole is surely in the join region, and the case
    # filled nothing; at 1.0 it fills the cavity between the two shells.
    # 00e090e descends from data2 #12's merge (421b458), so it holds c91a67a's changes too.
    # At de49170 (2026-11-01, data2 main) models/127891.msh is back: 596be38 had deleted it with
    # the old 3D offset cases, and the topological_offset docs examples read it.
    # At 1cf750d (2026-11-01, branch uday/notop-simplify-half off c91a67a)
    # simwild_double_sphere_notop_3d's eps_simplify_rel goes from 1e-2 to 5e-3, half of its
    # eps_rel. simwild's eps_rel and eps_simplify_rel are now relative to the same diagonal, so
    # equal values ask for a simplification at the full eps, which envelope_reference "input"
    # refuses; until then the simplification measured a diagonal 1.22x smaller on this case.
    # At f5e1ddd (2026-11-03, same branch) that config drops skip_simplify, which the toolkit
    # renamed simplify and simwild refuses; it set the default, so the run is unchanged.
    # At 6dc625a (2026-11-03, data2 #13) both lines join: data2 main up to 8d3a193 (the explicit 2D
    # tight_seal_geom case seals tag_0, tag_1 and tag_4) and f5e1ddd.
    # At e085b8f (2026-11-05, data2 #14) the hidden [offset] group drops its two slowest cube
    # cases (cube_small_offset_conv0.1 and conv0.025, 45 of its 49 min) and parks its nine 2D
    # cases in _commented_out while the offset refuses 2D input.
    # At b03a392 (2026-11-06, data2 #15) tetwild_features and triwild_free_points list their
    # curve and point files in `input`: the toolkit reads every input from one list, and refuses
    # input_edges and input_points as unknown keys.
    # At 7df4924 (2026-11-06, data2 main, on b03a392) the tight_seal_geom configs keep the join
    # region off the mesh boundary, which the operation now refuses: explicit_2d moves to the new
    # model tight_seal_geom_bars_2d.msh, explicit_3d to d 0.35, detected_3d to d 0.6.
    # At 546e1f0 (2026-11-10, data2 #16, on b03a392) the 16 offset configs pass `offsets`, a list
    # of {selection, output_tags, target_distance, target_distance_rel}: the toolkit no longer
    # reads offset_selection and target_distance_rel.
    # 86e0f2a (2026-11-10, data2 main) merges #16 and holds both.
    # At 571a0a3 (2026-11-13, data2 main, on 249bca7: the tight_seal_geom configs' input
    # selection, fill selections and fill tags) manifold_extraction_models.json's comment no
    # longer calls the [manifold] group hidden; no config changes.
    # At 4474c89 (2026-11-15, data2 main, on 571a0a3) tight_seal_geom's explicit_3d seals the
    # overlapping spheres, double_sphere.msh, with each sphere's part outside the other as a
    # color (tag_0 & !tag_1, tag_1 & !tag_0) and the new tags newtag1 and newtag2 as fill tags.
    # At c1d5b6b (data2 main) simwild_80_tags_3d: 80 tagged cubes, past the old 64-bit input set.
    # At 662e200 (2026-11-19, data2 main, on 141f13d: the nine 2D cases back in the hidden
    # topological_offset_models group) tight_seal_geom's detected_2d and detected_3d run on the
    # explicit tests' models, tight_seal_geom_bars_2d.msh and double_sphere.msh: lego_separated
    # and tight_seal_geom_bars_3d make vertices the rounding check refuses until positions can
    # be kept rational. tight_seal_geom_bars_3d.msh is removed.
    # At 2a569d1 (2026-12-01, branch uday/explicit-ambient off 662e200) five configs name the
    # background: simwild_double_sphere_3d's quality field and the two detected tight_seal_geom
    # cases' input selection spell it "ambient", as the expression parser now requires ("_" is
    # refused), and the two manifold_extraction cases pass fill_tags ["ambient"], which an empty
    # list used to mean and which is now refused.
    # At 5affab5 (2026-12-02, data2 main, on 8c141c5: #18's merge of 2a569d1) the four
    # tight_seal_geom configs drop tight_seal_geom_input_selection: simwild closes the union of
    # the fill selections and refuses the option. detected_3d closed "!ambient", from which the
    # union of its colors leaves out the tag_0 & tag_1 overlap.
    # At fd06fbb (2026-12-09, data2 main, on 5affab5) simwild_tight_seal_2d seals one tag set of
    # three, [tag_0, tag_1, tag_2], instead of two pairs in turn: tight_seal_topo now takes sets of
    # two or more and refuses a set whose regions overlap, which each pair's fill made for the
    # other.
    #
    GIT_TAG fd06fbbce6d5b74b70bcac2497d9f59d3c257c64

    CONFIGURE_COMMAND ""
    BUILD_COMMAND ""
    INSTALL_COMMAND ""
    LOG_DOWNLOAD ON
)

add_dependencies(wmtk_data wmtk_data_download)
