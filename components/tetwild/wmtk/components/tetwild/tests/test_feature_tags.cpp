#include <wmtk/TetMesh.h>
#include <wmtk/components/shortest_edge_collapse/ShortestEdgeCollapse.h>
#include <wmtk/components/tetwild/Parameters.h>
#include <wmtk/components/tetwild/TetWildMesh.h>
#include <wmtk/history/History.hpp>
#include <wmtk/history/Replay.hpp>
#include <wmtk/utils/FeatureInputs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <random>
#include <set>

// Cases too slow for the Debug CI jobs, Windows Debug above all: Release builds only.
#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

using namespace wmtk;
using namespace components::tetwild;

// Feature-edge tag PROPAGATION through the shared operations.
//
// The failure this hunts is silent: an edge attribute's slot is (lowest incident tet) * 6 +
// local index, so a neighbouring operation that deletes that tet moves the slot, and a
// propagation bug leaves the tag at the dead one -- nothing crashes, the curve just loses a
// link. So the assertions here are about the TAGGED SET as a whole, re-read from the live
// slots after every single operation:
//
//  * splits + swaps only (phase 1): the tagged set must still tile every input edge exactly
//    -- collinear, contiguous, endpoint to endpoint, in rationals. Splits along the curve
//    subdivide the tiling legally; swaps that would delete a tagged edge are vetoed; nothing
//    else may change it. A dropped tag breaks coverage, a stale slot breaks collinearity.
//  * with collapses (phase 2): collapses legally erode the curve (no anchors yet), so the
//    invariant weakens to: every tagged edge lies EXACTLY on some input segment, and both its
//    endpoints carry the vertex flag. Tags may vanish; they may never leak off the curve.

namespace {

struct FeatureScene
{
    Parameters params; // must outlive the mesh (held by reference)
    std::shared_ptr<TetWildMesh> mesh;
    std::vector<Vector3d> fe_verts;
    std::vector<std::array<size_t, 2>> fe;
    std::shared_ptr<components::shortest_edge_collapse::ShortestEdgeCollapse> surf;
};

/// `fe_verts`, `fe`: the feature curves; `edge_input`: per edge, its curve input; `points`: the
/// input points.
FeatureScene build_scene(
    const std::vector<Vector3d>& fe_verts = {{0.5, 0.5, 0.5}, {1.0, 1.0, 1.0}, {1.5, 1.0, 1.5}},
    const std::vector<std::array<size_t, 2>>& fe = {{{0, 1}}, {{1, 2}}},
    const std::vector<int>& edge_input = {0, 1},
    const bool preserve_topology = false,
    const std::vector<Vector3d>& points = {})
{
    FeatureScene sc;
    sc.params.preserve_topology = preserve_topology;
    // Cube [0,2]^3 with an interior 2-segment feature chain.
    MatrixXd V(8, 3);
    V << 0, 0, 0, 2, 0, 0, 2, 2, 0, 0, 2, 0, //
        0, 0, 2, 2, 0, 2, 2, 2, 2, 0, 2, 2;
    MatrixXi F(12, 3);
    F << 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, //
        2, 3, 7, 2, 7, 6, 1, 2, 6, 1, 6, 5, 0, 4, 7, 0, 7, 3;

    std::vector<Vector3d> vertices;
    std::vector<std::array<size_t, 3>> faces;
    VF_to_vectors(V, F, vertices, faces);
    sc.params.init(vertices, faces);

    sc.surf =
        std::make_shared<components::shortest_edge_collapse::ShortestEdgeCollapse>(vertices, 0);
    {
        std::vector<size_t> frozen_verts;
        sc.surf->create_mesh(vertices.size(), faces, frozen_verts, 0.1);
    }
    auto* env_ptr = &sc.surf->m_envelope;
    const std::shared_ptr<Envelope> env(env_ptr, [](Envelope*) {});

    sc.fe_verts = fe_verts;
    sc.fe = fe;

    std::vector<Vector3r> v_rational;
    std::vector<std::array<size_t, 3>> facets;
    std::vector<bool> is_v_on_input;
    std::vector<std::array<size_t, 4>> tets;
    std::vector<bool> tet_face_on_input_surface;
    utils::EmbedFeaturesResult features_out;
    {
        TetWildMesh insertion_mesh(sc.params, env, 0);
        insertion_mesh.insertion_by_volumeremesher(
            vertices,
            faces,
            v_rational,
            facets,
            is_v_on_input,
            tets,
            tet_face_on_input_surface,
            /*tet_face_orientation=*/nullptr,
            sc.fe_verts,
            sc.fe,
            points,
            &features_out);
    }
    sc.mesh = std::make_shared<TetWildMesh>(sc.params, env, 0);
    // By default each segment its own curve input, so each tagged edge carries the input of
    // the segment it tiles and is held in that input's tube, of radius 0.05 as the union's. The
    // init anchors the chain's endpoints, its tagged edges' ends, and the input points in a ball
    // of the tube's radius.
    utils::FeatureInputs input;
    input.edge_vertices = sc.fe_verts;
    input.edges = sc.fe;
    input.edge_input = edge_input;
    sc.params.feature_envelope_ratio = 0.05 / (sc.params.epsr * sc.params.diag_l);
    sc.mesh->init_from_Volumeremesher(
        v_rational,
        facets,
        is_v_on_input,
        tets,
        tet_face_on_input_surface,
        /*tet_face_orientation=*/nullptr,
        &features_out,
        /*facet_input_set=*/nullptr,
        &input);
    REQUIRE(sc.mesh->m_feature_input_envelopes.size() == 2);
    return sc;
}

/// All currently tagged edges, re-read from the live slots.
std::vector<std::array<size_t, 2>> tagged_edges(TetWildMesh& m)
{
    std::vector<std::array<size_t, 2>> out;
    for (const auto& e : m.get_edges()) {
        if (!m.m_feature_edge_attribute[e.eid(m)].is_tagged()) {
            continue;
        }
        size_t a = e.vid(m);
        size_t b = e.switch_vertex(m).vid(m);
        if (a > b) {
            std::swap(a, b);
        }
        out.push_back({{a, b}});
    }
    return out;
}

/// Exact parameter of vertex `vid` on segment (A,B), or nullopt if not exactly on it.
std::optional<Rational>
param_on_segment(TetWildMesh& m, const size_t vid, const Vector3d& A, const Vector3d& B)
{
    const Vector3r a{Rational(A[0]), Rational(A[1]), Rational(A[2])};
    const Vector3r d{Rational(B[0] - A[0]), Rational(B[1] - A[1]), Rational(B[2] - A[2])};
    const Vector3r p = m.m_vertex_attribute[vid].pos() - a;
    const Vector3r c = p.cross(d);
    if (c[0] != Rational(0) || c[1] != Rational(0) || c[2] != Rational(0)) {
        return std::nullopt;
    }
    const Rational t = p.dot(d) / d.dot(d);
    if (t < Rational(0) || t > Rational(1)) {
        return std::nullopt;
    }
    return t;
}

/// Strict invariant (no collapses have run): every tagged edge lies EXACTLY on some input
/// segment, with flagged endpoints, and carries exactly that segment's file (segment s is file
/// s here) through the splits.
void require_tags_on_curve(FeatureScene& sc)
{
    for (const auto& e : tagged_edges(*sc.mesh)) {
        bool on_some_segment = false;
        for (size_t s = 0; s < sc.fe.size(); ++s) {
            const auto& seg = sc.fe[s];
            const auto t0 =
                param_on_segment(*sc.mesh, e[0], sc.fe_verts[seg[0]], sc.fe_verts[seg[1]]);
            const auto t1 =
                param_on_segment(*sc.mesh, e[1], sc.fe_verts[seg[0]], sc.fe_verts[seg[1]]);
            if (t0.has_value() && t1.has_value()) {
                on_some_segment = true;
                const auto& attr =
                    sc.mesh->m_feature_edge_attribute[sc.mesh->tuple_from_edge(e).eid(*sc.mesh)];
                const LabelIds& set = attr.labels(TetWildMesh::FeatureEdgeAttributes::feature);
                REQUIRE(set == LabelIds{LabelId(s)});
                break;
            }
        }
        REQUIRE(on_some_segment);
        REQUIRE(sc.mesh->vertex_has_feature_edge(e[0]));
        REQUIRE(sc.mesh->vertex_has_feature_edge(e[1]));
    }
}

/// Phase-2 invariant: collapses may re-route the curve inside its tube, so exact
/// collinearity no longer holds -- containment in the feature envelope is the contract the
/// collapse guard enforces, and is what is asserted. The anchors add the coverage half:
/// every anchor keeps a live vertex within its ball, after every single collapse.
void require_tags_in_tube(FeatureScene& sc)
{
    TetWildMesh& m = *sc.mesh;
    for (const auto& e : tagged_edges(m)) {
        const std::array<Eigen::Vector3d, 2> seg = {
            {m.m_vertex_attribute[e[0]].m_posf, m.m_vertex_attribute[e[1]].m_posf}};
        REQUIRE(!sc.mesh->m_feature_envelope->is_outside(seg));
        // The file set survives the collapses: never empty, and every file's own tube holds it.
        const LabelIds& set = m.m_feature_edge_attribute[m.tuple_from_edge(e).eid(m)].labels(
            TetWildMesh::FeatureEdgeAttributes::feature);
        REQUIRE(!set.none());
        for (size_t i = 0; i < 2; ++i) {
            if (set.contains(LabelId(i)))
                REQUIRE(!m.m_feature_input_envelopes.member(i)->is_outside(seg));
        }
        REQUIRE(m.vertex_has_feature_edge(e[0]));
        REQUIRE(m.vertex_has_feature_edge(e[1]));
    }
    // Three anchors: the chain's two ends and (1, 1, 1), where its two inputs meet.
    const auto [kept, total] = m.feature_retention();
    REQUIRE(total == 3);
    REQUIRE(kept == 3);
}

/// Phase-1 invariant: the tagged set tiles every input segment exactly.
void require_full_tiling(FeatureScene& sc)
{
    require_tags_on_curve(sc);
    const auto tagged = tagged_edges(*sc.mesh);
    for (const auto& seg : sc.fe) {
        const Vector3d& A = sc.fe_verts[seg[0]];
        const Vector3d& B = sc.fe_verts[seg[1]];
        std::vector<std::pair<Rational, Rational>> intervals;
        for (const auto& e : tagged) {
            const auto t0 = param_on_segment(*sc.mesh, e[0], A, B);
            const auto t1 = param_on_segment(*sc.mesh, e[1], A, B);
            if (!t0.has_value() || !t1.has_value()) {
                continue;
            }
            auto lo = *t0, hi = *t1;
            if (hi < lo) {
                std::swap(lo, hi);
            }
            if (lo == hi) {
                continue; // an endpoint shared with the neighbouring input segment
            }
            intervals.emplace_back(lo, hi);
        }
        REQUIRE(!intervals.empty());
        std::sort(intervals.begin(), intervals.end(), [](const auto& x, const auto& y) {
            return x.first < y.first;
        });
        REQUIRE(intervals.front().first == Rational(0));
        for (size_t i = 1; i < intervals.size(); ++i) {
            REQUIRE(intervals[i].first == intervals[i - 1].second);
        }
        REQUIRE(intervals.back().second == Rational(1));
    }
}

} // namespace

TEST_CASE("feature-tag-propagation-fuzz", "[tetwild_operation][features]" + release_only)
{
    FeatureScene sc = build_scene();
    TetWildMesh& m = *sc.mesh;
    require_full_tiling(sc);

    std::mt19937 rng(7);
    // Half the picks are edges incident to a curve vertex: slot churn only endangers tags
    // near the curve, and uniform picks on a growing mesh rarely go near it. Verified by
    // negative control -- with uniform picks, a disabled split restore survived the fuzz.
    const auto random_edge = [&]() -> TetMesh::Tuple {
        if (rng() % 2 == 0) {
            const auto tagged = tagged_edges(m);
            if (!tagged.empty()) {
                const auto& te = tagged[rng() % tagged.size()];
                const auto ring = m.get_one_ring_tets_for_vertex(m.tuple_from_vertex(te[0]));
                if (!ring.empty()) {
                    const auto& t = ring[rng() % ring.size()];
                    return m.tuple_from_edge(t.tid(m), int(rng() % 6));
                }
            }
        }
        const auto edges = m.get_edges();
        return edges[rng() % edges.size()];
    };

    // Phase 1: splits and swaps only. The curve must stay fully tiled after every operation.
    size_t done = 0;
    for (int i = 0; i < 1500 && done < 250; ++i) {
        const TetMesh::Tuple e = random_edge();
        if (!e.is_valid(m)) {
            continue;
        }
        bool changed = false;
        std::vector<TetMesh::Tuple> new_tets;
        switch (rng() % 4) {
        case 0: changed = m.split_edge(e, new_tets); break;
        case 1: changed = m.swap_edge(e, new_tets); break;
        case 2: changed = m.swap_edge_44(e, new_tets); break;
        case 3: changed = m.swap_edge_56(e, new_tets); break;
        }
        if (!changed) {
            continue;
        }
        ++done;
        require_full_tiling(sc);
    }
    REQUIRE(done >= 100); // the fuzz must actually have exercised operations

    // Phase 2: collapses join. Tags may erode; they may never leak off the curve.
    size_t collapsed = 0;
    for (int i = 0; i < 400 && collapsed < 40; ++i) {
        const TetMesh::Tuple e = random_edge();
        if (!e.is_valid(m)) {
            continue;
        }
        std::vector<TetMesh::Tuple> new_tets;
        if (!m.collapse_edge(e, new_tets)) {
            continue;
        }
        ++collapsed;
        require_tags_in_tube(sc);
    }
    REQUIRE(collapsed >= 10);
}

TEST_CASE("open-boundary-tags-drop-when-glued", "[tetwild_operation][order2]" + release_only)
{
    // Two open rectangles in z = 0, [0, 0.5 - w/2] x [0, 1] and [0.5 + w/2, 1] x [0, 1], with a
    // slit of width w = r / 4 between them, r the open-boundary tube's half-width. Without
    // preserve_topology the collapses may glue the slit shut, and the edges along the seam then
    // have two faces: they are open boundaries no longer, so they lose their order2 tag
    // (drop_stale_order2_tags()). Every edge still tagged at the end has exactly one face.
    for (const double epsr : {1e-3, 2e-3, 1e-2}) {
        CAPTURE(epsr);
        Parameters params;
        params.epsr = epsr;
        const double r = params.order2_envelope_ratio * epsr * std::sqrt(2.0); // bbox [0,1]^2
        const double a = 0.5 - r / 8, b = 0.5 + r / 8;
        const std::vector<Vector3d> v = {
            {0, 0, 0},
            {a, 0, 0},
            {a, 1, 0},
            {0, 1, 0},
            {b, 0, 0},
            {1, 0, 0},
            {1, 1, 0},
            {b, 1, 0}};
        const std::vector<std::array<size_t, 3>> f = {
            {{0, 1, 2}},
            {{0, 2, 3}},
            {{4, 5, 6}},
            {{4, 6, 7}}};
        params.init(v, f);
        std::vector<Eigen::Vector3i> F;
        for (const auto& t : f) F.emplace_back(int(t[0]), int(t[1]), int(t[2]));
        auto env = std::make_shared<Envelope>();
        env->init(v, F, params.eps);

        std::vector<Vector3r> v_rational;
        std::vector<std::array<size_t, 3>> facets;
        std::vector<bool> is_v_on_input;
        std::vector<std::array<size_t, 4>> tets;
        std::vector<bool> tet_face_on_input_surface;
        std::vector<int8_t> tet_face_orientation;
        {
            TetWildMesh mesh_insertion(params, env, 0);
            mesh_insertion.insertion_by_volumeremesher(
                v,
                f,
                v_rational,
                facets,
                is_v_on_input,
                tets,
                tet_face_on_input_surface,
                &tet_face_orientation);
        }
        TetWildMesh mesh(params, env, 0);
        mesh.init_from_Volumeremesher(
            v_rational,
            facets,
            is_v_on_input,
            tets,
            tet_face_on_input_surface,
            &tet_face_orientation);
        REQUIRE(mesh.m_track_feature_edges);
        mesh.mesh_improvement(3);

        size_t n_tagged = 0, n_stale = 0;
        for (const auto& e : mesh.get_edges()) {
            if (!mesh.m_feature_edge_attribute[e.eid(mesh)].has(
                    TetWildMesh::FeatureEdgeAttributes::order2)) {
                continue;
            }
            ++n_tagged;
            const size_t v0 = e.vid(mesh), v1 = e.switch_vertex(mesh).vid(mesh);
            n_stale += mesh.get_num_surface_faces_for_edge({{v0, v1}}) != 1;
        }
        CAPTURE(n_tagged);
        CHECK(n_tagged > 0);
        CHECK(n_stale == 0);
    }
}

TEST_CASE(
    "open-boundary-tags-around-the-input-and-the-simplification",
    "[tetwild_operation][order2]" + release_only)
{
    // The input is the open square [0, 1]^2 in z = 0; the surface inserted is that square with
    // the hole [0.4, 0.6]^2 cut out, as a simplification without preserve_topology can open a
    // surface. The hole's rim lies on the input but on no curve of it. Held to the input's own
    // curves (TetOptimizerMesh::InputCurves), the outer rim is tagged in the tube around the
    // input's rim and the hole's in a tube around itself, since a free rim erodes; without them,
    // as when nothing ran before the insertion, both around themselves. Every edge still tagged
    // after the optimization lies in its tube, and the hole keeps its rim.
    for (const bool around_input : {true, false}) {
        CAPTURE(around_input);
        Parameters params;
        params.epsr = 1e-3;
        const std::vector<Vector3d> v_in = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
        const std::vector<std::array<size_t, 3>> f_in = {{{0, 1, 2}}, {{0, 2, 3}}};
        const std::vector<Vector3d> v = {
            {0, 0, 0},
            {1, 0, 0},
            {1, 1, 0},
            {0, 1, 0},
            {0.4, 0.4, 0},
            {0.6, 0.4, 0},
            {0.6, 0.6, 0},
            {0.4, 0.6, 0}};
        const std::vector<std::array<size_t, 3>> f = {
            {{0, 1, 5}},
            {{0, 5, 4}},
            {{1, 2, 6}},
            {{1, 6, 5}},
            {{2, 3, 7}},
            {{2, 7, 6}},
            {{3, 0, 4}},
            {{3, 4, 7}}};
        params.init(v_in, f_in);
        std::vector<Eigen::Vector3i> F_in;
        for (const auto& t : f_in) F_in.emplace_back(int(t[0]), int(t[1]), int(t[2]));
        auto env = std::make_shared<Envelope>();
        env->init(v_in, F_in, params.eps);

        std::vector<Vector3r> v_rational;
        std::vector<std::array<size_t, 3>> facets;
        std::vector<bool> is_v_on_input;
        std::vector<std::array<size_t, 4>> tets;
        std::vector<bool> tet_face_on_input_surface;
        std::vector<int8_t> tet_face_orientation;
        {
            TetWildMesh mesh_insertion(params, env, 0);
            mesh_insertion.insertion_by_volumeremesher(
                v,
                f,
                v_rational,
                facets,
                is_v_on_input,
                tets,
                tet_face_on_input_surface,
                &tet_face_orientation);
        }
        TetWildMesh mesh(params, env, 0);
        if (around_input) mesh.set_input_curves(v_in, f_in, {LabelIds{0}, LabelIds{0}}, nullptr);
        mesh.init_from_Volumeremesher(
            v_rational,
            facets,
            is_v_on_input,
            tets,
            tet_face_on_input_surface,
            &tet_face_orientation);

        // Order-2 edges on the outer rim and on the hole's.
        const auto count = [&mesh]() {
            std::array<size_t, 2> n = {{0, 0}};
            for (const auto& e : mesh.get_edges()) {
                if (!mesh.m_feature_edge_attribute[e.eid(mesh)].has(
                        TetWildMesh::FeatureEdgeAttributes::order2)) {
                    continue;
                }
                const Vector3d mid =
                    (mesh.m_vertex_attribute[e.vid(mesh)].m_posf +
                     mesh.m_vertex_attribute[e.switch_vertex(mesh).vid(mesh)].m_posf) /
                    2;
                ++n[mid[0] > 0.3 && mid[0] < 0.7 && mid[1] > 0.3 && mid[1] < 0.7];
            }
            return n;
        };
        const auto [n_outer, n_hole] = count();
        CAPTURE(n_outer, n_hole);
        CHECK(n_outer > 0);
        CHECK(n_hole > 0);

        mesh.mesh_improvement(2);
        CHECK(mesh.tagged_edges_outside(TetWildMesh::FeatureEdgeAttributes::order2) == 0);
        CHECK(count()[1] > 0);
    }
}

TEST_CASE(
    "order2-tags-where-inputs-meet-around-themselves",
    "[tetwild_operation][order2]" + release_only)
{
    // Two squares, each its own input, crossing along x = 0.5, z = 0.5: there the edges have four
    // tracked faces, two of each input, and no curve of either input lies there. Held to the
    // input's own curves (TetOptimizerMesh::InputCurves) they are tagged in a tube around
    // themselves, as without them; until 2026-11 they were left untagged then. tetwild holds its
    // open boundaries only, so the mesh here takes the base's rule, simwild's, which holds the
    // non-manifold edges too. Every edge still tagged after the optimization lies in its tube.
    struct HoldsNonManifold : TetWildMesh
    {
        using TetWildMesh::TetWildMesh;
        bool holds_order2_edge(const size_t n_faces) const override
        {
            return n_faces == 1 || n_faces >= 3;
        }
    };
    for (const bool around_input : {true, false}) {
        CAPTURE(around_input);
        Parameters params;
        params.epsr = 1e-3;
        const std::vector<Vector3d> v = {
            {0, 0, 0.5},
            {1, 0, 0.5},
            {1, 1, 0.5},
            {0, 1, 0.5},
            {0.5, 0, 0},
            {0.5, 1, 0},
            {0.5, 1, 1},
            {0.5, 0, 1}};
        const std::vector<std::array<size_t, 3>> f = {
            {{0, 1, 2}},
            {{0, 2, 3}},
            {{4, 5, 6}},
            {{4, 6, 7}}};
        const std::vector<int> face_input = {0, 0, 1, 1};
        params.init(v, f);
        std::vector<Eigen::Vector3i> F;
        for (const auto& t : f) F.emplace_back(int(t[0]), int(t[1]), int(t[2]));
        auto env = std::make_shared<Envelope>();
        env->init(v, F, params.eps);

        std::vector<Vector3r> v_rational;
        std::vector<std::array<size_t, 3>> facets;
        std::vector<bool> is_v_on_input;
        std::vector<std::array<size_t, 4>> tets;
        std::vector<bool> tet_face_on_input_surface;
        std::vector<int8_t> tet_face_orientation;
        std::vector<LabelIds> facet_input_set;
        {
            TetWildMesh mesh_insertion(params, env, 0);
            mesh_insertion.insertion_by_volumeremesher(
                v,
                f,
                v_rational,
                facets,
                is_v_on_input,
                tets,
                tet_face_on_input_surface,
                &tet_face_orientation,
                {},
                {},
                {},
                nullptr,
                &face_input,
                &facet_input_set);
        }
        HoldsNonManifold mesh(params, env, 0);
        if (around_input)
            mesh.set_input_curves(
                v,
                f,
                {LabelIds{0}, LabelIds{0}, LabelIds{1}, LabelIds{1}},
                nullptr);
        mesh.init_from_Volumeremesher(
            v_rational,
            facets,
            is_v_on_input,
            tets,
            tet_face_on_input_surface,
            &tet_face_orientation,
            nullptr,
            &facet_input_set);

        // The edges where the squares cross, and those of them tagged.
        size_t n_meet = 0, n_meet_tagged = 0;
        for (const auto& e : mesh.get_edges()) {
            const size_t v0 = e.vid(mesh), v1 = e.switch_vertex(mesh).vid(mesh);
            if (mesh.get_num_surface_faces_for_edge({{v0, v1}}) < 3) continue;
            ++n_meet;
            n_meet_tagged += mesh.m_feature_edge_attribute[e.eid(mesh)].has(
                TetWildMesh::FeatureEdgeAttributes::order2);
        }
        CAPTURE(n_meet, n_meet_tagged);
        REQUIRE(n_meet > 0);
        CHECK(n_meet_tagged == n_meet);

        mesh.mesh_improvement(2);
        CHECK(mesh.tagged_edges_outside(TetWildMesh::FeatureEdgeAttributes::order2) == 0);
    }
}

TEST_CASE("feature-curves-held-to-their-own-tubes", "[tetwild_operation][features]" + release_only)
{
    // Two parallel curves 0.07 apart, each its own curve input, in tubes of 0.05. The tubes
    // overlap, so in their union a collapse may weld one curve onto the other, its edges then
    // 0.07 off their own curve; each tagged edge is held to the tube of its own file instead.
    // Checked after the whole optimization against the input segments themselves, not through the
    // tubes: every tagged edge, sampled at 21 points, lies within 0.05 of the curve of every file
    // it carries.
    const double r = 0.05;
    FeatureScene sc = build_scene(
        {{0.5, 1.0, 1.0}, {1.5, 1.0, 1.0}, {0.5, 1.07, 1.0}, {1.5, 1.07, 1.0}},
        {{{0, 1}}, {{2, 3}}},
        {0, 1});
    TetWildMesh& m = *sc.mesh;
    m.mesh_improvement(3);

    const auto distance_to_segment = [](const Vector3d& p, const Vector3d& a, const Vector3d& b) {
        const double t = std::clamp((p - a).dot(b - a) / (b - a).squaredNorm(), 0.0, 1.0);
        return (p - (a + t * (b - a))).norm();
    };
    size_t n_tagged = 0;
    for (const auto& e : tagged_edges(m)) {
        const LabelIds& set = m.m_feature_edge_attribute[m.tuple_from_edge(e).eid(m)].labels(
            TetWildMesh::FeatureEdgeAttributes::feature);
        REQUIRE(!set.none());
        ++n_tagged;
        const Vector3d& a = m.m_vertex_attribute[e[0]].m_posf;
        const Vector3d& b = m.m_vertex_attribute[e[1]].m_posf;
        for (size_t file = 0; file < 2; ++file) {
            if (!set.contains(LabelId(file))) continue;
            const auto& seg = sc.fe[file];
            double worst = 0;
            for (int k = 0; k <= 20; ++k) {
                worst = std::max(
                    worst,
                    distance_to_segment(
                        a + (b - a) * (k / 20.0),
                        sc.fe_verts[seg[0]],
                        sc.fe_verts[seg[1]]));
            }
            CAPTURE(file, worst / r);
            CHECK(worst <= r * (1 + 1e-9));
        }
    }
    CHECK(n_tagged > 0);
    CHECK(m.tagged_edges_outside(TetWildMesh::FeatureEdgeAttributes::feature) == 0);
}

TEST_CASE(
    "feature-curves-keep-their-topology-under-preserve-topology",
    "[tetwild_operation][features]" + release_only)
{
    // Two parallel interior curves 0.03 apart, each its own curve input, in tubes of 0.05: each
    // tube holds the other curve too, so the tubes let a collapse take a vertex of one onto
    // the other, welding the two curves into one. preserve_topology refuses that by the
    // substructure link condition, in which a tagged edge is 1D substructure wherever it lies.
    // Until 2026-11 the condition was asked only of an edge with both ends on the tracked surface,
    // which no vertex of an interior curve is. Checked after the whole optimization: the tagged
    // edges still form two open chains, no vertex with three or more.
    FeatureScene sc = build_scene(
        {{0.5, 1.0, 1.0}, {1.5, 1.0, 1.0}, {0.5, 1.03, 1.0}, {1.5, 1.03, 1.0}},
        {{{0, 1}}, {{2, 3}}},
        {0, 1},
        /*preserve_topology=*/true);
    TetWildMesh& m = *sc.mesh;
    m.mesh_improvement(3);

    const auto edges = tagged_edges(m);
    std::map<size_t, size_t> degree, parent;
    const std::function<size_t(size_t)> root = [&](const size_t v) {
        return parent[v] == v ? v : parent[v] = root(parent[v]);
    };
    for (const auto& e : edges) {
        for (const size_t v : e) {
            ++degree[v];
            parent.emplace(v, v);
        }
    }
    for (const auto& e : edges) parent[root(e[0])] = root(e[1]);
    size_t components = 0, max_degree = 0;
    for (const auto& [v, d] : degree) {
        components += root(v) == v;
        max_degree = std::max(max_degree, d);
    }
    CAPTURE(edges.size(), degree.size());
    CHECK(components == 2);
    CHECK(max_degree <= 2);
    // Two open chains: a tree each, so two fewer edges than vertices.
    CHECK(edges.size() + 2 == degree.size());
}

TEST_CASE(
    "input-points-stay-apart-under-preserve-topology",
    "[tetwild_operation][features]" + release_only)
{
    // Two input points 0.03 apart, off the surface and off every curve, in anchor balls of 0.05:
    // each ball holds the other point, so a collapse of the edge between them passes the anchor
    // test and merges the two. Without preserve_topology it does. Under it the substructure link
    // condition refuses it, an anchor being a point of the substructure
    // (substructure_order_of_vertex()). Until 2026-11 the condition was not asked: neither end
    // is on the surface or has a tagged edge.
    for (const bool preserve_topology : {false, true}) {
        CAPTURE(preserve_topology);
        FeatureScene sc = build_scene(
            {{0.5, 0.5, 0.5}, {1.0, 1.0, 1.0}, {1.5, 1.0, 1.5}},
            {{{0, 1}}, {{1, 2}}},
            {0, 1},
            preserve_topology,
            {{1.5, 0.5, 0.5}, {1.53, 0.5, 0.5}});
        TetWildMesh& m = *sc.mesh;
        // The two points, the chain's two ends and (1, 1, 1), where its two inputs meet.
        REQUIRE(m.tracked_feature_points().size() == 5);
        m.mesh_improvement(3);
        CHECK(m.tracked_feature_points().size() == (preserve_topology ? 5 : 4));
    }
}

TEST_CASE(
    "input-point-and-curve-end-stay-apart-under-preserve-topology",
    "[tetwild_operation][features]" + release_only)
{
    // An input point 0.03 from the chain's end (1.5, 1, 1.5), off the surface and off the curve,
    // in balls of 0.05, the tube's radius: the same merge, of a point into a curve's end, and the
    // same refusal under preserve_topology. Until 2026-11 the condition was not asked: the point
    // is not on the substructure.
    for (const bool preserve_topology : {false, true}) {
        CAPTURE(preserve_topology);
        FeatureScene sc = build_scene(
            {{0.5, 0.5, 0.5}, {1.0, 1.0, 1.0}, {1.5, 1.0, 1.5}},
            {{{0, 1}}, {{1, 2}}},
            {0, 1},
            preserve_topology,
            {{1.5, 1.03, 1.5}});
        TetWildMesh& m = *sc.mesh;
        // The point, the chain's two ends and (1, 1, 1), where its two inputs meet.
        REQUIRE(m.tracked_feature_points().size() == 4);
        m.mesh_improvement(3);
        CHECK(m.tracked_feature_points().size() == (preserve_topology ? 4 : 3));
    }
}

TEST_CASE(
    "curve-history-finishes-on-a-consolidated-mesh",
    "[tetwild_operation][features][tracking]")
{
    // A curve history names the output's points by the mesh's vertex ids, the output's rows only
    // once the mesh is consolidated: finishing it before refuses, after gives the history. The 3D
    // twin of triwild's case.
    FeatureScene sc = build_scene();
    TetWildMesh& m = *sc.mesh;
    m.record_curve_history("{}");
    bool collapsed = false;
    for (const auto& e : m.get_edges()) {
        std::vector<TetMesh::Tuple> new_tets;
        if (m.collapse_edge(e, new_tets)) {
            collapsed = true;
            break;
        }
    }
    REQUIRE(collapsed);
    CHECK_THROWS(m.finish_curve_history());
    m.consolidate_mesh();
    const auto h = m.finish_curve_history();
    REQUIRE(h);
    history::CurveReplay r(*h);
    r.apply_all(*h);
    size_t segments = 0;
    for (uint64_t f = 0; f < r.faces().size(); ++f) {
        if (!r.face_alive()[f]) continue;
        ++segments;
        for (const uint64_t v : r.faces()[f]) CHECK(h->output_vertex_ids[v] < m.vert_capacity());
    }
    CHECK(segments == tagged_edges(m).size());
}

TEST_CASE(
    "curve-history-follows-the-feature-tags",
    "[tetwild_operation][features][tracking]" + release_only)
{
    // The curve history of the whole optimization ends at the edges tagged `feature`, where the
    // mesh has them, every change recognised as an edit (none recorded as it is), and its feature
    // points at the chain's two ends and at (1, 1, 1), where its two inputs meet, which the mesh
    // anchors. With and without preserve_topology.
    for (const bool preserve_topology : {false, true}) {
        CAPTURE(preserve_topology);
        FeatureScene sc = build_scene(
            {{0.5, 0.5, 0.5}, {1.0, 1.0, 1.0}, {1.5, 1.0, 1.5}},
            {{{0, 1}}, {{1, 2}}},
            {0, 1},
            preserve_topology);
        TetWildMesh& m = *sc.mesh;
        m.record_curve_history("{}");
        REQUIRE(m.tracked_feature_points().size() == 3);
        m.mesh_improvement(3);
        m.consolidate_mesh();
        const auto h = m.finish_curve_history();
        REQUIRE(h);
        CHECK(h->features.size() == 3);
        for (const auto& e : h->edits) CHECK(e.kind != history::EditKind::replace_faces);
        history::CurveReplay r(*h);
        r.apply_all(*h);
        std::set<std::array<size_t, 2>> segments;
        for (uint64_t f = 0; f < r.faces().size(); ++f) {
            if (!r.face_alive()[f]) continue;
            const auto& s = r.faces()[f];
            const size_t a = size_t(h->output_vertex_ids[s[0]]);
            const size_t b = size_t(h->output_vertex_ids[s[1]]);
            for (const uint64_t v : s) {
                CHECK(r.vertices()[v] == m.m_vertex_attribute[h->output_vertex_ids[v]].m_posf);
            }
            segments.insert({{std::min(a, b), std::max(a, b)}});
        }
        const auto tagged = tagged_edges(m);
        CHECK(segments == std::set<std::array<size_t, 2>>(tagged.begin(), tagged.end()));
        std::vector<size_t> points;
        for (const auto& f : r.features()) points.push_back(size_t(h->output_vertex_ids[f[0]]));
        std::sort(points.begin(), points.end());
        CHECK(points == m.tracked_feature_points());
    }
}

TEST_CASE(
    "feature-curves-anchored-where-one-input-ends",
    "[tetwild_operation][features][junctions]")
{
    // A chain of three segments: the first of curve input 0, the other two of input 1. Where
    // input 0 meets input 1 each one's curve ends, so the vertex is anchored, with two tagged
    // edges (TetOptimizerMesh::anchor_feature_points(), some_label_on_one()); until 2026-12 only
    // ends and meetings of three or more were. Between input 1's two segments the curve goes on:
    // free. The chain's ends are anchored either way.
    FeatureScene sc = build_scene(
        {{0.5, 0.5, 0.5}, {1.0, 1.0, 1.0}, {1.5, 1.0, 1.5}, {1.5, 1.5, 1.5}},
        {{{0, 1}}, {{1, 2}}, {{2, 3}}},
        {0, 1, 1});
    const TetWildMesh& m = *sc.mesh;
    const auto anchored_at = [&m](const Vector3d& p) {
        for (const auto& v : m.get_vertices()) {
            const size_t vid = v.vid(m);
            if (m.m_vertex_attribute[vid].m_posf != p) continue;
            return m.m_feature_point_attribute[vid].m_feature_point_id !=
                   TetWildMesh::NO_FEATURE_POINT;
        }
        FAIL("no vertex at the curve's point");
        return false;
    };
    CHECK(anchored_at(Vector3d(0.5, 0.5, 0.5)));
    CHECK(anchored_at(Vector3d(1.5, 1.5, 1.5)));
    CHECK(anchored_at(Vector3d(1.0, 1.0, 1.0)));
    CHECK(!anchored_at(Vector3d(1.5, 1.0, 1.5)));
}

TEST_CASE(
    "order2-tags-where-one-input-ends-against-another",
    "[tetwild_operation][order2][junctions]")
{
    // Two squares bent along x = 0.5, z = 0.5: one in z = 0.5, one in x = 0.5. Each edge on the
    // bend has two tracked faces, one of each square. Of two inputs, each one's rim is there: the
    // edges are tagged order2 (TetOptimizerMesh::holds_order2_edge_at()), though tetwild's count
    // rule holds 1 face only. Of one input, the bend is a crease inside its surface: untagged.
    for (const bool two_inputs : {true, false}) {
        CAPTURE(two_inputs);
        Parameters params;
        params.epsr = 1e-3;
        const std::vector<Vector3d> v =
            {{0, 0, 0.5}, {0.5, 0, 0.5}, {0.5, 1, 0.5}, {0, 1, 0.5}, {0.5, 0, 1}, {0.5, 1, 1}};
        const std::vector<std::array<size_t, 3>> f = {
            {{0, 1, 2}},
            {{0, 2, 3}},
            {{1, 4, 5}},
            {{1, 5, 2}}};
        const std::vector<int> face_input = {0, 0, two_inputs ? 1 : 0, two_inputs ? 1 : 0};
        params.init(v, f);
        std::vector<Eigen::Vector3i> F;
        for (const auto& t : f) F.emplace_back(int(t[0]), int(t[1]), int(t[2]));
        auto env = std::make_shared<Envelope>();
        env->init(v, F, params.eps);

        std::vector<Vector3r> v_rational;
        std::vector<std::array<size_t, 3>> facets;
        std::vector<bool> is_v_on_input;
        std::vector<std::array<size_t, 4>> tets;
        std::vector<bool> tet_face_on_input_surface;
        std::vector<int8_t> tet_face_orientation;
        std::vector<LabelIds> facet_input_set;
        {
            TetWildMesh mesh_insertion(params, env, 0);
            mesh_insertion.insertion_by_volumeremesher(
                v,
                f,
                v_rational,
                facets,
                is_v_on_input,
                tets,
                tet_face_on_input_surface,
                &tet_face_orientation,
                {},
                {},
                {},
                nullptr,
                &face_input,
                &facet_input_set);
        }
        TetWildMesh mesh(params, env, 0);
        mesh.init_from_Volumeremesher(
            v_rational,
            facets,
            is_v_on_input,
            tets,
            tet_face_on_input_surface,
            &tet_face_orientation,
            nullptr,
            &facet_input_set);

        // The edges on the bend, and those of them tagged.
        size_t n_bend = 0, n_bend_tagged = 0;
        for (const auto& e : mesh.get_edges()) {
            const size_t v0 = e.vid(mesh), v1 = e.switch_vertex(mesh).vid(mesh);
            const Vector3d& p = mesh.m_vertex_attribute[v0].m_posf;
            const Vector3d& q = mesh.m_vertex_attribute[v1].m_posf;
            if (p[0] != 0.5 || p[2] != 0.5 || q[0] != 0.5 || q[2] != 0.5) continue;
            ++n_bend;
            n_bend_tagged +=
                mesh.m_track_feature_edges && mesh.m_feature_edge_attribute[e.eid(mesh)].has(
                                                  TetWildMesh::FeatureEdgeAttributes::order2);
        }
        CAPTURE(n_bend, n_bend_tagged);
        REQUIRE(n_bend > 0);
        CHECK(n_bend_tagged == (two_inputs ? n_bend : 0));
    }
}
