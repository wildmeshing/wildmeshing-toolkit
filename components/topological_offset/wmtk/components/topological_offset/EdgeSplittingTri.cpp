#include <set>
#include "TopoOffsetTriMesh.h"


namespace wmtk::components::topological_offset {

//// TriMesh splitting

bool TopoOffsetTriMesh::split_edge_before(const Tuple& t)
{
    // A correspondence carried from an earlier offset is the edge from its offset vertex to the
    // input vertex it names; cutting that edge loses it, whichever step cuts (the simplicial
    // embedding, the march). As in 3D (TopoOffsetTetMesh::split_edge_before()): both marches cut
    // protected cells' edges (3D again since 2026-11-20), so protecting does not help.
    {
        const size_t a = t.vid(*this);
        const size_t b = t.switch_vertex(*this).vid(*this);
        const auto names = [&](const size_t o, const size_t i) {
            return m_vertex_extra[o].m_corr_carried &&
                   m_vertex_extra[o].m_corr_input_vid == int64_t(i);
        };
        if (names(a, b) || names(b, a)) {
            log_and_throw_error(
                "the offset cuts the edge from an earlier offset's vertex to its input vertex "
                "(corr_input_vid), vertices {} and {}",
                a,
                b);
        }
    }
    if (m_edge_split_mode == EdgeSplitMode::Optimization && edge_is_offset_surface_live(t) &&
        !dry_run()) {
        ++iter_cnt_split_offset_before;
    }
    // Cleared for both modes: split_after_vertex() reads emptiness to tell which mode produced
    // the split, and the marching path sets its own labels. Entries left from a previous
    // optimization split would be stamped onto marching-created faces.
    m_opt_split_cache.local().face_label.clear();

    // The optimization phase runs wmtk::TriOptimizerMesh's split; everything below is the
    // marching-triangles machinery, which places the new vertex on the offset's distance field
    // and carries per-simplex labels the shared engine knows nothing about.
    if (m_edge_split_mode == EdgeSplitMode::Optimization) {
        // repulsion_rounds, before the march: a marched edge is never split -- its midpoint would
        // be a new outer end nearer the input than the one the rounds push out. As in 3D.
        if (m_repulsion_potential &&
            is_marched_edge(t.vid(*this), t.switch_vertex(*this).vid(*this))) {
            return false;
        }
        // No edge class is refused here, the domain wall included: a wall edge splits, and the
        // base's split_edge_after() keeps the new vertex on the walls both ends share (the box
        // rule; the wall is no tracked edge). Do not re-add a wall refusal: with the wall frozen
        // and its edges unsplittable a cell resting on the box degenerates (3D, 2026-08).

        // The shared split propagates FaceAttributes but not the construction label, and
        // offset_is_manifold() is built from that label: without this the new faces default to
        // label 0 and the offset region develops holes. Keyed by the apex -- the vertex opposite
        // the split edge -- which names the parent unambiguously from a child.
        auto& c = m_opt_split_cache.local();
        c.v1_id = t.vid(*this);
        c.v2_id = t.switch_vertex(*this).vid(*this);
        // The split edge's own labels (held_labels()): its midpoint lies on exactly the
        // boundaries the edge does. Never recomputed from the incident faces, whose tags
        // construct_offset() replaces as the band grows -- boundary membership is a property of
        // the input partition, not of the current tags -- nor the endpoints' intersection, which
        // over-claims between two junctions (surface_envelope_for_edge()).
        // split_adjust_position() gates these labels on the edge's own persistent class, so a
        // chord's midpoint never picks them up.
        c.edge_labels = held_labels(m_edge_attribute[t.eid(*this)]);
        c.split_edge_label = m_edge_extra[t.eid(*this)].label;
        const simplex::Edge edge(c.v1_id, c.v2_id);
        // parent_q_max is diagnostic: split_after_vertex() uses it to say whether a needle child
        // came from a parent that was already unscoreable, or from a healthy one.
        c.parent_q_max = -1.;
        c.parent_flatness = 1.;
        const std::vector<size_t> parents = get_incident_fids_for_edge(t);
        for (const size_t fid : parents) {
            const size_t apex = simplex_from_face(fid).opposite_vertex(edge).id();
            c.face_label[apex] = m_face_extra[fid].label;
            c.parent_q_max = std::max(c.parent_q_max, get_quality(fid));
            c.parent_flatness = std::min(c.parent_flatness, face_flatness(fid));
        }
        // The grow loop (EXPERIMENTAL_t_ops_grow): the parents' edges' EdgeExtra2d, the split
        // edge's among them, as the marching split snapshots them, for split_adjust_position().
        // 3D's edge labels are captured in its split too (edge_label_capture()).
        c.edge_extra.clear();
        if (m_offset_params.t_ops_grow) {
            for (const size_t fid : parents) {
                const auto vs = oriented_tri_vids(fid);
                for (size_t j = 0; j < 3; ++j) {
                    const simplex::Edge pe(vs[j], vs[(j + 1) % 3]);
                    c.edge_extra[pe] = m_edge_extra[edge_id_from_simplex(pe)];
                }
            }
        }
        // An In entry's complex has no face to carry it: read it here, on the parents. 3D's
        // faces there carry their 1 through the operations (swap_before_surface()).
        c.on_in_complex = false;
        {
            const std::array<size_t, 2> vids{{c.v1_id, c.v2_id}};
            const auto band = std::find_if(parents.begin(), parents.end(), [&](const size_t f) {
                return face_is_offset_band(f);
            });
            if (band != parents.end() && parents.size() <= 2) {
                size_t other = size_t(-1);
                for (const size_t f : parents) {
                    if (f != *band) other = f;
                }
                if (other == size_t(-1) ||
                    (!face_is_offset_band(other) && !face_is_input_complex(other))) {
                    c.on_in_complex = band_edge_on_in_complex(*band, other, vids);
                }
            }
        }
        return TriOptimizerMesh::split_edge_before(t);
    }
    return marching_split_edge_before(t);
}

bool TopoOffsetTriMesh::t_ops_cannot_advance_kept(const std::vector<size_t>& fids)
{
    // EXPERIMENTAL_t_ops_keep_cannot_advance (12-10): see the loop (t_ops_loop(),
    // keep_cannot_advance); the length collapses and the swaps. The operation changed the stars
    // of the vertices of fids alone; the take at s reads the stars of the vertices within two
    // edges of s (its far ends' links, and whether their vertices are on S), so s is read again
    // when it lies within two edges of a vertex of fids.
    if (m_t_ops_cannot_advance.empty() || !m_t_ops_can_advance) return true;
    std::set<size_t> near;
    for (const size_t fid : fids) {
        for (const size_t v : oriented_tri_vids(fid)) near.insert(v);
    }
    for (int ring = 0; ring < 2; ++ring) {
        const std::set<size_t> from = near;
        for (const size_t v : from) {
            for (const size_t g : get_one_ring_fids_for_vertex(v)) {
                for (const size_t u : oriented_tri_vids(g)) near.insert(u);
            }
        }
    }
    for (const size_t v : near) {
        if (v < m_t_ops_cannot_advance.size() && m_t_ops_cannot_advance[v] &&
            m_t_ops_can_advance(v)) {
            ++m_t_ops_cannot_advance_refused;
            return false;
        }
    }
    return true;
}

bool TopoOffsetTriMesh::marching_split_edge_before(const Tuple& t)
{
    // load and clear cache
    auto& cache = edge_split_cache.local();
    cache.existing_eattr.clear();
    cache.opp_v_fattr.clear();

    size_t e_id = t.eid(*this);

    // new vertex
    cache.v1_id = t.vid(*this);
    cache.v2_id = t.switch_vertex(*this).vid(*this);
    Vector2d p1 = m_vertex_attribute[cache.v1_id].m_posf;
    Vector2d p2 = m_vertex_attribute[cache.v2_id].m_posf;
    Vector2d p_new;
    // Midpoint: the plain edge midpoint. SphereTrace (marching_tris(), see construction_mode):
    // the vertex goes to the point of the edge where d(x) reaches m_construction_distance within
    // the tolerance, and to the midpoint when the trace leaves the edge.
    if (m_edge_split_mode == EdgeSplitMode::Midpoint) {
        p_new = (p1 + p2) / 2.0;
        cache.split_from = cache.v1_id;
        cache.split_fraction = Rational(0.5);
        // The grow loop's remesh insertions (m_grow_spacing, see the declaration).
        if (m_grow_spacing.on && !m_grow_spacing.far_enough(p_new)) {
            ++m_grow_spacing.refused;
            return false;
        }
    } else if (m_edge_split_mode == EdgeSplitMode::SphereTrace) {
        const bool in1 = m_vertex_extra[cache.v1_id].label != 0;
        const bool in2 = m_vertex_extra[cache.v2_id].label != 0;
        bool on_level = false;
        size_t steps = 0;
        // The edge's entry of offsets (edge_entry(): the inner end's, or, at a vertex two In
        // entries share, the one whose selection the outer end is in): its distance, its target,
        // its mode. As in 3D.
        const size_t k =
            in1 ? edge_entry(cache.v1_id, cache.v2_id) : edge_entry(cache.v2_id, cache.v1_id);
        if (in1 != in2 && k < m_construction_traced.size() && m_construction_traced[k]) {
            on_level = in1 ? edge_split_sphere_trace(k, p1, p2, p_new, steps, cache.split_fraction)
                           : edge_split_sphere_trace(k, p2, p1, p_new, steps, cache.split_fraction);
            if (on_level) cache.split_from = in1 ? cache.v1_id : cache.v2_id;
        }
        m_marching_trace_steps += steps;
        m_marching_trace_steps_max = std::max(m_marching_trace_steps_max, steps);
        if (on_level) {
            ++m_marching_root_splits;
        } else {
            p_new = (p1 + p2) / 2.0;
            cache.split_from = cache.v1_id;
            cache.split_fraction = Rational(0.5);
            ++m_marching_midpoint_splits;
        }
    } else if (m_edge_split_mode == EdgeSplitMode::TSplit) {
        // EXPERIMENTAL_t_ops_loop's t_split (t_ops_loop()): at the fraction the loop chose, from
        // the end it names.
        const TSplitPlacement& placement = m_t_split.local();
        const size_t from = placement.from;
        if (from != cache.v1_id && from != cache.v2_id) {
            log_and_throw_error("t_split: vertex {} is no end of the edge split", from);
        }
        const size_t to = from == cache.v1_id ? cache.v2_id : cache.v1_id;
        const Vector2d& pf = m_vertex_attribute[from].m_posf;
        p_new = pf + placement.fraction.to_double() * (m_vertex_attribute[to].m_posf - pf);
        cache.split_from = from;
        cache.split_fraction = placement.fraction;
    } else {
        log_and_throw_error("Invalid edge split mode.");
    }
    cache.new_v_pos = p_new;
    cache.new_v_extra = VertexExtra2d();
    cache.new_v_extra.label = m_edge_extra[e_id].label;
    // The march splits exactly the edges with one endpoint labelled 0 (marching_tris()), and the
    // other endpoint is on the input complex: that endpoint is the new vertex's correspondence.
    // The simplicial embedding's edge splits pass through here too; their edges have both
    // endpoints on the complex and record none. As in 3D.
    {
        const bool in1 = m_vertex_extra[cache.v1_id].label != 0;
        const bool in2 = m_vertex_extra[cache.v2_id].label != 0;
        cache.new_v_extra.m_corr_input_vid =
            (in1 != in2) ? int64_t(in1 ? cache.v1_id : cache.v2_id) : int64_t(-1);
    }
    // The flag is the edge's own class, not an AND of the endpoints: two vertices sharing a
    // region can be joined by a chord through the interior, and marching splits exactly such
    // chords. Behind that gate the labels are the edge's own (held_labels()), propagated, never
    // recomputed from the incident faces, whose tags construct_offset() replaces as the band
    // grows.
    cache.new_v_extra.m_is_on_region = edge_is_region(e_id);
    cache.new_v_extra.m_boundary_labels =
        cache.new_v_extra.m_is_on_region ? held_labels(m_edge_attribute[e_id]) : LabelIds{};
    // EXPERIMENTAL_t_ops_sigma_layer: f at the new vertex's point of the edge (f is linear on it).
    // MEASURED with a mark for f >= 1/2 in its place (12-10, the new vertex marked when both ends
    // were): a point between the layer and Σ read as on the layer, the take put it in S, and S
    // came closer to Σ by half each time (scene 1.2: 0.037, 0.018, 0.009 from R3 in rounds 2-5).
    // Without either, the take's split of an edge between two layer vertices made a vertex next to
    // Σ that the next repair cut again, without end (gap2d: 1695 frames, 1410 faces flat).
    {
        const size_t to = cache.split_from == cache.v1_id ? cache.v2_id : cache.v1_id;
        const double f0 = m_vertex_extra[cache.split_from].m_sigma_f;
        cache.new_v_extra.m_sigma_f =
            f0 + cache.split_fraction.to_double() * (m_vertex_extra[to].m_sigma_f - f0);
    }

    // split edge attribute
    cache.split_eattr = edge_snapshot(e_id);

    // per-opp vert attributes
    std::vector<size_t> opp_v_ids;
    opp_v_ids.push_back(t.switch_edge(*this).switch_vertex(*this).vid(*this));
    auto other = t.switch_face(*this);
    if (other) {
        opp_v_ids.push_back(other.value().switch_edge(*this).switch_vertex(*this).vid(*this));
    }
    for (const size_t opp_v_id : opp_v_ids) {
        Tuple ftup = tuple_from_simplex(simplex::Face(opp_v_id, cache.v1_id, cache.v2_id));
        size_t f_id = ftup.fid(*this);

        simplex::Edge e1(cache.v1_id, opp_v_id);
        size_t e1_id = tuple_from_edge(cache.v1_id, opp_v_id, f_id).eid(*this);
        simplex::Edge e2(cache.v2_id, opp_v_id);
        size_t e2_id = tuple_from_edge(cache.v2_id, opp_v_id, f_id).eid(*this);

        cache.existing_eattr[e1] = edge_snapshot(e1_id);
        cache.existing_eattr[e2] = edge_snapshot(e2_id);
        cache.opp_v_fattr[opp_v_id] = face_snapshot(f_id);
    }

    return true;
}

bool TopoOffsetTriMesh::edge_split_sphere_trace(
    const size_t k,
    const Vector2d& p_in,
    const Vector2d& p_out,
    Vector2d& p_new,
    size_t& steps,
    Rational& fraction) const
{
    // The march's entry k: its distance (offset_distance()) to its traced distance.
    return sphere_trace_on_edge(
        [&](const Vector2d& p) { return offset_distance(k, p); },
        m_construction_distances[k],
        p_in,
        p_out,
        p_new,
        steps,
        fraction);
}

bool TopoOffsetTriMesh::sphere_trace_on_edge(
    const std::function<double(const Vector2d&)>& dist,
    const double D,
    const Vector2d& p_in,
    const Vector2d& p_out,
    Vector2d& p_new,
    size_t& steps,
    Rational& fraction) const
{
    // Sphere tracing to D on d (the march: entry k's target_distance, or the construction_mode
    // fallback, on the distance to entry k's complex; label growth: a piece's target on the
    // band's distance): d is 1-Lipschitz, so from a point at distance d the level set
    // d = D is at least D - d away in every direction, and stepping exactly that far along the
    // edge can never cross it; from a start past the level set (d > D) the same holds with
    // d - D. The step is |D - d|, more than tol while the trace has not converged, so t grows by
    // more than tol each time and the loop ends within L / tol steps, one way or the other
    // (step 6's root rule, STEP6_PLAN.md section 2: every caller before it starts within D + tol,
    // where |D - d| and D - d agree). No step passes a crossing; a shallow dip that enters the
    // tol band without reaching D is found only if a step lands in it (PROVISIONAL (Q11): best
    // effort, since a guarantee needs a stopping tolerance, a knob). Same as 3D.
    const double tol = sphere_trace_tol(D);
    const Vector2d dir = p_out - p_in;
    const double L = dir.norm();
    steps = 0;
    if (!(L > 0.)) return false;
    const Vector2d u = dir / L;
    double t = 0.;
    while (true) {
        const Vector2d p = p_in + t * u;
        const double d = dist(p);
        ++steps;
        if (std::abs(d - D) <= tol) {
            p_new = p;
            fraction = Rational(t) / Rational(L);
            return true;
        }
        t += std::abs(D - d);
        // Past (or at) the far endpoint: the level set is not on this edge.
        if (t >= L) return false;
    }
}

bool TopoOffsetTriMesh::split_edge_after(const Tuple& t)
{
    if (m_edge_split_mode == EdgeSplitMode::Optimization) {
        if (!TriOptimizerMesh::split_edge_after(t)) {
            return false;
        }
        // The labels of the faces this split created were carried from their parents by
        // split_after_vertex(), which the base calls above. Never re-derive them from the tags:
        // a band filled with a tag used elsewhere would relabel that other region as offset.
        ++iter_cnt_split;
        if (m_vertex_extra[t.switch_vertex(*this).vid(*this)].m_is_on_offset) {
            ++iter_cnt_split_offset;
        }
        return true;
    }
    return marching_split_edge_after(t);
}

bool TopoOffsetTriMesh::marching_split_edge_after(const Tuple& t)
{
    if (!TriMesh::split_edge_after(t)) {
        return false;
    } // why do we need this?

    auto& cache = edge_split_cache.local();
    // The new vertex is the far end of the returned tuple. Not the last vertex: a slot is only
    // the last one until another thread splits, and get_vertices() skips removed slots, so its
    // size undercounts once a collapse has run without a consolidate in between.
    const size_t v_id = t.switch_vertex(*this).vid(*this);
    m_vertex_extra[v_id] = cache.new_v_extra;
    if (m_edge_split_mode == EdgeSplitMode::TSplit) m_t_split.local().new_vertex = v_id;
    // At the double point marching_split_edge_before() computed if it inverts no child, else at
    // the exact point of the edge it stands for, un-rounded (place_split_vertex_at()): an end
    // handed on in V_rational can make the double one invert a child, which invariants() then
    // refused and the march threw. As in 3D.
    place_split_vertex_at(
        v_id,
        cache.split_from,
        cache.split_from == cache.v1_id ? cache.v2_id : cache.v1_id,
        cache.split_fraction,
        get_one_ring_tris_for_vertex(t.switch_vertex(*this)),
        &cache.new_v_pos);
    // The engine's per-vertex state, by the engine's split's rule (TriOptimizerMesh::
    // split_edge_after()): the walls both ends share, the split edge's tracking, the ends' mean
    // sizing scalar, v1's partition, no feature point. The march ran before the engine's state
    // was built, so it set none of it; EXPERIMENTAL_t_ops_loop splits through here after (its
    // length splits and t_splits). MEASURED there (12-07): each length split of a region boundary
    // left the new vertex's m_is_on_surface false on its tracked edges, and the engine's
    // collapse, which collects a vertex's tracked edges for the envelope check only when that
    // flag is set (collapse_cache_edges()), then moved region boundaries unchecked: in the scene
    // at delta 1.0, 24 of 87 collapses of a region boundary vertex; over the 24 2D cases, 15
    // boundaries ended more than eps (envelope_size) off the input's, up to 65 eps. With it: none.
    {
        VertexAttributes& va = m_vertex_attribute[v_id];
        const VertexAttributes& a1 = m_vertex_attribute[cache.v1_id];
        const VertexAttributes& a2 = m_vertex_attribute[cache.v2_id];
        va.on_bbox_faces = wmtk::set_intersection(a1.on_bbox_faces, a2.on_bbox_faces);
        va.m_is_on_surface = cache.split_eattr.tags.m_is_surface_fs;
        va.m_sizing_scalar = (a1.m_sizing_scalar + a2.m_sizing_scalar) / 2;
        va.partition_id = a1.partition_id;
        if (m_track_feature_points) {
            m_feature_point_attribute[v_id].m_feature_point_id = NO_FEATURE_POINT;
        }
    }

    // split edge attributes: (v1, v2) -> (v1, v) + (v, v2), each half carrying the parent's
    // direction, its orientation converted as the engine's split converts it
    // (TriOptimizerMesh::split_edge_after()): it is stored against the ascending order of an
    // edge's own ids, so restored as is a half was right only when v sorted into the replaced
    // end's place. As in 3D (marching_split_edge_after()).
    const std::array<size_t, 2> parent{{cache.v1_id, cache.v2_id}};
    EdgeSnapshot2d half1 = cache.split_eattr, half2 = cache.split_eattr;
    half1.tags.set_orientation_from(
        cache.split_eattr.tags,
        parent,
        std::array<size_t, 2>{{cache.v1_id, v_id}});
    half2.tags.set_orientation_from(
        cache.split_eattr.tags,
        parent,
        std::array<size_t, 2>{{v_id, cache.v2_id}});
    for (const auto& pair : cache.opp_v_fattr) {
        size_t opp_v_id = pair.first;

        Tuple ftup_1 = tuple_from_simplex(simplex::Face(cache.v1_id, v_id, opp_v_id));
        size_t f1_id = ftup_1.fid(*this);
        restore_edge(tuple_from_edge(cache.v1_id, v_id, f1_id).eid(*this), half1);

        Tuple ftup_2 = tuple_from_simplex(simplex::Face(cache.v2_id, v_id, opp_v_id));
        size_t f2_id = ftup_2.fid(*this);
        restore_edge(tuple_from_edge(cache.v2_id, v_id, f2_id).eid(*this), half2);

        break;
    }

    // per existing edge attributes
    for (const auto& pair : cache.existing_eattr) {
        size_t e_id = edge_id_from_simplex(pair.first);
        restore_edge(e_id, pair.second);
    }

    // new edges and faces
    for (const auto& pair : cache.opp_v_fattr) {
        size_t opp_v_id = pair.first;
        const FaceSnapshot2d& f_attr = pair.second;

        size_t f1_id = tuple_from_simplex(simplex::Face(cache.v1_id, v_id, opp_v_id)).fid(*this);
        restore_face(f1_id, f_attr);
        size_t f2_id = tuple_from_simplex(simplex::Face(cache.v2_id, v_id, opp_v_id)).fid(*this);
        restore_face(f2_id, f_attr);
        size_t new_e_id = edge_id_from_simplex(simplex::Edge(opp_v_id, v_id));
        // Brand-new edge on a possibly recycled slot: reset both records before writing what is
        // meant. A slot freed by a dead region edge otherwise keeps its m_is_surface_fs and
        // class, and the cross edge is born a phantom region boundary -- tracked, contained by
        // nothing, and poisoning m_is_on_region on every vertex a later split of it creates.
        m_edge_attribute[new_e_id].reset();
        m_edge_extra[new_e_id] = EdgeExtra2d();
        m_edge_extra[new_e_id].label = f_attr.extra.label;
    }
    // The grow loop's remesh insertions: recorded once invariants() passes (m_grow_spacing).
    if (m_grow_spacing.on && m_edge_split_mode == EdgeSplitMode::Midpoint) {
        m_grow_spacing.pending = true;
        m_grow_spacing.at = m_vertex_attribute[v_id].m_posf;
    }
    // The grow loop (EXPERIMENTAL_t_ops_grow) keeps the state the engine's rules read, as the
    // engine's split writes it: the new vertex on the input complex iff its label is 1
    // (mark_input_complex_vertices()), and each new triangle's stored quality
    // (TriOptimizerMesh::split_edge_after()); the copies above carry none of the first and the
    // parent's second. As 3D's (TopoOffsetTetMesh::marching_split_edge_after()). MEASURED (the
    // 65 2D cases, before it): vertices of I with the flag unset where R3 starts, summed over the
    // rounds, in dd_c 106, dd_c_in 140, dd_regions 100, dd_regions_in 33, dd_d and dd_d_in 4 each
    // (none made by R3a, whose split is the engine's); this split in the quality step left 60
    // triangles with a stale stored quality. With it: none, and the outputs of the loop with R3's
    // own passes are byte-identical to the loop's without it.
    if (m_offset_params.t_ops_grow) {
        m_vertex_extra[v_id].m_is_on_input = m_vertex_extra[v_id].label == 1;
        for (const Tuple& f : get_one_ring_tris_for_vertex(t.switch_vertex(*this))) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
    }

    return true;
}


bool TopoOffsetTriMesh::split_face_before(const Tuple& t)
{
    auto& cache = face_split_cache.local();
    cache.existing_eattr.clear();

    // face id, retain attribute
    size_t f_id = t.fid(*this);
    cache.split_fattr = face_snapshot(f_id);

    // vertices (new vertex attributes too)
    cache.v1_id = t.vid(*this);
    cache.v2_id = t.switch_vertex(*this).vid(*this);
    cache.v3_id = t.switch_edge(*this).switch_vertex(*this).vid(*this);
    Vector2d p1 = m_vertex_attribute[cache.v1_id].m_posf;
    Vector2d p2 = m_vertex_attribute[cache.v2_id].m_posf;
    Vector2d p3 = m_vertex_attribute[cache.v3_id].m_posf;
    cache.new_v_pos = (p1 + p2 + p3) / 3;
    cache.new_v_extra = VertexExtra2d();
    cache.new_v_extra.label = cache.split_fattr.extra.label;
    // A face's centroid is interior by construction, so it is on no region boundary and no
    // boundary tube: both defaults are the answer.

    // existing edges
    simplex::Edge e1(cache.v1_id, cache.v2_id);
    simplex::Edge e2(cache.v2_id, cache.v3_id);
    simplex::Edge e3(cache.v1_id, cache.v3_id);
    cache.existing_eattr[e1] = edge_snapshot(edge_id_from_simplex(e1));
    cache.existing_eattr[e2] = edge_snapshot(edge_id_from_simplex(e2));
    cache.existing_eattr[e3] = edge_snapshot(edge_id_from_simplex(e3));

    return true;
}


bool TopoOffsetTriMesh::split_face_after(const Tuple& t)
{
    if (!TriMesh::split_face_after(t)) {
        return false;
    }

    auto& cache = face_split_cache.local();
    // The returned tuple sits on an edge of the original face, so the new vertex is across the
    // other edge at its vertex. See marching_split_edge_after() for why not the last vertex.
    const Tuple v_tuple = t.switch_edge(*this).switch_vertex(*this);
    const size_t v_id = v_tuple.vid(*this);
    m_vertex_extra[v_id] = cache.new_v_extra;
    // At the double centroid split_face_before() computed if it inverts no child, else at the
    // face's exact centroid, un-rounded (place_split_vertex()), as the march places its edge
    // splits. As in 3D (TopoOffsetTetMesh::split_face_after()).
    place_split_vertex(
        v_id,
        (m_vertex_attribute[cache.v1_id].pos() + m_vertex_attribute[cache.v2_id].pos() +
         m_vertex_attribute[cache.v3_id].pos()) /
            3,
        get_one_ring_tris_for_vertex(v_tuple),
        &cache.new_v_pos);
    // The engine's per-vertex state, as marching_split_edge_after() sets it: a face's interior is
    // on no wall and no tracked edge; the sizing scalar is the mean of the three corners'.
    {
        VertexAttributes& va = m_vertex_attribute[v_id];
        va.on_bbox_faces.clear();
        va.m_is_on_surface = false;
        va.m_sizing_scalar = (m_vertex_attribute[cache.v1_id].m_sizing_scalar +
                              m_vertex_attribute[cache.v2_id].m_sizing_scalar +
                              m_vertex_attribute[cache.v3_id].m_sizing_scalar) /
                             3;
        va.partition_id = m_vertex_attribute[cache.v1_id].partition_id;
        if (m_track_feature_points) {
            m_feature_point_attribute[v_id].m_feature_point_id = NO_FEATURE_POINT;
        }
    }

    // existing edges
    for (const auto& pair : cache.existing_eattr) {
        size_t e_id = edge_id_from_simplex(pair.first);
        restore_edge(e_id, pair.second);
    }

    // all internal edges and faces
    std::array<size_t, 3> vs = {{cache.v1_id, cache.v2_id, cache.v3_id}};
    for (int i = 0; i < 3; i++) {
        // edge -- a brand-new spoke on a possibly recycled slot; reset both records before
        // writing the label, same phantom-region hazard as in marching_split_edge_after().
        size_t e_id = edge_id_from_simplex(simplex::Edge(vs[i], v_id));
        m_edge_attribute[e_id].reset();
        m_edge_extra[e_id] = EdgeExtra2d();
        m_edge_extra[e_id].label = cache.split_fattr.extra.label;

        // face
        size_t f_id = tuple_from_simplex(simplex::Face(vs[i], vs[(i + 1) % 3], v_id)).fid(*this);
        restore_face(f_id, cache.split_fattr);
    }
    // The grow loop: as marching_split_edge_after().
    if (m_offset_params.t_ops_grow) {
        m_vertex_extra[v_id].m_is_on_input = m_vertex_extra[v_id].label == 1;
        for (const Tuple& f : get_one_ring_tris_for_vertex(v_tuple)) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
    }

    return true;
}

} // namespace wmtk::components::topological_offset
