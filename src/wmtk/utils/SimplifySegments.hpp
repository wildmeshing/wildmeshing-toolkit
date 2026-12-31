#pragma once

#include <wmtk/Types.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/history/History.hpp>

#include <cstddef>
#include <memory>
#include <vector>

namespace wmtk::utils {

/**
 * @brief Greedy shortest-segment simplification of a 2D segment network, constrained to an
 * envelope.
 *
 * The 1D counterpart of the input simplification tetwild runs before insertion (see
 * components/shortest_edge_collapse). It exists for the same reason: every input vertex
 * becomes a constrained vertex of the exact arrangement and then a surface vertex of the
 * initial mesh, and inputs are routinely far finer than the target edge length. Coarsening
 * them here, in 1D, is much cheaper than letting the 2D optimizer do it with rational
 * positions and per-triangle envelope queries -- and it shrinks the arrangement itself.
 *
 * Repeatedly collapses the shortest segment whose removal keeps every affected segment
 * inside `envelope`:
 *
 * - Open endpoints (valence < 2) are always frozen, whatever `use_link_condition` says.
 *   That mirrors the 3D ShortestEdgeCollapse, whose freeze_boundary() runs unconditionally:
 *   the envelope is one-sided (output inside envelope(input)) and so cannot see a curve
 *   eroding inwards from its own tip.
 * - Junctions (valence > 2) are frozen only when `use_link_condition` is set -- T/Y
 *   junctions and, because they have valence >= 4, any vertex shared between two different
 *   input curves.
 * - A segment with one frozen endpoint still collapses, onto the frozen vertex's exact
 *   position, so the junction geometry is preserved bit-exactly; only both-endpoints-frozen
 *   is rejected, because merging two frozen vertices has to move one of them. Same rule as
 *   the 3D ShortestEdgeCollapse. Rejecting whenever *either* endpoint is frozen would
 *   strand one un-collapsible vertex on every chain between two frozen ones -- twice the
 *   segments on a network of short chains.
 * - Otherwise the two endpoints merge at their midpoint, as in 3D.
 * - Segments that become degenerate or duplicated abort the collapse when
 *   `use_link_condition` is set, and are simply dropped when it is not -- the 2D
 *   counterpart of 3D collapses that would create a non-manifold edge or vertex.
 *
 * Serial and deterministic: the queue is keyed on (squared length, segment id), so equal
 * lengths never leave the order to chance.
 *
 * @param[in,out] V  Nx2 vertex positions; compacted in place
 * @param[in,out] E  Mx2 segment endpoint indices; compacted in place
 * @param envelope   must already be initialised around the *input* (V, E) with the desired
 *                   thickness -- the caller owns that choice
 * @param use_link_condition  freeze junctions and veto degenerate/duplicated results, so the
 *                   simplification cannot change the topology of the curve network. When
 *                   false the network simplifies much further on dirty inputs, at the cost
 *                   of merging junctions and separate curves that pass within the envelope.
 * @param[out] surviving_edges  optional: for each row of the compacted E, its row index in
 *                   the E that was passed in. A collapse rewires segments but never creates
 *                   one, so this is exactly the surviving rows in ascending order -- which
 *                   is what lets a caller carry per-segment labels (which input curve a
 *                   segment came from) across the simplification.
 * @param[out] collapses  optional: every collapse as a history edit on the rows of the V and E
 *                   passed in (history::EditKind::collapse_edge, {drop, keep}, with keep's new
 *                   position if it moved), in the order they were made. The compaction is not
 *                   among them: surviving_vertices and surviving_edges describe it.
 * @param[out] surviving_vertices  optional: for each row of the compacted V, its row in the V
 *                   that was passed in.
 * @param segment_envelopes  optional, per row of the E passed in: the envelope that segment is
 *                   held to instead of `envelope`. A collapse rewires segments but never
 *                   creates one, so a segment keeps its own through every collapse. With
 *                   several inputs, its own input's (input_segment_envelopes()), as the 3D
 *                   ShortestEdgeCollapse holds each face to its own input's: the optimizer
 *                   after holds each segment to its own input, so one the simplification lets
 *                   drift onto another input starts there outside.
 * @param cover_eps  positive: refuse a collapse that leaves a part of the input farther than this
 *                   from the curves (InputCover), so that no input is lost. 0: not asked.
 * @return the number of vertices removed
 */
size_t simplify_segments(
    MatrixXd& V,
    MatrixXi& E,
    const Envelope& envelope,
    bool use_link_condition = true,
    std::vector<int>* surviving_edges = nullptr,
    std::vector<history::Edit>* collapses = nullptr,
    std::vector<int>* surviving_vertices = nullptr,
    const std::vector<std::shared_ptr<Envelope>>* segment_envelopes = nullptr,
    double cover_eps = 0);

/**
 * @brief Per row of E, its own input's envelope -- around that input's rows of (V, E) alone, at
 * `eps` and with the exact predicate when `exact` -- for simplify_segments()'s
 * segment_envelopes. `segment_input`: per row of E, the input it came from. Empty when the
 * rows are of fewer than two inputs, or segment_input is not one entry per row: the one
 * envelope around (V, E) is then already each row's own.
 */
std::vector<std::shared_ptr<Envelope>> input_segment_envelopes(
    const MatrixXd& V,
    const MatrixXi& E,
    const std::vector<int>& segment_input,
    double eps,
    bool exact);

} // namespace wmtk::utils
