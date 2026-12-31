#pragma once

#include <wmtk/Types.hpp>

#include <cstddef>
#include <vector>

namespace wmtk::components::simwild {

/// The triangles (3D) or segments (2D) of several inputs in one mesh, row r of F of input
/// `input[r]`.
struct InputRows
{
    const MatrixXd& V;
    const MatrixXi& F;
    const std::vector<size_t>& input;
};

/**
 * @brief Keep the boundary of every input's region inside that input's envelope, where the
 * arrangement is of the simplified inputs and its cells are tagged by the inputs as read.
 *
 * The two disagree on the cells between an input and its simplification. That is mostly harmless,
 * and wanted where two regions share an interface: each has a simplified copy of it, and the input
 * as read leaves no cell between the copies to neither region or to both. But on a region about as
 * thin as the simplification's eps the boundary of the tagged cells can lie far from the input,
 * where nothing was inserted. The envelope check at load then rebuilt the envelope around it or,
 * when it passed by lying in another input's, the first split of such an edge stopped the run.
 *
 * So a cell the two disagree on takes the simplified input's answer where a side of it would
 * otherwise bound the region outside the envelope. Between two cells with that answer the boundary
 * is the simplified input, which is inside. No other cell changes.
 *
 * @param tags          per cell and input, 1 inside: by the inputs as read; corrected in place
 * @param V, cells      the arrangement: tets in 3D, triangles in 2D
 * @param inserted      the simplified inputs, which the arrangement is of
 * @param reference     what the optimizer's envelopes are around
 * @param eps           their width
 * @param exact         whether they are exact or sampled
 * @param per_input     each input held to its own envelope; false: all to one
 * @param open          per input, whether it encloses nothing by its type; empty: none is
 * @return the number of tags changed
 */
size_t keep_tags_in_envelopes(
    MatrixSi& tags,
    const MatrixXd& V,
    const MatrixXi& cells,
    const InputRows& inserted,
    const InputRows& reference,
    double eps,
    bool exact,
    bool per_input,
    const std::vector<bool>& open,
    int num_threads);

} // namespace wmtk::components::simwild
