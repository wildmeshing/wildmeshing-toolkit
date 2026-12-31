#include "EnvelopeTags.hpp"

#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/WindingNumber.hpp>

#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <queue>

namespace wmtk::components::simwild {

namespace {

/// The rows of input i, or all of them for i < 0.
MatrixXi rows_of(const InputRows& in, const int i)
{
    std::vector<Eigen::Index> rows;
    for (Eigen::Index r = 0; r < in.F.rows(); ++r) {
        if (i < 0 || in.input[size_t(r)] == size_t(i)) rows.push_back(r);
    }
    MatrixXi F(rows.size(), in.F.cols());
    for (size_t k = 0; k < rows.size(); ++k) F.row(k) = in.F.row(rows[k]);
    return F;
}

/// An envelope around (V, F), over F's own vertices only: it keeps a copy of those it is given.
std::unique_ptr<Envelope>
envelope_around(const MatrixXd& V, MatrixXi F, const double eps, const bool exact)
{
    std::vector<int> local(V.rows(), -1), used;
    for (int& v : F.reshaped()) {
        if (local[v] < 0) {
            local[v] = int(used.size());
            used.push_back(v);
        }
        v = local[v];
    }
    MatrixXd V_used(used.size(), V.cols());
    for (size_t k = 0; k < used.size(); ++k) V_used.row(k) = V.row(used[k]);
    auto envelope = std::make_unique<Envelope>(exact);
    envelope->init(V_used, F, eps);
    return envelope;
}

/// DIM vertices of a side, ascending.
template <int DIM>
std::array<int, DIM> side_of(const MatrixXi& cells, const Eigen::Index c, const int j)
{
    std::array<int, DIM> s;
    for (int k = 0; k < DIM; ++k) s[k] = cells(c, (j + 1 + k) % (DIM + 1));
    std::sort(s.begin(), s.end());
    return s;
}

/// keep_tags_in_envelopes() in DIM dimensions.
template <int DIM>
size_t keep_tags(
    MatrixSi& tags,
    const MatrixXd& V,
    const MatrixXi& cells,
    const InputRows& inserted,
    const InputRows& reference,
    const double eps,
    const bool exact,
    const bool per_input,
    const std::vector<bool>& open,
    const int num_threads)
{
    using Side = std::array<int, DIM>;
    const int n_inputs = int(tags.cols());

    MatrixXd centers = MatrixXd::Zero(cells.rows(), DIM);
    for (Eigen::Index c = 0; c < cells.rows(); ++c) {
        for (int j = 0; j <= DIM; ++j) centers.row(c) += V.row(cells(c, j)) / double(DIM + 1);
    }

    // Per input, its tags as they are, and the cells the simplified input disagrees with them on.
    const auto tagged_cells = [&](const int i) {
        std::vector<char> in(cells.rows(), 0);
        for (MatrixSi::InnerIterator it(tags, i); it; ++it) in[it.row()] = 1;
        return in;
    };
    std::vector<std::vector<int>> disputed(n_inputs);
    std::map<Side, std::array<int, 2>> sides; // of the disputed cells: the two cells at each
    for (int i = 0; i < n_inputs; ++i) {
        if (size_t(i) < open.size() && open[i]) continue;
        const MatrixXi F = rows_of(inserted, i);
        VectorXd W;
        if constexpr (DIM == 2) {
            utils::winding_number_2d(inserted.V, F, centers, W, num_threads);
        } else {
            utils::winding_number(inserted.V, F, centers, W, num_threads);
        }
        utils::orient_winding_number(W);
        const std::vector<char> in = tagged_cells(i);
        for (Eigen::Index c = 0; c < cells.rows(); ++c) {
            if (bool(in[c]) == utils::winding_number_inside(W[c])) continue;
            disputed[i].push_back(int(c));
            for (int j = 0; j <= DIM; ++j) {
                sides.try_emplace(side_of<DIM>(cells, c, j), std::array<int, 2>{{-1, -1}});
            }
        }
    }
    if (sides.empty()) return 0;
    for (Eigen::Index c = 0; c < cells.rows(); ++c) {
        for (int j = 0; j <= DIM; ++j) {
            const auto it = sides.find(side_of<DIM>(cells, c, j));
            if (it != sides.end()) it->second[it->second[0] < 0 ? 0 : 1] = int(c);
        }
    }

    std::vector<Eigen::Triplet<int>> changes;
    std::unique_ptr<Envelope> envelope;
    if (!per_input) envelope = envelope_around(reference.V, rows_of(reference, -1), eps, exact);
    for (int i = 0; i < n_inputs; ++i) {
        if (disputed[i].empty()) continue;
        if (per_input) {
            const MatrixXi F = rows_of(reference, i);
            if (F.rows() == 0) continue;
            envelope = envelope_around(reference.V, F, eps, exact);
        }
        const auto is_outside = [&](const Side& s) {
            std::array<Eigen::Matrix<double, DIM, 1>, DIM> p;
            for (int k = 0; k < DIM; ++k) p[k] = V.row(s[k]).transpose();
            return envelope->is_outside(p);
        };

        std::vector<char> in = tagged_cells(i);
        // Whether a cell may still change: it does once, to the simplified input's answer.
        std::vector<char> can_change(cells.rows(), 0);
        std::queue<int> queue;
        for (const int c : disputed[i]) {
            can_change[c] = 1;
            queue.push(c);
        }
        while (!queue.empty()) {
            const int c = queue.front();
            queue.pop();
            if (!can_change[c]) continue;
            std::array<int, DIM + 1> next; // the cell across each side, -1 for none
            bool outside = false;
            for (int j = 0; j <= DIM; ++j) {
                const Side s = side_of<DIM>(cells, c, j);
                const auto& at = sides.at(s);
                next[j] = at[0] == c ? at[1] : at[0];
                outside = outside || (next[j] >= 0 && in[next[j]] != in[c] && is_outside(s));
            }
            if (!outside) continue;
            can_change[c] = 0;
            in[c] = !in[c];
            changes.emplace_back(c, i, in[c] ? 1 : -1);
            // Its other sides may bound the region now.
            for (const int n : next) {
                if (n >= 0 && can_change[n]) queue.push(n);
            }
        }
    }
    if (!changes.empty()) {
        MatrixSi change(tags.rows(), tags.cols());
        change.setFromTriplets(changes.begin(), changes.end());
        tags += change;
        tags.prune(0);
        logger().info(
            "{} tags follow the simplified inputs: by the inputs as read, the boundary of their "
            "regions left the envelopes",
            changes.size());
    }
    return changes.size();
}

} // namespace

size_t keep_tags_in_envelopes(
    MatrixSi& tags,
    const MatrixXd& V,
    const MatrixXi& cells,
    const InputRows& inserted,
    const InputRows& reference,
    const double eps,
    const bool exact,
    const bool per_input,
    const std::vector<bool>& open,
    const int num_threads)
{
    // Only where every row's input is known.
    for (const InputRows* rows : {&inserted, &reference}) {
        if (rows->input.size() != size_t(rows->F.rows())) return 0;
    }
    if (V.cols() == 2) {
        return keep_tags<
            2>(tags, V, cells, inserted, reference, eps, exact, per_input, open, num_threads);
    }
    return keep_tags<
        3>(tags, V, cells, inserted, reference, eps, exact, per_input, open, num_threads);
}

} // namespace wmtk::components::simwild
