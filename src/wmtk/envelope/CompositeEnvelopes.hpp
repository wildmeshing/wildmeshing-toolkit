#pragma once

#include <wmtk/SurfaceTagAttributes.h>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/utils/Logger.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <utility>
#include <vector>

namespace wmtk {

/**
 * Containment-only composites over several envelopes, in both dimensions.
 *
 * Both classes override exactly the four virtual queries of wmtk::Envelope --
 * is_outside(triangle3), is_outside(point3), is_outside(segment2) and is_outside(point2) --
 * which are the only calls the containment paths make.
 *
 * Both construct their base in sampled mode, use_exact = false: the value the base's default
 * constructor gave them before the default became exact. The flag is inert here -- a composite
 * is never init()ed and nothing reads use_exact off one -- so this only keeps the change of
 * default from changing anything.
 *
 * A composite must never reach a caller of the non-virtual Envelope queries:
 * nearest_point, nearest_point_feature, squared_distance, or the edge/2D is_outside overloads.
 * Those bind statically to the base subobject, whose BVH was never built, and dereference null.
 * Such callers are fed by smoothing_energy_envelope(), and that hook returns a single real member
 * envelope by contract -- the most-violated one for a junction vertex -- never a composite.
 *
 * Moved here from topological_offset, which built them for its per-tag tubes, when tetwild and
 * triwild began holding each tracked simplex to the envelopes of its own inputs (InputEnvelopes
 * below).
 */

/// Inside means inside every member: the tube intersection. This is what pins a junction simplex
/// to the junction, within eps of each boundary it lies on, and what holds a wire or isolated
/// point of the input complex in place, since those only arise where two or more selected tags
/// meet.
class IntersectionEnvelope final : public Envelope
{
public:
    explicit IntersectionEnvelope(std::vector<std::shared_ptr<Envelope>> members)
        : Envelope(/*exact=*/false)
        , m_members(std::move(members))
    {
        // A caller asks the exact-position queries of an envelope with zero_width set; any
        // zero-width member needs them, and the others round them (see Envelope::zero_width).
        for (const auto& e : m_members) zero_width = zero_width || e->zero_width;
    }

    bool is_outside(const std::array<Eigen::Vector3d, 3>& tris) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside(tris)) return true;
        }
        return false;
    }

    bool is_outside(const Eigen::Vector3d& pts) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside(pts)) return true;
        }
        return false;
    }

    bool is_outside(const std::array<Eigen::Vector2d, 2>& edge) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside(edge)) return true;
        }
        return false;
    }

    bool is_outside(const Eigen::Vector2d& pts) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside(pts)) return true;
        }
        return false;
    }

    bool is_outside_exact(const std::array<Vector3r, 3>& tri) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside_exact(tri)) return true;
        }
        return false;
    }
    bool is_outside_exact(const Vector3r& p) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside_exact(p)) return true;
        }
        return false;
    }
    bool is_outside_exact(const std::array<Vector2r, 2>& edge) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside_exact(edge)) return true;
        }
        return false;
    }
    bool is_outside_exact(const Vector2r& p) const override
    {
        for (const auto& e : m_members) {
            if (e->is_outside_exact(p)) return true;
        }
        return false;
    }

    const std::vector<std::shared_ptr<Envelope>>& members() const { return m_members; }

private:
    std::vector<std::shared_ptr<Envelope>> m_members;
};

/// Inside means inside any member: the tube union. Assigned to the inherited m_envelope, so the
/// shared engine's "may this surface vertex land on a non-surface position" point check keeps its
/// semantics with no changes there.
class UnionEnvelope final : public Envelope
{
public:
    explicit UnionEnvelope(std::vector<std::shared_ptr<Envelope>> members)
        : Envelope(/*exact=*/false)
        , m_members(std::move(members))
    {
        // A caller asks the exact-position queries of an envelope with zero_width set; any
        // zero-width member needs them, and the others round them (see Envelope::zero_width).
        for (const auto& e : m_members) zero_width = zero_width || e->zero_width;
    }

    bool is_outside(const std::array<Eigen::Vector3d, 3>& tris) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside(tris)) return false;
        }
        return true;
    }

    bool is_outside(const Eigen::Vector3d& pts) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside(pts)) return false;
        }
        return true;
    }

    bool is_outside(const std::array<Eigen::Vector2d, 2>& edge) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside(edge)) return false;
        }
        return true;
    }

    bool is_outside(const Eigen::Vector2d& pts) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside(pts)) return false;
        }
        return true;
    }
    bool is_outside_exact(const std::array<Vector3r, 3>& tri) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside_exact(tri)) return false;
        }
        return true;
    }
    bool is_outside_exact(const Vector3r& p) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside_exact(p)) return false;
        }
        return true;
    }
    bool is_outside_exact(const std::array<Vector2r, 2>& edge) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside_exact(edge)) return false;
        }
        return true;
    }
    bool is_outside_exact(const Vector2r& p) const override
    {
        for (const auto& e : m_members) {
            if (!e->is_outside_exact(p)) return false;
        }
        return true;
    }

private:
    std::vector<std::shared_ptr<Envelope>> m_members;
};

/**
 * @brief One envelope per input, and the containment and the pull of an INPUT SET (bit i =
 * input i; see SurfaceTagAttributes::labels()).
 *
 * The invariant it serves: a tracked simplex stays within eps of every input in its set.
 * containment() is therefore that input's own envelope for a one-input set, and the
 * IntersectionEnvelope over the set's members for a larger one -- containment only, by the
 * contract above. pull() is the real member envelope a vertex is drawn toward, the set's
 * most-violated member at the vertex's position, as topological_offset pulls a junction vertex:
 * the containment check then enforces the whole set, one real envelope pulls at a time.
 *
 * An empty set has no containment: a tracked simplex carrying one is an insertion or
 * propagation defect, and throws rather than being held by some envelope it never covered.
 */
class InputEnvelopes
{
public:
    /// Member i is input i's envelope; null for an input no tracked simplex can cover (one with
    /// no triangle). Not while the operations run: it drops the intersections built so far.
    void set(std::vector<std::shared_ptr<Envelope>> members)
    {
        if (members.size() > size_t(0xFFFF) + 1) {
            log_and_throw_error(
                "{} inputs; a label id (LabelId) holds at most 65536",
                members.size());
        }
        m_members = std::move(members);
        m_intersections.clear();
    }

    size_t size() const { return m_members.size(); }
    bool empty() const { return m_members.empty(); }
    const std::shared_ptr<Envelope>& member(size_t i) const { return m_members[i]; }

    std::shared_ptr<Envelope> containment(const LabelIds& set) const
    {
        check(set);
        if (set.count() == 1) return m_members[set.lowest()];
        // Read-mostly: a set's intersection is built once, then every check only looks it up,
        // concurrently. An exclusive lock on every lookup serialized the operations' threads.
        {
            std::shared_lock<std::shared_mutex> lock(m_mutex);
            const auto it = m_intersections.find(set);
            if (it != m_intersections.end()) return it->second;
        }
        std::unique_lock<std::shared_mutex> lock(m_mutex);
        std::shared_ptr<Envelope>& e = m_intersections[set];
        if (!e) {
            std::vector<std::shared_ptr<Envelope>> members;
            for (size_t i = 0; i < m_members.size(); ++i) {
                if (set.contains(LabelId(i))) members.push_back(m_members[i]);
            }
            e = std::make_shared<IntersectionEnvelope>(std::move(members));
        }
        return e;
    }

    /// The member of `set` farthest from `p` (Vector2d or Vector3d). Ties go to the lower input.
    template <typename Point>
    std::shared_ptr<Envelope> pull(const LabelIds& set, const Point& p) const
    {
        check(set);
        if (set.count() == 1) return m_members[set.lowest()];
        std::shared_ptr<Envelope> best;
        double worst = -1.;
        for (size_t i = 0; i < m_members.size(); ++i) {
            if (!set.contains(LabelId(i))) continue;
            const double d2 = m_members[i]->squared_distance(p);
            if (d2 > worst) {
                worst = d2;
                best = m_members[i];
            }
        }
        return best;
    }

private:
    void check(const LabelIds& set) const
    {
        if (set.none()) {
            log_and_throw_error(
                "a tracked simplex has no labels: the insertion or an operation did not carry "
                "them");
        }
        for (const LabelId l : set) {
            if (size_t(l) >= m_members.size()) {
                log_and_throw_error(
                    "label {} has no envelope: only {} labels have one",
                    l,
                    m_members.size());
            }
        }
    }

    std::vector<std::shared_ptr<Envelope>> m_members;
    /// Built on first use, under the mutex: the operations ask concurrently.
    mutable std::map<LabelIds, std::shared_ptr<Envelope>> m_intersections;
    mutable std::shared_mutex m_mutex;
};

} // namespace wmtk
