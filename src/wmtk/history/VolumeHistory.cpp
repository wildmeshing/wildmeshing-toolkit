#include "VolumeHistory.hpp"
#include "BinaryIO.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>

namespace wmtk::history {

namespace {

// Layout (version 4). Counts and ids are unsigned LEB128 varints, a position three f64, a tag a
// zigzag varint, a surface vertex its id plus one (0: none). A vertex not rounded yet has its
// exact position after its position: a low part, three more f64, the exact position being the
// two's double-double sum (what 106 bits hold), or else three rationals, each a sign byte (0:
// zero, 1: positive, 2: negative) and, unless zero, its numerator's and its denominator's
// magnitudes as a count of bytes and the bytes, most significant first (round_exact_to_dd()
// keeps rationals only where 106 bits would flatten or turn over a tet). Version 3 is version
// 4 without rationals (low parts only, flag 8; a moved vertex tagged local id << 1 | low);
// version 2 has neither. Both are read still.
//
//   "WMTKVOLH" u32 version
//   surface_edit_offset
//   u8 1 if the surface history's key follows, then its edits and u64 hash; else 0
//   n_regions, then per region: n_tags, its tags
//   n_tag_names, then per name: the tag, its length, its bytes
//   n_edits, then per edit, in the order recorded (a reader sorts them by first_edit):
//       u8 op, first_edit, n_edits
//       n_vertices, then per vertex: its id (zigzag, as the difference from the previous
//           vertex's id; the first's from 0), u8 flags, and what the flags say follows --
//           1: its position (else the last one written for the id),
//           2: its surface vertex before (else the last one written for the id, none at first),
//           4: its surface vertex after (else the one before),
//           8 (with 1): its exact position, as a low part after the position,
//           16 (with 1, not with 8): its exact position, as rationals after the position
//       n_moved, then per moved vertex: local id << 2 | how its exact position follows (0: none,
//           its position a double; 1: a low part; 2: rationals), its position, then that
//       n_tets, then per tet: 4 local ids, region
//       n_op_vertices, their local ids
//       u8 derived: 1 for a collapse whose tets after are its tets before, those with the removed
//           vertex gone and the removed vertex renamed the kept one elsewhere (in place, same
//           region): nothing more; else
//       n_removed, the indices of the tets removed
//       n_added, then per added tet: 4 local ids, region
// A vertex's surface vertex after an edit is what the next edit takes as its last one.
constexpr char kMagic[8] = {'W', 'M', 'T', 'K', 'V', 'O', 'L', 'H'};
constexpr uint32_t kVersion = 4;
/// The oldest version read.
constexpr uint32_t kOldestVersion = 2;

using detail::Reader;
using detail::unzigzag;
using detail::Writer;
using detail::zigzag;

uint64_t plus_one(const uint64_t v)
{
    return v == kNoVertex ? 0 : v + 1;
}

uint64_t minus_one(const uint64_t v)
{
    return v == 0 ? kNoVertex : v - 1;
}

/// A tet by its vertices, sorted: the same tet whatever its orientation.
std::array<size_t, 4> key_of(std::array<size_t, 4> t)
{
    std::sort(t.begin(), t.end());
    return t;
}

/// What a vertex was last written as.
struct Known
{
    Eigen::Vector3d position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    std::optional<ExactPoint> exact;
    uint64_t surface = kNoVertex;
    bool written = false;
};

void put_magnitude(Writer& w, mpz_srcptr z)
{
    std::vector<char> buf((mpz_sizeinbase(z, 2) + 7) / 8 + 1);
    size_t n = 0;
    mpz_export(buf.data(), &n, 1, 1, 1, 0, z);
    w.varint(n);
    w.bytes(buf.data(), n);
}

void put_exact(Writer& w, const ExactPoint& p)
{
    for (const Rational& q : p) {
        const int s = mpq_sgn(q.value);
        w.byte(s == 0 ? 0 : (s > 0 ? 1 : 2));
        if (s == 0) continue;
        put_magnitude(w, mpq_numref(q.value));
        put_magnitude(w, mpq_denref(q.value));
    }
}

ExactPoint get_exact(Reader& r)
{
    ExactPoint p;
    for (Rational& q : p) {
        const uint8_t s = r.byte();
        if (s > 2) r.corrupt();
        if (s == 0) {
            q = Rational(0.);
            continue;
        }
        // both magnitudes read before any is made, so a damaged file leaks nothing
        std::array<std::vector<char>, 2> buf;
        for (auto& b : buf) {
            b.resize(r.count());
            r.bytes(b.data(), b.size());
            // no leading zero byte: a magnitude is written in as few bytes as it takes
            if (b.empty() || b[0] == 0) r.corrupt();
        }
        mpz_t num, den;
        mpz_init(num);
        mpz_init(den);
        mpz_import(num, buf[0].size(), 1, 1, 1, 0, buf[0].data());
        mpz_import(den, buf[1].size(), 1, 1, 1, 0, buf[1].data());
        if (s == 2) mpz_neg(num, num);
        mpq_set_num(q.value, num);
        mpq_set_den(q.value, den);
        mpq_canonicalize(q.value);
        mpz_clear(num);
        mpz_clear(den);
    }
    return p;
}

/// x's low part with respect to its double p, if x is exactly p plus a double in each coordinate.
std::optional<Eigen::Vector3d> low_part(const ExactPoint& x, const Eigen::Vector3d& p)
{
    Eigen::Vector3d lo;
    for (int k = 0; k < 3; ++k) {
        const Rational r = x[k] - Rational(p[k]);
        lo[k] = r.to_double();
        if (!std::isfinite(lo[k]) || !(Rational(lo[k]) == r)) return std::nullopt;
    }
    return lo;
}

ExactPoint with_low(const Eigen::Vector3d& p, const Eigen::Vector3d& lo)
{
    return {
        {Rational(p[0]) + Rational(lo[0]),
         Rational(p[1]) + Rational(lo[1]),
         Rational(p[2]) + Rational(lo[2])}};
}

/// The exact position x of a vertex at the double p, written as flag 8 (a low part) or 16
/// (rationals): 0 for none.
uint8_t put_exact_after(
    Writer& w,
    const std::optional<ExactPoint>& x,
    const Eigen::Vector3d& p,
    const bool write)
{
    if (!x) return 0;
    if (const auto lo = low_part(*x, p)) {
        if (write) w.position(*lo);
        return 8;
    }
    if (write) put_exact(w, *x);
    return 16;
}

/// x's low part with respect to its double p, rounded to a double: x is p plus it to 106 bits.
Eigen::Vector3d rounded_low(const ExactPoint& x, const Eigen::Vector3d& p)
{
    Eigen::Vector3d lo;
    for (int k = 0; k < 3; ++k) lo[k] = (x[k] - Rational(p[k])).to_double();
    return lo;
}

/// Local vertex v's exact position before the edit: its rationals, else its double-double sum
/// where it has a low part (an edit put together with low parts only), else none.
std::optional<ExactPoint> exact_before(const VolumeEdit& e, const uint32_t v)
{
    if (const auto it = e.exact.find(v); it != e.exact.end()) return it->second;
    const Eigen::Vector3d lo = e.low(v);
    if (!lo.isZero(0)) return with_low(e.positions[v], lo);
    return std::nullopt;
}

/// The same for where the edit's m-th move takes its vertex.
std::optional<ExactPoint> exact_moved(const VolumeEdit& e, const size_t m)
{
    const auto& [v, x] = e.moved[m];
    if (const auto it = e.moved_exact.find(v); it != e.moved_exact.end()) return it->second;
    if (m < e.moved_lo.size() && !e.moved_lo[m].isZero(0)) return with_low(x, e.moved_lo[m]);
    return std::nullopt;
}

/// Sets e's low parts (positions_lo, moved_lo) from its exact positions: each exact position
/// rounded to 106 bits, as the double-double code of the maps takes it. Empty when all zero.
void fill_low(VolumeEdit& e)
{
    const auto all_zero = [](const std::vector<Eigen::Vector3d>& v) {
        return std::all_of(v.begin(), v.end(), [](const auto& x) { return x.isZero(0); });
    };
    e.positions_lo.assign(e.positions.size(), Eigen::Vector3d::Zero());
    for (const auto& [v, x] : e.exact) e.positions_lo[v] = rounded_low(x, e.positions[v]);
    if (all_zero(e.positions_lo)) e.positions_lo.clear();
    e.moved_lo.assign(e.moved.size(), Eigen::Vector3d::Zero());
    for (size_t m = 0; m < e.moved.size(); ++m) {
        const auto it = e.moved_exact.find(e.moved[m].first);
        if (it != e.moved_exact.end()) e.moved_lo[m] = rounded_low(it->second, e.moved[m].second);
    }
    if (all_zero(e.moved_lo)) e.moved_lo.clear();
}

bool same_exact(const std::optional<ExactPoint>& a, const std::optional<ExactPoint>& b)
{
    if (a.has_value() != b.has_value()) return false;
    if (!a) return true;
    for (int k = 0; k < 3; ++k) {
        if (!((*a)[k] == (*b)[k])) return false;
    }
    return true;
}

std::optional<ExactPoint> exact_of(const std::map<uint32_t, ExactPoint>& m, const uint32_t v)
{
    const auto it = m.find(v);
    if (it == m.end()) return std::nullopt;
    return it->second;
}

/// A collapse's tets removed and added, from its tets before alone: those holding the removed
/// vertex go; of them, the ones without the kept vertex come back with it in the removed one's
/// place, in the same region.
void derive_collapse(VolumeEdit& e)
{
    const uint32_t i = e.op_vertices[0], j = e.op_vertices[1];
    e.removed.clear();
    e.added.clear();
    e.added_regions.clear();
    for (size_t k = 0; k < e.tets.size(); ++k) {
        const auto& t = e.tets[k];
        if (std::find(t.begin(), t.end(), i) == t.end()) continue;
        e.removed.push_back(uint32_t(k));
        if (std::find(t.begin(), t.end(), j) != t.end()) continue;
        std::array<uint32_t, 4> a = t;
        std::replace(a.begin(), a.end(), i, j);
        e.added.push_back(a);
        e.added_regions.push_back(e.regions[k]);
    }
}

/// Whether e's tets after are what derive_collapse() gives.
bool derivable(const VolumeEdit& e)
{
    if (e.op != VolumeOp::collapse || e.op_vertices.size() != 2) return false;
    VolumeEdit d = e;
    derive_collapse(d);
    if (d.removed != e.removed || d.added_regions.size() != e.added_regions.size()) return false;
    // the same tets, by vertex set, with the same regions
    std::map<std::array<uint32_t, 4>, uint32_t> want, got;
    const auto key = [](std::array<uint32_t, 4> t) {
        std::sort(t.begin(), t.end());
        return t;
    };
    for (size_t k = 0; k < e.added.size(); ++k) want[key(e.added[k])] = e.added_regions[k];
    for (size_t k = 0; k < d.added.size(); ++k) got[key(d.added[k])] = d.added_regions[k];
    return want == got;
}

/// What makes e unlike an edit a recorder makes, if anything: nothing a volume map could not
/// take -- local ids in range and a vertex id each, positions that are numbers, tets of four
/// vertices in the regions there are, a collapse of two vertices that removes tets, a swap that
/// removes and adds some, a move of one vertex that changes no tet.
const char* malformed(const VolumeEdit& e, const size_t n_regions)
{
    const size_t nv = e.positions.size();
    if (e.n_edits == 0) return "makes no surface edit";
    if (e.n_edits > std::numeric_limits<uint64_t>::max() - e.first_edit) {
        return "names surface edits past the last there can be";
    }
    if (e.surface_before.size() != nv || e.surface_after.size() != nv) {
        return "has not one surface vertex before and after per vertex";
    }
    if (!e.vertices.empty()) {
        if (e.vertices.size() != nv) return "has not one id per vertex";
        std::vector<uint64_t> ids = e.vertices;
        std::sort(ids.begin(), ids.end());
        if (std::adjacent_find(ids.begin(), ids.end()) != ids.end()) return "repeats a vertex";
    }
    for (const auto& x : e.positions) {
        if (!x.allFinite()) return "has a position that is not a number";
    }
    if (!e.positions_lo.empty() && e.positions_lo.size() != nv) {
        return "has low parts for a different number of positions";
    }
    if (!e.moved_lo.empty() && e.moved_lo.size() != e.moved.size()) {
        return "has low parts for a different number of moves";
    }
    for (const auto& x : e.positions_lo) {
        if (!x.allFinite()) return "has a low part that is not a number";
    }
    for (const auto& x : e.moved_lo) {
        if (!x.allFinite()) return "has a low part that is not a number";
    }
    for (const auto& [v, x] : e.moved) {
        if (v >= nv) return "moves a vertex it does not have";
        if (!x.allFinite()) return "moves a vertex to a position that is not a number";
    }
    for (const auto& [v, x] : e.exact) {
        if (v >= nv) return "has an exact position of a vertex it does not have";
    }
    for (const auto& [v, x] : e.moved_exact) {
        const bool moves = std::any_of(e.moved.begin(), e.moved.end(), [target = v](const auto& m) {
            return m.first == target;
        });
        if (!moves) return "has an exact position for a vertex it does not move";
    }
    const auto bad_tet = [nv](const std::array<uint32_t, 4>& t) {
        for (int a = 0; a < 4; ++a) {
            if (t[a] >= nv) return true;
            for (int b = 0; b < a; ++b) {
                if (t[a] == t[b]) return true;
            }
        }
        return false;
    };
    if (e.regions.size() != e.tets.size()) return "has not one region per tet";
    if (e.added_regions.size() != e.added.size()) return "has not one region per tet added";
    for (const auto& t : e.tets) {
        if (bad_tet(t)) return "has a tet that is not four of its vertices";
    }
    for (const auto& t : e.added) {
        if (bad_tet(t)) return "adds a tet that is not four of its vertices";
    }
    for (const uint32_t r : e.regions) {
        if (r >= n_regions) return "has a tet in a region there is not";
    }
    for (const uint32_t r : e.added_regions) {
        if (r >= n_regions) return "adds a tet in a region there is not";
    }
    std::vector<char> gone(e.tets.size(), 0);
    for (const uint32_t r : e.removed) {
        if (r >= e.tets.size()) return "removes a tet it does not have";
        if (gone[r]) return "removes a tet twice";
        gone[r] = 1;
    }
    for (const uint32_t v : e.op_vertices) {
        if (v >= nv) return "names an operation vertex it does not have";
    }
    switch (e.op) {
    case VolumeOp::collapse:
        if (e.op_vertices.size() != 2 || e.op_vertices[0] == e.op_vertices[1]) {
            return "is a collapse not of two vertices";
        }
        if (e.removed.empty()) return "is a collapse that removes no tet";
        break;
    case VolumeOp::smooth:
        if (e.op_vertices.size() != 1) return "is a move not of one vertex";
        if (!e.removed.empty() || !e.added.empty()) return "is a move that changes tets";
        break;
    case VolumeOp::swap_32:
    case VolumeOp::swap_44:
    case VolumeOp::swap_56:
    case VolumeOp::swap_23:
        if (e.removed.empty() || e.added.empty()) return "is a swap that removes or adds no tet";
        break;
    default: break;
    }
    return nullptr;
}

/// Encodes e, its vertices by `ids` (one per vertex), the ids of a file: numbered densely, in
/// the order they first appear (a reader checks it). `derived`: derivable(e).
void encode(
    Writer& w,
    const VolumeEdit& e,
    const std::vector<uint64_t>& ids,
    std::vector<Known>& known,
    const bool derived)
{
    w.byte(uint8_t(e.op));
    w.varint(e.first_edit);
    w.varint(e.n_edits);
    w.varint(e.positions.size());
    uint64_t previous = 0;
    for (size_t v = 0; v < e.positions.size(); ++v) {
        const uint64_t id = ids[v];
        if (id >= known.size()) known.resize(id + 1);
        Known& k = known[id];
        const std::optional<ExactPoint> ex = exact_before(e, uint32_t(v));
        uint8_t flags = 0;
        if (!k.written || k.position != e.positions[v] || !same_exact(k.exact, ex)) flags |= 1;
        if (flags & 1) flags |= put_exact_after(w, ex, e.positions[v], false);
        if (e.surface_before[v] != k.surface) flags |= 2;
        if (e.surface_after[v] != e.surface_before[v]) flags |= 4;
        w.varint(zigzag(int64_t(id) - int64_t(previous)));
        previous = id;
        w.byte(flags);
        if (flags & 1) w.position(e.positions[v]);
        if (flags & 24) put_exact_after(w, ex, e.positions[v], true);
        if (flags & 2) w.varint(plus_one(e.surface_before[v]));
        if (flags & 4) w.varint(plus_one(e.surface_after[v]));
        k.written = true;
        k.position = e.positions[v];
        k.exact = ex;
        k.surface = e.surface_after[v];
    }
    // a moved vertex is last where it moved to
    w.varint(e.moved.size());
    for (size_t m = 0; m < e.moved.size(); ++m) {
        const auto& [v, x] = e.moved[m];
        const std::optional<ExactPoint> ex = exact_moved(e, m);
        const uint8_t how = put_exact_after(w, ex, x, false);
        w.varint(uint64_t(v) << 2 | uint64_t(how == 8 ? 1 : how == 16 ? 2 : 0));
        w.position(x);
        put_exact_after(w, ex, x, true);
        known[ids[v]].position = x;
        known[ids[v]].exact = ex;
    }
    w.varint(e.tets.size());
    for (size_t k = 0; k < e.tets.size(); ++k) {
        for (const uint32_t v : e.tets[k]) w.varint(v);
        w.varint(e.regions[k]);
    }
    w.varint(e.op_vertices.size());
    for (const uint32_t v : e.op_vertices) w.varint(v);
    w.byte(derived ? 1 : 0);
    if (derived) return;
    w.varint(e.removed.size());
    for (const uint32_t r : e.removed) w.varint(r);
    w.varint(e.added.size());
    for (size_t k = 0; k < e.added.size(); ++k) {
        for (const uint32_t v : e.added[k]) w.varint(v);
        w.varint(e.added_regions[k]);
    }
}

VolumeEdit
decode(Reader& r, std::vector<Known>& known, const size_t n_regions, const uint32_t version)
{
    VolumeEdit e;
    const uint8_t op = r.byte();
    if (op > uint8_t(VolumeOp::smooth)) r.corrupt();
    e.op = VolumeOp(op);
    e.first_edit = r.varint();
    e.n_edits = r.varint();
    const uint64_t nv = r.count(2);
    int64_t previous = 0;
    for (uint64_t v = 0; v < nv; ++v) {
        // ids are dense, in the order they first appear: one not seen yet is the next
        const int64_t signed_id = previous + unzigzag(r.varint());
        if (signed_id < 0 || uint64_t(signed_id) > known.size()) r.corrupt();
        const uint64_t id = uint64_t(signed_id);
        previous = signed_id;
        if (id >= known.size()) known.resize(id + 1);
        Known& k = known[id];
        const uint8_t flags = r.byte();
        const uint8_t most = version >= 4 ? 31 : version >= 3 ? 15 : 7;
        if (flags > most || ((flags & 24) && !(flags & 1)) || (flags & 24) == 24) r.corrupt();
        if (flags & 1) {
            k.position = r.position();
            if (!k.position.allFinite()) r.corrupt();
            k.exact.reset();
        }
        if (flags & 8) {
            // a low part: the exact position is the double-double sum (none if it is zero)
            const Eigen::Vector3d lo = r.position();
            if (!lo.allFinite()) r.corrupt();
            if (!lo.isZero(0)) k.exact = with_low(k.position, lo);
        }
        if (flags & 16) k.exact = get_exact(r);
        if (!(flags & 1) && !k.written) r.corrupt();
        if (k.exact) e.exact[uint32_t(e.positions.size())] = *k.exact;
        const uint64_t before = (flags & 2) ? minus_one(r.varint()) : k.surface;
        const uint64_t after = (flags & 4) ? minus_one(r.varint()) : before;
        e.vertices.push_back(id);
        e.positions.push_back(k.position);
        e.surface_before.push_back(before);
        e.surface_after.push_back(after);
        k.written = true;
        k.surface = after;
    }
    const auto local = [&]() {
        const uint64_t v = r.varint();
        if (v >= nv) r.corrupt();
        return uint32_t(v);
    };
    const auto region = [&]() {
        const uint64_t g = r.varint();
        if (g >= n_regions) r.corrupt();
        return uint32_t(g);
    };
    e.moved.resize(r.count(25));
    for (auto& [v, x] : e.moved) {
        // version 4: local id << 2 | how (0 none, 1 low part, 2 rationals); 3: << 1 | low part
        const uint64_t tagged = r.varint();
        const int shift = version >= 4 ? 2 : version >= 3 ? 1 : 0;
        const uint64_t how = tagged & ((uint64_t(1) << shift) - 1);
        if (how > 2 || (tagged >> shift) >= nv) r.corrupt();
        v = uint32_t(tagged >> shift);
        x = r.position();
        if (!x.allFinite()) r.corrupt();
        std::optional<ExactPoint> ex;
        if (how == 1) {
            const Eigen::Vector3d lo = r.position();
            if (!lo.allFinite()) r.corrupt();
            if (!lo.isZero(0)) ex = with_low(x, lo);
        } else if (how == 2) {
            ex = get_exact(r);
        }
        if (ex) e.moved_exact[v] = *ex;
        known[e.vertices[v]].position = x;
        known[e.vertices[v]].exact = ex;
    }
    e.tets.resize(r.count(5));
    e.regions.resize(e.tets.size());
    for (size_t k = 0; k < e.tets.size(); ++k) {
        for (uint32_t& v : e.tets[k]) v = local();
        e.regions[k] = region();
    }
    e.op_vertices.resize(r.count());
    for (uint32_t& v : e.op_vertices) v = local();
    if (r.byte() == 1) {
        if (e.op != VolumeOp::collapse || e.op_vertices.size() != 2) r.corrupt();
        derive_collapse(e);
        return e;
    }
    e.removed.resize(r.count());
    for (uint32_t& t : e.removed) {
        t = uint32_t(r.varint());
        if (t >= e.tets.size()) r.corrupt();
    }
    e.added.resize(r.count(5));
    e.added_regions.resize(e.added.size());
    for (size_t k = 0; k < e.added.size(); ++k) {
        for (uint32_t& v : e.added[k]) v = local();
        e.added_regions[k] = region();
    }
    return e;
}

void write_header(
    Writer& w,
    const uint64_t offset,
    const std::optional<SurfaceKey>& surface,
    const std::vector<std::vector<int64_t>>& regions,
    const std::map<int64_t, std::string>& tag_names,
    const size_t n_edits)
{
    w.bytes(kMagic, sizeof(kMagic));
    w.put(kVersion);
    w.varint(offset);
    w.put(uint8_t(surface ? 1 : 0));
    if (surface) {
        w.varint(surface->edits);
        w.put(surface->hash);
    }
    w.varint(regions.size());
    for (const auto& r : regions) {
        w.varint(r.size());
        for (const int64_t t : r) w.varint(zigzag(t));
    }
    w.varint(tag_names.size());
    for (const auto& [t, name] : tag_names) {
        w.varint(zigzag(t));
        w.varint(name.size());
        w.bytes(name.data(), name.size());
    }
    w.varint(n_edits);
}

/// The edits of a buffer, decoded, sorted by surface edit; `name` for the messages.
std::vector<VolumeEdit> decode_all(
    const uint8_t* p,
    const uint8_t* end,
    const size_t n,
    const size_t n_regions,
    const std::string& name,
    const uint32_t version)
{
    Reader r(p, end, "volume history", name);
    std::vector<Known> known;
    std::vector<VolumeEdit> edits;
    edits.reserve(n);
    for (size_t k = 0; k < n; ++k) {
        edits.push_back(decode(r, known, n_regions, version));
        fill_low(edits.back());
        if (const char* why = malformed(edits.back(), n_regions)) {
            log_and_throw_error("volume history: {} is corrupt: edit {} {}", name, k, why);
        }
    }
    std::stable_sort(edits.begin(), edits.end(), [](const auto& a, const auto& b) {
        return a.first_edit < b.first_edit;
    });
    // each operation made surface edits of its own
    for (size_t k = 1; k < edits.size(); ++k) {
        if (edits[k].first_edit < edits[k - 1].first_edit + edits[k - 1].n_edits) {
            log_and_throw_error(
                "volume history: {} is corrupt: two operations made surface edit {}",
                name,
                edits[k].first_edit);
        }
    }
    return edits;
}

/// The volume history `bytes` hold; `name` for the messages: a file, or the bytes given.
VolumeHistory parse(const std::vector<uint8_t>& bytes, const std::string& name)
{
    if (!is_volume_history(bytes, name)) {
        log_and_throw_error("volume history: {} is not a volume history", name);
    }
    uint32_t version = 0;
    std::memcpy(&version, bytes.data() + sizeof(kMagic), sizeof(version));
    Reader r(
        bytes.data() + sizeof(kMagic) + 4,
        bytes.data() + bytes.size(),
        "volume history",
        name);
    VolumeHistory h;
    h.surface_edit_offset = r.varint();
    const uint8_t keyed = r.byte();
    if (keyed > 1) r.corrupt();
    if (keyed) {
        SurfaceKey key;
        key.edits = r.varint();
        key.hash = r.get<uint64_t>();
        h.surface = key;
    }
    h.regions.resize(r.count());
    for (auto& reg : h.regions) {
        reg.resize(r.count());
        for (int64_t& t : reg) t = unzigzag(r.varint());
    }
    for (uint64_t n = r.count(2); n > 0; --n) {
        const int64_t t = unzigzag(r.varint());
        h.tag_names[t] = r.string(r.count());
    }
    const uint64_t n = r.count(4);
    h.edits = decode_all(r.at(), bytes.data() + bytes.size(), n, h.regions.size(), name, version);
    return h;
}

/// What the messages call bytes given in memory.
const std::string kGiven = "the volume history given";

} // namespace

bool is_volume_history(const std::vector<uint8_t>& bytes, const std::string& name)
{
    if (bytes.size() < sizeof(kMagic) || std::memcmp(bytes.data(), kMagic, sizeof(kMagic)) != 0) {
        return false;
    }
    Reader r(bytes.data() + sizeof(kMagic), bytes.data() + bytes.size(), "volume history", name);
    const uint32_t version = r.get<uint32_t>();
    if (version < kOldestVersion || version > kVersion) {
        log_and_throw_error(
            "volume history: {} has version {}; this build reads versions {} to {} only, so the "
            "history has to be recorded again",
            name,
            version,
            kOldestVersion,
            kVersion);
    }
    return true;
}

SurfaceKey surface_key(const SurfaceHistory& h)
{
    // FNV-1a's multiply over 64-bit words, then a finalizer that spreads the last ones
    uint64_t x = 14695981039346656037ull;
    const auto mix = [&x](const uint64_t v) {
        x ^= v;
        x *= 1099511628211ull;
    };
    const auto mix_double = [&mix](const double d) {
        uint64_t bits;
        std::memcpy(&bits, &d, sizeof bits);
        mix(bits);
    };
    mix(h.vertices.size());
    mix(h.faces.size());
    for (const Edit& e : h.edits) {
        mix(uint64_t(e.kind));
        mix(e.v.size());
        for (const uint64_t v : e.v) mix(v);
        mix(e.faces.size());
        for (const uint64_t f : e.faces) mix(f);
        mix(e.moves.size());
        for (const VertexMove& m : e.moves) {
            mix(m.vid);
            for (int k = 0; k < 3; ++k) mix_double(m.pos[k]);
        }
    }
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdull;
    x ^= x >> 33;
    return {h.edits.size(), x};
}

std::vector<std::array<uint32_t, 4>> VolumeEdit::tets_after(
    std::vector<uint32_t>* regions_after) const
{
    std::vector<char> gone(tets.size(), 0);
    for (const uint32_t r : removed) gone[r] = 1;
    std::vector<std::array<uint32_t, 4>> out;
    if (regions_after) regions_after->clear();
    for (size_t k = 0; k < tets.size(); ++k) {
        if (gone[k]) continue;
        out.push_back(tets[k]);
        if (regions_after) regions_after->push_back(regions[k]);
    }
    for (size_t k = 0; k < added.size(); ++k) {
        out.push_back(added[k]);
        if (regions_after) regions_after->push_back(added_regions[k]);
    }
    return out;
}

std::vector<Eigen::Vector3d> VolumeEdit::positions_after() const
{
    std::vector<Eigen::Vector3d> p = positions;
    for (const auto& [v, x] : moved) p[v] = x;
    return p;
}

std::vector<Eigen::Vector3d> VolumeEdit::positions_after_lo() const
{
    std::vector<Eigen::Vector3d> p(positions.size(), Eigen::Vector3d::Zero());
    for (size_t v = 0; v < positions_lo.size() && v < p.size(); ++v) p[v] = positions_lo[v];
    for (size_t m = 0; m < moved.size(); ++m) {
        p[moved[m].first] =
            m < moved_lo.size() ? moved_lo[m] : Eigen::Vector3d(Eigen::Vector3d::Zero());
    }
    return p;
}

std::vector<ExactPoint> VolumeEdit::exact_positions() const
{
    std::vector<ExactPoint> p(positions.size());
    for (size_t v = 0; v < positions.size(); ++v) {
        if (const auto it = exact.find(uint32_t(v)); it != exact.end()) {
            p[v] = it->second;
        } else {
            for (int k = 0; k < 3; ++k) p[v][k] = Rational(positions[v][k]);
        }
    }
    return p;
}

std::vector<ExactPoint> VolumeEdit::exact_positions_after() const
{
    std::vector<ExactPoint> p = exact_positions();
    for (const auto& [v, x] : moved) {
        if (const auto it = moved_exact.find(v); it != moved_exact.end()) {
            p[v] = it->second;
        } else {
            for (int k = 0; k < 3; ++k) p[v][k] = Rational(x[k]);
        }
    }
    return p;
}

std::vector<uint8_t> VolumeHistory::to_bytes() const
{
    // The bytes number the vertices densely, in the order they first appear: the edits' own ids
    // are renumbered so, and an edit without them gets new ones.
    std::vector<uint8_t> body;
    Writer w(body);
    std::vector<Known> known;
    std::unordered_map<uint64_t, uint64_t> dense;
    uint64_t next = 0;
    std::vector<uint64_t> ids;
    for (size_t k = 0; k < edits.size(); ++k) {
        const VolumeEdit& e = edits[k];
        if (const char* why = malformed(e, regions.size())) {
            log_and_throw_error("volume history: cannot encode edit {}: it {}", k, why);
        }
        ids.clear();
        for (size_t v = 0; v < e.positions.size(); ++v) {
            if (e.vertices.empty()) {
                ids.push_back(next++);
                continue;
            }
            const auto [it, fresh] = dense.emplace(e.vertices[v], next);
            if (fresh) ++next;
            ids.push_back(it->second);
        }
        encode(w, e, ids, known, derivable(e));
    }
    std::vector<uint8_t> bytes;
    Writer out(bytes);
    write_header(out, surface_edit_offset, surface, regions, tag_names, edits.size());
    out.bytes(reinterpret_cast<const char*>(body.data()), body.size());
    return bytes;
}

VolumeHistory VolumeHistory::from_bytes(const std::vector<uint8_t>& bytes)
{
    return parse(bytes, kGiven);
}

void VolumeHistory::save(const std::string& path) const
{
    write_history(path, to_bytes());
}

VolumeHistory VolumeHistory::load(const std::string& path)
{
    return parse(read_history(path), path);
}

struct VolumeRecorder::Encoder
{
    std::vector<Known> known;
};

VolumeRecorder::VolumeRecorder()
    : m_encoder(std::make_unique<Encoder>())
{}

VolumeRecorder::~VolumeRecorder() = default;

uint32_t VolumeRecorder::region_of(const std::vector<int64_t>& t)
{
    const auto it = std::find(m_regions.begin(), m_regions.end(), t);
    if (it != m_regions.end()) return uint32_t(it - m_regions.begin());
    m_regions.push_back(t);
    return uint32_t(m_regions.size() - 1);
}

void VolumeRecorder::commit(
    const VolumeOp op,
    const std::array<size_t, 2> surface_edits,
    const std::vector<size_t>& op_vertices,
    const Capture& before,
    const Capture& after)
{
    if (surface_edits[1] <= surface_edits[0]) return; // the tracked surface did not change
    VolumeEdit e;
    e.op = op;
    e.first_edit = surface_edits[0];
    e.n_edits = surface_edits[1] - surface_edits[0];
    std::map<size_t, uint32_t> local;
    std::vector<size_t> mesh_vertex;
    // A captured vertex's exact position: its rationals, else its double-double sum where the
    // mesh gives a low part only.
    const auto exact_at = [](const Capture& c, const size_t k) -> std::optional<ExactPoint> {
        if (!c.exact.empty() && c.exact[k]) return c.exact[k];
        if (k < c.positions_lo.size() && !c.positions_lo[k].isZero(0)) {
            return with_low(c.positions[k], c.positions_lo[k]);
        }
        return std::nullopt;
    };
    for (size_t k = 0; k < before.vertices.size(); ++k) {
        local.emplace(before.vertices[k], uint32_t(e.positions.size()));
        mesh_vertex.push_back(before.vertices[k]);
        if (const auto ex = exact_at(before, k)) e.exact[uint32_t(e.positions.size())] = *ex;
        e.positions.push_back(before.positions[k]);
        e.surface_before.push_back(before.surface[k]);
        e.surface_after.push_back(kNoVertex);
    }
    for (size_t k = 0; k < after.vertices.size(); ++k) {
        const auto [it, fresh] = local.emplace(after.vertices[k], uint32_t(e.positions.size()));
        const std::optional<ExactPoint> ex = exact_at(after, k);
        if (fresh) { // a vertex only the tets after hold: it was not there before
            mesh_vertex.push_back(after.vertices[k]);
            if (ex) e.exact[uint32_t(e.positions.size())] = *ex;
            e.positions.push_back(after.positions[k]);
            e.surface_before.push_back(kNoVertex);
            e.surface_after.push_back(after.surface[k]);
            continue;
        }
        e.surface_after[it->second] = after.surface[k];
        if (after.positions[k] != e.positions[it->second] ||
            !same_exact(ex, exact_of(e.exact, it->second))) {
            e.moved.emplace_back(it->second, after.positions[k]);
            if (ex) e.moved_exact[it->second] = *ex;
        }
    }
    const auto to_local = [&local](const std::array<size_t, 4>& t) {
        return std::array<uint32_t, 4>{
            {local.at(t[0]), local.at(t[1]), local.at(t[2]), local.at(t[3])}};
    };
    std::set<std::array<size_t, 4>> keys_before, keys_after;
    for (const auto& t : before.tets) keys_before.insert(key_of(t));
    for (const auto& t : after.tets) keys_after.insert(key_of(t));
    for (const size_t v : op_vertices) e.op_vertices.push_back(local.at(v));
    // The edit's regions, numbered here, the recorder's only under the lock; and whether its
    // tets after can be derived, which the numbering does not change.
    std::vector<std::vector<int64_t>> tag_sets;
    const auto local_region = [&tag_sets](std::vector<int64_t> tags) {
        std::sort(tags.begin(), tags.end());
        tags.erase(std::unique(tags.begin(), tags.end()), tags.end());
        const auto it = std::find(tag_sets.begin(), tag_sets.end(), tags);
        if (it != tag_sets.end()) return uint32_t(it - tag_sets.begin());
        tag_sets.push_back(std::move(tags));
        return uint32_t(tag_sets.size() - 1);
    };
    for (size_t k = 0; k < before.tets.size(); ++k) {
        if (!keys_after.count(key_of(before.tets[k]))) e.removed.push_back(uint32_t(k));
        e.tets.push_back(to_local(before.tets[k]));
        e.regions.push_back(local_region(before.tags[k]));
    }
    for (size_t k = 0; k < after.tets.size(); ++k) {
        if (keys_before.count(key_of(after.tets[k]))) continue;
        e.added.push_back(to_local(after.tets[k]));
        e.added_regions.push_back(local_region(after.tags[k]));
    }
    const bool derived = derivable(e);
    std::lock_guard<std::mutex> lock(m_mutex);
    for (const size_t v : mesh_vertex) {
        if (v >= m_id_of.size()) m_id_of.resize(v + 1, kNoVertex);
        if (m_id_of[v] == kNoVertex) m_id_of[v] = m_next_id++;
        e.vertices.push_back(m_id_of[v]);
    }
    std::vector<uint32_t> region(tag_sets.size());
    for (size_t r = 0; r < tag_sets.size(); ++r) region[r] = region_of(tag_sets[r]);
    for (uint32_t& r : e.regions) r = region[r];
    for (uint32_t& r : e.added_regions) r = region[r];
    Writer w(m_bytes);
    encode(w, e, e.vertices, m_encoder->known, derived);
    ++m_count;
}

void VolumeRecorder::renumber(const std::vector<size_t>& old_to_new)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<uint64_t> next;
    for (size_t v = 0; v < m_id_of.size(); ++v) {
        if (m_id_of[v] == kNoVertex) continue;
        const size_t n = v < old_to_new.size() ? old_to_new[v] : size_t(-1);
        if (n == size_t(-1)) continue;
        if (n >= next.size()) next.resize(n + 1, kNoVertex);
        next[n] = m_id_of[v];
    }
    m_id_of = std::move(next);
}

VolumeHistory VolumeRecorder::history() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    VolumeHistory h;
    h.regions = m_regions;
    h.edits = decode_all(
        m_bytes.data(),
        m_bytes.data() + m_bytes.size(),
        m_count,
        m_regions.size(),
        "the recorder",
        kVersion);
    return h;
}

std::vector<uint8_t> VolumeRecorder::to_bytes(
    const uint64_t surface_edit_offset,
    const SurfaceKey& surface,
    const std::map<int64_t, std::string>& tag_names) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<uint8_t> bytes;
    Writer out(bytes);
    write_header(out, surface_edit_offset, surface, m_regions, tag_names, m_count);
    out.bytes(reinterpret_cast<const char*>(m_bytes.data()), m_bytes.size());
    return bytes;
}

namespace {

int exact_orient(const ExactPoint& a, const ExactPoint& b, const ExactPoint& c, const ExactPoint& d)
{
    Rational u[3], v[3], w[3];
    for (int k = 0; k < 3; ++k) {
        u[k] = b[k] - a[k];
        v[k] = c[k] - a[k];
        w[k] = d[k] - a[k];
    }
    const Rational det = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0]) +
                         u[2] * (v[0] * w[1] - v[1] * w[0]);
    return det.get_sign();
}

std::string key_of(const uint64_t id, const ExactPoint& x)
{
    std::string k = std::to_string(id);
    for (const Rational& c : x) {
        char* str = mpq_get_str(nullptr, 16, c.value);
        k += ' ';
        k += str;
        void (*freefunc)(void*, size_t);
        mp_get_memory_functions(nullptr, nullptr, &freefunc);
        freefunc(str, std::strlen(str) + 1);
    }
    return k;
}

} // namespace

size_t round_exact_to_dd(VolumeHistory& h)
{
    // low parts given without rationals are exact positions too
    for (VolumeEdit& e : h.edits) {
        for (uint32_t v = 0; v < e.positions.size(); ++v) {
            if (const auto x = exact_before(e, v)) e.exact.emplace(v, *x);
        }
        for (size_t m = 0; m < e.moved.size(); ++m) {
            if (const auto x = exact_moved(e, m)) e.moved_exact.emplace(e.moved[m].first, *x);
        }
    }
    // the candidates: each vertex's exact positions (by id and value), with their roundings
    struct Candidate
    {
        ExactPoint rounded;
        bool keep = false;
    };
    std::map<std::string, Candidate> cand;
    const auto consider = [&](const uint64_t id, const ExactPoint& x, const Eigen::Vector3d& p) {
        if (low_part(x, p)) return; // already 106 bits: stored as a low part as it is
        const std::string k = key_of(id, x);
        if (cand.count(k)) return;
        Eigen::Vector3d lo;
        for (int c = 0; c < 3; ++c) lo[c] = (x[c] - Rational(p[c])).to_double();
        cand.emplace(k, Candidate{with_low(p, lo), false});
    };
    for (const VolumeEdit& e : h.edits) {
        if (e.vertices.empty()) continue; // no ids to tell a vertex in other edits by: as it is
        for (const auto& [v, x] : e.exact) consider(e.vertices[v], x, e.positions[v]);
        for (const auto& [v, x] : e.moved) {
            if (const auto it = e.moved_exact.find(v); it != e.moved_exact.end()) {
                consider(e.vertices[v], it->second, x);
            }
        }
    }
    if (cand.empty()) return 0;
    // per edit and side, each vertex's candidate key (empty: none) and exact position
    struct Side
    {
        std::vector<std::string> key;
        std::vector<ExactPoint> exact;
        std::vector<std::array<uint32_t, 4>> tets;
    };
    std::vector<std::array<Side, 2>> sides(h.edits.size());
    for (size_t k = 0; k < h.edits.size(); ++k) {
        const VolumeEdit& e = h.edits[k];
        const std::vector<ExactPoint> X[2] = {e.exact_positions(), e.exact_positions_after()};
        std::vector<std::string> key[2];
        for (int s = 0; s < 2; ++s) key[s].assign(e.positions.size(), std::string());
        if (e.vertices.empty()) continue;
        for (const auto& [v, x] : e.exact) {
            const std::string kk = key_of(e.vertices[v], x);
            if (cand.count(kk)) key[0][v] = key[1][v] = kk;
        }
        for (const auto& [v, x] : e.moved) {
            key[1][v].clear();
            if (const auto it = e.moved_exact.find(v); it != e.moved_exact.end()) {
                const std::string kk = key_of(e.vertices[v], it->second);
                if (cand.count(kk)) key[1][v] = kk;
            }
        }
        std::vector<std::array<uint32_t, 4>> after = e.tets_after();
        for (int s = 0; s < 2; ++s) {
            Side& sd = sides[k][s];
            const auto& T = s == 0 ? e.tets : after;
            for (const auto& t : T) {
                bool any = false;
                for (const uint32_t v : t) any = any || !key[s][v].empty();
                if (any) sd.tets.push_back(t);
            }
            sd.key = std::move(key[s]);
            sd.exact = X[s];
        }
    }
    // keep a candidate exact wherever rounding it (with the others still rounded) changes a
    // tet's orientation from the exact one; until none does
    bool changed = true;
    while (changed) {
        changed = false;
        for (auto& two : sides) {
            for (Side& sd : two) {
                for (const auto& t : sd.tets) {
                    std::array<ExactPoint, 4> r;
                    bool rounded_any = false;
                    for (int c = 0; c < 4; ++c) {
                        const std::string& kk = sd.key[t[c]];
                        const auto it = kk.empty() ? cand.end() : cand.find(kk);
                        if (it != cand.end() && !it->second.keep) {
                            r[c] = it->second.rounded;
                            rounded_any = true;
                        } else {
                            r[c] = sd.exact[t[c]];
                        }
                    }
                    if (!rounded_any) continue;
                    const int s0 = exact_orient(
                        sd.exact[t[0]],
                        sd.exact[t[1]],
                        sd.exact[t[2]],
                        sd.exact[t[3]]);
                    const int s1 = exact_orient(r[0], r[1], r[2], r[3]);
                    if (s1 != 0 && s1 == s0) continue;
                    for (int c = 0; c < 4; ++c) {
                        const std::string& kk = sd.key[t[c]];
                        if (kk.empty()) continue;
                        auto& cd = cand.at(kk);
                        if (!cd.keep) {
                            cd.keep = true;
                            changed = true;
                        }
                    }
                }
            }
        }
    }
    // the roundings, in place
    size_t kept = 0;
    for (const auto& [k, c] : cand) kept += c.keep;
    for (VolumeEdit& e : h.edits) {
        if (e.vertices.empty()) continue;
        const auto apply =
            [&](std::map<uint32_t, ExactPoint>& m, const uint32_t v, const Eigen::Vector3d& p) {
                const auto it = m.find(v);
                if (it == m.end()) return;
                const auto c = cand.find(key_of(e.vertices[v], it->second));
                if (c == cand.end() || c->second.keep) return;
                if (const auto lo = low_part(c->second.rounded, p); lo && lo->isZero(0)) {
                    m.erase(it); // a double after all
                } else {
                    it->second = c->second.rounded;
                }
            };
        std::vector<uint32_t> vs;
        for (const auto& [v, x] : e.exact) vs.push_back(v);
        for (const uint32_t v : vs) apply(e.exact, v, e.positions[v]);
        for (const auto& [v, x] : e.moved) apply(e.moved_exact, v, x);
    }
    for (VolumeEdit& e : h.edits) fill_low(e);
    return kept;
}

size_t VolumeRecorder::size() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_count;
}

size_t VolumeRecorder::bytes() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_bytes.size();
}

} // namespace wmtk::history
