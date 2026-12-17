#pragma once

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/AttributeCollection.hpp>
#include <wmtk/OperationDryRun.hpp>
#include <wmtk/SlotPool.hpp>
#include <wmtk/Types.hpp>
#include <wmtk/simplex/Simplex.hpp>
#include <wmtk/simplex/SimplexCollection.hpp>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include <wmtk/threading/vertex_mutex.hpp>
#include <wmtk/utils/Logger.hpp>

#include <Eigen/Core>
#include <algorithm>

#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include <wmtk/history/Fwd.hpp>

namespace wmtk {
class TetMesh
{
protected:
    /**
     * @brief local edges within a tet
     *
     * Protected rather than private: TetOptimizerMesh's feature-edge tracker enumerates a
     * tet's six edges by local id.
     */
    static constexpr std::array<std::array<int, 2>, 6> m_local_edges = {
        {{{0, 1}}, {{1, 2}}, {{0, 2}}, {{0, 3}}, {{1, 3}}, {{2, 3}}}};

private:
    static constexpr std::array<int, 4> m_map_vertex2edge = {{0, 0, 1, 3}};
    static constexpr std::array<int, 4> m_map_vertex2oppo_face = {{3, 1, 2, 0}};
    static constexpr std::array<int, 6> m_map_edge2face = {{0, 0, 0, 1, 2, 1}};
    static constexpr std::array<std::array<int, 3>, 4> m_local_faces = {
        {{{0, 1, 2}}, {{0, 2, 3}}, {{0, 1, 3}}, {{1, 2, 3}}}}; // sorted local vids
    static constexpr std::array<std::array<int, 3>, 4> m_local_edges_in_a_face = {
        {{{0, 1, 2}}, {{2, 5, 3}}, {{3, 4, 0}}, {{5, 1, 4}}}};

public:
    // Cell Tuple Navigator
    /**
     * @brief a Tuple refers to a global vid and a global tet id, and a local edge id and local face
     * id
     *
     */
    class Tuple
    {
        size_t m_global_vid = std::numeric_limits<size_t>::max();
        size_t m_local_eid = std::numeric_limits<size_t>::max();
        size_t m_local_fid = std::numeric_limits<size_t>::max();
        size_t m_global_tid = std::numeric_limits<size_t>::max();

        size_t m_hash = 0;

    private:
        /**
         * Construct a new Tuple object with global vertex/tetra index and local edge/face index
         *
         * @param vid vertex id (global)
         * @param eid edge id (local)
         * @param fid face id (local)
         * @param tid tetra id (global)
         * @param ts hash associated with tid
         */
        Tuple(const TetMesh& m, size_t vid, size_t local_eid, size_t local_fid, size_t tid);

    public:
        Tuple() {}

        friend TetMesh;

        /**
         * Check if the current tuple is already invalid (removed during editing).
         *
         * @param m TetMesh where the tuple belongs.
         * @return if not removed and the tuple is up to date with respect to the connectivity. And
         * the tet id can't be -1
         */
        bool is_valid(const TetMesh& m) const;
        /// is_valid() for a check made without holding the tet's ring; see
        /// TriMesh::Tuple::is_valid_unlocked(). The 3D is_valid() has no debug-only checks.
        bool is_valid_unlocked(const TetMesh& m) const { return is_valid(m); }
        /**
         * Check if the current tuple the refers to an edge is on the boundary
         *
         * @param m TetMesh where the tuple belongs.
         * @return if the edge is at the mesh boundary
         */
        bool is_boundary_edge(const TetMesh& m) const;
        /**
         * Check if the current tuple the refers to a face is on the boundary
         *
         * @param m TetMesh where the tuple belongs.
         * @return if the edge is at the mesh boundary
         */
        bool is_boundary_face(const TetMesh& m) const;

        /**
         * @brief prints the tuple
         *
         */
        void print_info() const;

        /**
         * @brief prints additional information
         *
         * @param m mesh
         */
        void print_info(const TetMesh& m) const;

        /**
         * returns global vertex id.
         * @param m TetMesh where the tuple belongs.
         * @return size_t
         */
        size_t vid(const TetMesh& m) const;

        /**
         * returns a global unique edge id
         *
         * @param m TetMesh where the tuple belongs.
         * @return size_t
         * @note The global id may not be consecutive. The edges are undirected and different tetra
         * share the same edge.
         */
        size_t eid(const TetMesh& m) const;

        /**
         * returns a global unique face id
         *
         * @param m TetMesh where the tuple belongs.
         * @return size_t
         * @note The global id may not be consecutive. The face are undirected.
         */
        size_t fid(const TetMesh& m) const;

        /**
         * returns global tetra id.

         * @param m TetMesh where the tuple belongs.
         * @return size_t
         */
        size_t tid(const TetMesh& m) const;

        /**
         * Switch operation.
         *
         * @param m the mesh the Tuple is in
         * @return another Tuple that share the same tetra, face, edge, but different vertex.
         */
        Tuple switch_vertex(const TetMesh& m) const;
        /**
         * Switch operation.
         *
         * @param m the mesh the Tuple is in
         * @return another Tuple that share the same tetra, face, vertex, but different edge.
         */
        Tuple switch_edge(const TetMesh& m) const;
        /**
         * Switch operation.
         *
         * @param m the mesh the Tuple is in
         * @return another Tuple that share the same tetra, edge, vertex, but different edge.
         */
        Tuple switch_face(const TetMesh& m) const;

        /**
         * Switch operation for the adjacent tetra.
         *
         * @param m Mesh
         * @return Tuple for the face-adjacent tetra, sharing same face, edge, and vertex.
         * @return nullopt if the Tuple is the switch goes off the boundary.
         */
        std::optional<Tuple> switch_tetrahedron(const TetMesh& m) const;
        std::optional<Tuple> switch_tetrahedron_slow(const TetMesh& m) const;


        ////testing code
        /**
         * @brief check Tuple validity and connectivity validity
         */
        void check_validity(const TetMesh& m) const;
        friend bool operator==(const Tuple& a, const Tuple& t)
        {
            return (
                std::tie(a.m_global_vid, a.m_local_eid, a.m_local_fid, a.m_global_tid, a.m_hash) ==
                std::tie(t.m_global_vid, t.m_local_eid, t.m_local_fid, t.m_global_tid, t.m_hash));
        }
        friend bool operator<(const Tuple& a, const Tuple& t)
        {
            return (
                std::tie(a.m_global_vid, a.m_local_eid, a.m_local_fid, a.m_global_tid, a.m_hash) <
                std::tie(t.m_global_vid, t.m_local_eid, t.m_local_fid, t.m_global_tid, t.m_hash));
        }
    };

    /**
     * A Tuple that holds a reference to the mesh.
     * This is a utility to simplify switching sequences.
     */
    class SmartTuple
    {
        const TetMesh& m_mesh;
        Tuple m_tuple;

    public:
        SmartTuple(const TetMesh& mesh, const Tuple& t)
            : m_mesh(mesh)
            , m_tuple(t)
        {}

        const Tuple& tuple() { return m_tuple; }
        const TetMesh& mesh() { return m_mesh; }

        SmartTuple& operator=(const SmartTuple& t)
        {
            m_tuple = t.m_tuple;
            return *this;
        }

        bool is_valid() const { return m_tuple.is_valid(m_mesh); }
        bool is_boundary_edge() const { return m_tuple.is_boundary_edge(m_mesh); }
        bool is_boundary_face() const { return m_tuple.is_boundary_face(m_mesh); }
        size_t vid() const { return m_tuple.vid(m_mesh); }
        size_t eid() const { return m_tuple.eid(m_mesh); }
        size_t fid() const { return m_tuple.fid(m_mesh); }
        size_t tid() const { return m_tuple.tid(m_mesh); }
        SmartTuple switch_vertex() const { return {m_mesh, m_tuple.switch_vertex(m_mesh)}; }
        SmartTuple switch_edge() const { return {m_mesh, m_tuple.switch_edge(m_mesh)}; }
        SmartTuple switch_face() const { return {m_mesh, m_tuple.switch_face(m_mesh)}; }
        std::optional<SmartTuple> switch_tetrahedron() const
        {
            const std::optional<Tuple> t = m_tuple.switch_tetrahedron(m_mesh);
            if (t) {
                return std::optional<SmartTuple>({m_mesh, t.value()});
            }
            return {};
        }
        void check_validity() const { return m_tuple.check_validity(m_mesh); }
    };

    /**
     * (internal use) Maintains a list of tetra connected to the given vertex, and a flag to
     * mark removal.
     *
     */
    class VertexConnectivity
    {
    public:
        std::vector<size_t> m_conn_tets; // todo: always keep it sorted
        bool m_is_removed = false;

        size_t& operator[](const size_t index)
        {
            assert(index < m_conn_tets.size());
            return m_conn_tets[index];
        }

        size_t operator[](const size_t index) const
        {
            assert(index < m_conn_tets.size());
            return m_conn_tets[index];
        }

        friend bool operator==(const VertexConnectivity& l, const VertexConnectivity& r)
        {
            return std::tie(l.m_conn_tets, l.m_is_removed) ==
                   std::tie(r.m_conn_tets, r.m_is_removed); // keep the same order
        }

        void print_info() {}
    };

    /**
     * (internal use) Maintains the vertices of a given tetra.
     *
     */
    class TetrahedronConnectivity
    {
    public:
        std::array<size_t, 4> m_indices;
        bool m_is_removed = false;

        /**
         * Bumped whenever an operation changes this tet, so a Tuple minted earlier can detect
         * that it is stale. Only ever compared for equality against a Tuple's cached copy --
         * no code reads the value itself, and the rollback path decrements it, which is why it
         * is unsigned: the wrap at 0 is defined, where signed underflow would not be.
         *
         * 32 bits, packed next to m_is_removed: the struct is 40 bytes instead of 48, and there
         * are six of them per live tet in the preallocated storage. A slot would have to be
         * modified 2^32 times between a Tuple being minted and checked for that to alias.
         */
        uint32_t hash = 0;

        size_t& operator[](size_t index)
        {
            assert(index < 4);
            return m_indices[index];
        }

        size_t operator[](size_t index) const
        {
            assert(index < 4);
            return m_indices[index];
        }

        int find(size_t v_id) const
        {
            for (int j = 0; j < 4; j++) {
                if (v_id == m_indices[j]) return j;
            }
            return -1;
        }

        int find_local_edge(size_t v1_id, size_t v2_id) const
        {
            std::array<int, 2> e;
            for (int j = 0; j < 4; j++) {
                if (v1_id == m_indices[j])
                    e[0] = j;
                else if (v2_id == m_indices[j])
                    e[1] = j;
            }
            if (e[0] > e[1]) std::swap(e[0], e[1]);
            int i =
                std::find(m_local_edges.begin(), m_local_edges.end(), e) - m_local_edges.begin();
            if (i >= m_local_edges.size()) return -1;
            return i;
        }

        int find_local_face(size_t v1_id, size_t v2_id, size_t v3_id) const
        {
            std::array<int, 3> f;
            for (int j = 0; j < 4; j++) {
                if (v1_id == m_indices[j])
                    f[0] = j;
                else if (v2_id == m_indices[j])
                    f[1] = j;
                else if (v3_id == m_indices[j])
                    f[2] = j;
            }
            std::sort(f.begin(), f.end());
            int i =
                std::find(m_local_faces.begin(), m_local_faces.end(), f) - m_local_faces.begin();
            if (i >= m_local_edges.size()) return -1;
            return i;
        }

        friend bool operator==(const TetrahedronConnectivity& l, const TetrahedronConnectivity& r)
        {
            return std::tie(l.m_indices, l.m_is_removed, l.hash) ==
                   std::tie(r.m_indices, r.m_is_removed, r.hash); // keep the same order
        }

        void print_info() {}
    };

    TetMesh();
    virtual ~TetMesh() = default;
    /**
     * @brief get the current largest global vid
     *
     * @return size_t
     */
    size_t vert_capacity() const { return m_vertex_connectivity.live(); }
    /**
     * @brief get the current largest global tid
     *
     * @return size_t
     */
    size_t tet_capacity() const { return m_tet_connectivity.live(); }

    /**
     * @name Dimension-generic cell accessors
     *
     * A "cell" is the top-dimensional element: a tet here, a triangle in TriMesh. These
     * three members plus EDGES_PER_CELL are the whole interface the dimension-generic
     * helpers in wmtk/utils (ParallelCollect, SizingField) need, so the same helper works
     * on both meshes without traits or overloads.
     * @{
     */
    static constexpr int EDGES_PER_CELL = 6;
    static constexpr int FACES_PER_CELL = 4;
    size_t cell_capacity() const { return tet_capacity(); }
    size_t cell_storage_capacity() const { return m_tet_connectivity.capacity(); }
    Tuple tuple_from_cell(size_t cid) const { return tuple_from_tet(cid); }
    /** @} */

    /**
     * @brief get the number of unremoved verticies
     *
     */
    size_t vertex_size() const
    {
        int cnt = 0;
        for (auto i = 0; i < vert_capacity(); i++) {
            if (!m_vertex_connectivity[i].m_is_removed) cnt++;
        }
        return cnt;
    }
    /**
     * @brief get the number of unremoved tets
     *
     */
    size_t tet_size() const
    {
        int cnt = 0;
        for (auto i = 0; i < tet_capacity(); i++) {
            if (!m_tet_connectivity[i].m_is_removed) cnt++;
        }
        return cnt;
    }
    /**
     * Initialize TetMesh data structure
     *
     * @param n_vertices number of vertices
     * @param tets vector of array. Each element represents one tet, which is defined by four
     * vertices.
     * @note Assuming oriented and manifold, but no embedding. The maximum index in `tets` should
     * not exceed `n_vertices`
     */
    void init(size_t n_vertices, const std::vector<std::array<size_t, 4>>& tets);
    void init_with_isolated_vertices(
        size_t n_vertices,
        const std::vector<std::array<size_t, 4>>& tets);

    /**
     * @brief Generate the connectivity of the mesh from an IGL-style T matrix.
     *
     * @param #T by 4 list of vertex indices.
     */
    void init(const MatrixXi& T);

    /**
     * Split an edge
     *
     * @param t Input Tuple for the edge to split.
     * @param[out] new_tets a vector of Tuples for all the newly introduced tetra.
     * @return if split succeed
     */
    bool split_edge(const Tuple& t, std::vector<Tuple>& new_tets);
    /**
     * Collapse an edge
     *
     * @param t Input Tuple for the edge to collapse.
     * @param[out] new_tets a vector of Tuples for all the newly introduced tetra.
     * @return if collapse succeed
     */
    virtual bool collapse_edge(const Tuple& t, std::vector<Tuple>& new_tets);

    bool link_condition(const Tuple& t);

    /**
     * Collapse edge connectivity change part. Constains a link condition check and the connecticity
     * update
     *
     * @param loc0 Input Tuple for the edge to collapse
     * @param[out] new_tets a vector of Tuples for all the newly introduced tetra.
     * @param[out] v1_id vertex id of the input tuple
     * @param[out] new_loc result vertex tuple
     * @param[out] rollback_vert_conn vertex connectivity got changed and will be involed in
     * rollback
     * @param[out] n1_t_ids_copy origninal (before collape) one ring tet ids connected to the input
     * vertex
     * @param[out] new_tet_id new tet ids added to v2
     * @param[out] old_tets tets tv connectivities in n1_t_ids_copy
     *
     * @return if true collapse pass link condition check
     */
    bool collapse_edge_conn(
        const Tuple& loc0,
        size_t& v1_id,
        Tuple& new_loc,
        std::map<size_t, wmtk::TetMesh::VertexConnectivity>& rollback_vert_conn,
        std::vector<size_t>& n1_t_ids_copy,
        std::vector<size_t>& new_tet_id,
        std::vector<TetrahedronConnectivity>& old_tets);

    /**
     * @brief Check topology after collapse connectivity change. This is a sanity check and should
     * not be necessary.
     *
     * @param new_tet_id new tet ids added to v2
     *
     * @return if true the topology is valid
     */
    bool collapse_edge_check_topology(const std::vector<size_t>& new_tet_id);

    /**
     *  rollback function for collapse edges
     *
     * @param[out] v1_id vertex id of the input tuple
     * @param[out] rollback_vert_conn vertex connectivity got changed and will be involed in
     * rollback
     * @param[out] n1_t_ids origninal (before collape) one ring tet ids connected to the input
     * vertex
     * @param[out] new_tet_id new tet ids added to v2
     * @param[out] old_tets tets tv connectivities in n1_t_ids
     *
     */
    void collapse_edge_rollback(
        size_t& v1_id,
        std::map<size_t, wmtk::TetMesh::VertexConnectivity>& rollback_vert_conn,
        std::vector<size_t>& n1_t_ids,
        std::vector<size_t>& new_tet_id,
        std::vector<TetrahedronConnectivity>& old_tets);

    /**
     *Perform 5-6 swap
     *
     * @param t Input Tuple for the edge to swap.
     * @param[out] new_tets a vector of Tuples for all the newly introduced tetra.
     * @return true if swap succeed
     * @note only happens on internal edges
     */
    bool swap_edge_56(const Tuple& t, std::vector<Tuple>& new_tets);
    /**
     *Perform 4-4 swap between 2 tets
     *
     * @param t Input Tuple for the edge to swap.
     * @param[out] new_tets a vector of Tuples for all the newly introduced tetra.
     * @return if swap succeed
     * @note only happens on internal edges
     */
    bool swap_edge_44(const Tuple& t, std::vector<Tuple>& new_tets);
    /**
     * @brief  3-2 edge swap
     * @note only swap internal edges, not on boundary.
     *
     * @param t Input Tuple for the edge to swap.
     * @param new_tets a vector of Tuples for all the newly introduced tetra.
     * @return true if swap succeed
     */
    bool swap_edge(const Tuple& t, std::vector<Tuple>& new_tets);
    /**
     * @brief  2-3 face swap
     * @param t Input Tuple for the edge to swap.
     * @param new_tets a vector of Tuples for all the newly introduced tetra.
     * @return true if swap succeed
     */
    bool swap_face(const Tuple& t, std::vector<Tuple>& new_tets);
    /**
     * Smooth a vertex
     *
     * @param t Input Tuple for the vertex
     * @note no geometry changed here
     * @return if smooth succeed
     */
    bool smooth_vertex(const Tuple& t);
    /**
     * @brief While true, smooth_vertex() checks that the smooth recorded nothing outside the
     * vertex's star -- the vertex itself and the edges, faces and cells incident to it -- and
     * throws if it did.
     *
     * Set by a pass that smooths several vertices at once without locks (colored smoothing, see
     * TetOptimizerMesh::smooth_vertices_colored). Two vertices it runs together share no simplex of
     * their stars, but they can share a neighbour. A smoothing hook that reaches an attribute entry
     * through non-const access records it, and a rejected smooth writes every recorded entry
     * back -- so an entry outside the star, such as a neighbour read as `m_vertex_attribute[u]`
     * instead of through a const view, would be written by two threads at once. Hooks must read
     * everything outside the star through const access; this turns a hook that does not into an
     * error on its first such read, instead of a rare race.
     */
    bool m_check_smoothing_stays_in_star = false;

    /**
     * @brief Split a tet in 4 tets.
     *
     * @param t Input tuple for the tet to split.
     * @param[out] new_t A vector of Tuples refering to the tets incident to the new vertex.
     * introduced
     * @return true, if split succeed
     *
     * It has no surface history hooks, and throws while a surface history is recording.
     */
    bool split_tet(const Tuple& t, std::vector<Tuple>& new_tets);

    /**
     * @brief Split a face in 3 faces.
     *
     * The TetMesh is assumed to be face manifold, i.e., a face has at most two incident tets.
     *
     * @param t Input tuple for the face to split.
     * @param[out] new_t A vector of Tuples refering to the tets incident to the new vertex.
     * introduced
     * @return true, if split succeed
     *
     * It has no surface history hooks, and throws while a surface history is recording.
     */
    bool split_face(const Tuple& t, std::vector<Tuple>& new_tets);

    /**
     * @brief Insert a triangle into a tetmesh, with known intersection information
     *
     * @param intersected_tets the tet to split
     * @param intersected_edges the edges where new points are assigned to
     * @param new_edge_vids new vertices correspond to each cut-edge
     */
    void triangle_insertion(
        const std::vector<Tuple>& intersected_tets,
        const std::vector<Tuple>& intersected_edges,
        std::vector<size_t>& new_edge_vids,
        std::vector<size_t>& new_center_vids,
        std::vector<std::array<size_t, 4>>& center_split_tets);

    /**
     * @brief Insert a point into a tetmesh inside a tet.
     * In general position, this split a tet into 4.
     * In face position, split two tets.
     * In edge position,
     * In point position, do nothing.
     * It has no surface history hooks, and throws while a surface history is recording.
     * @return true
     * @return false
     */
    bool insert_point(const Tuple& t, std::vector<Tuple>& new_tets);
    virtual bool insert_point_before(const Tuple& t) { return true; };
    virtual bool insert_point_after(std::vector<Tuple>& new_tets) { return true; };
    /**
     * @brief cleans up the deleted vertices or tetrahedra, fixes the corresponding indices, and
     * reset the version number. WARNING: it invalidates all tuples!
     *
     */
    void consolidate_mesh();

    /**
     * @brief Record every change to the tracked surface from now on (see
     * wmtk/history/TrackedRecorder.hpp).
     *
     * The tracked surface is the faces is_tracked_face() names, oriented by
     * orient_tracked_face(). Snapshots it and returns the recorder. Every operation then reports
     * the tracked faces around it at its commit point, a consolidation renumbers the recorder's
     * vertices, and remove_tets_by_ids() resyncs it. `position(v)` gives vertex v's position:
     * it is called at the snapshot, and then from inside an operation while its locks are held,
     * so it must read through const attribute access. Recording changes nothing the operations
     * do.
     */
    std::shared_ptr<history::TrackedSurfaceRecorder> start_surface_history(
        std::function<Eigen::Vector3d(size_t)> position);
    /// Stop recording. The recorder keeps what it has.
    void stop_surface_history();
    /// Brings the recorded surface in line with the tracked faces after a change outside the
    /// operations (tags re-derived, say). Returns how many faces it removed and added: 0 when
    /// nothing changed, or when not recording.
    size_t resync_surface_history();
    /**
     * @brief Record, alongside the surface history, the tets around every operation that changes
     * the tracked surface (wmtk/history/VolumeHistory.hpp): what a map of the volume needs. The
     * surface history must be recording; a volume history is its own choice, since it takes far
     * more room. `position(v)` is called as start_surface_history()'s is; a tet's region is its
     * tet_tags(). `exact(v)`, if given, is called alike: vertex v's exact position where
     * `position(v)` only rounds it (a vertex not rounded yet), else none; the history keeps it,
     * so a map of the volume sees the tets as positive as the application does.
     */
    std::shared_ptr<history::VolumeRecorder> start_volume_history(
        std::function<Eigen::Vector3d(size_t)> position,
        std::function<std::optional<history::ExactPoint>(size_t)> exact = nullptr);
    /// The low part of each position the volume history records (history::VertexMove::lo), for
    /// a mesh that has low parts but no exact positions: `low(v)` is called as `position(v)` is,
    /// and a position with a nonzero low part counts as its double-double sum. Call it right
    /// after start_volume_history().
    void set_volume_history_low(std::function<Eigen::Vector3d(size_t)> low);
    /// Stop recording the volume. The recorder keeps what it has.
    void stop_volume_history();
    /// Vertices `vids` moved outside any operation (a rounding sweep, say): the surface and curve
    /// histories being recorded take their new positions as a move (of those on the complex
    /// whose position or low part changed). The volume history needs none: each of its edits
    /// holds the positions it was made at.
    void history_record_moves(const std::vector<size_t>& vids);
    /// The tags of tet `tid`, for a volume history: tets with the same tags form a region,
    /// which the volume map keeps. None, unless an application says otherwise.
    virtual std::vector<int64_t> tet_tags(size_t tid) const { return {}; }
    /// Every tracked face, oriented by orient_tracked_face().
    std::vector<std::array<size_t, 3>> tracked_faces() const;
    /// Whether local face `j` of tet `tid` is tracked surface, for a surface history. None is,
    /// unless an application says so.
    virtual bool is_tracked_face(size_t tid, int j) const { return false; }
    /// The feature curves on the tracked surface, for a surface history: edges of tracked faces
    /// the operations keep by the history's rules (a split halves one, a collapse renames the
    /// removed end's, a swap never takes one). None, unless an application says otherwise.
    virtual std::vector<std::array<size_t, 2>> tracked_feature_edges() const { return {}; }
    /// A tracked face's corners in the order that orients it, for a surface history, given the
    /// face's tets (tets_of_face). As given, unless an application says otherwise. The tets are
    /// passed in so that a caller holding one corner can find them from its tets alone
    /// (faces_at_vertex).
    virtual std::array<size_t, 3> orient_tracked_face(
        const std::array<size_t, 3>& f,
        const std::vector<size_t>& tets) const
    {
        return f;
    }
    /// orient_tracked_face, finding the face's tets.
    std::array<size_t, 3> orient_tracked_face(const std::array<size_t, 3>& f) const
    {
        return orient_tracked_face(f, tets_of_face(f));
    }
    /**
     * @brief The corners of `face`, a face of tet `tid`, ordered so that its normal points out of
     * the tet -- for a tet the right way round as TetOptimizerMesh has them, with its fourth
     * vertex on the side of the first three's normal (orient3d negative).
     */
    std::array<size_t, 3> face_out_of(size_t tid, const std::array<size_t, 3>& face) const;

    /**
     * @brief Record every change to the tracked curves from now on (see
     * wmtk/history/TrackedRecorder.hpp): TriMesh::start_curve_history() on a tet mesh, beside a
     * surface history or alone.
     *
     * The tracked curves are the edges is_tracked_edge() names, with the feature points
     * tracked_feature_points() names. Snapshots them and returns the recorder. Every operation
     * then reports the tracked edges around it at its commit point, a consolidation renumbers the
     * recorder's vertices, and remove_tets_by_ids() resyncs it. `position(v)` gives vertex v's
     * position: it is called at the snapshot, and then from inside an operation while its locks
     * are held, so it must read through const attribute access. Recording changes nothing the
     * operations do.
     */
    std::shared_ptr<history::TrackedCurveRecorder> start_curve_history(
        std::function<Eigen::Vector3d(size_t)> position);
    /// Stop recording curves. The recorder keeps what it has.
    void stop_curve_history();
    /// Brings the recorded curves in line with `edges`, every tracked edge, after a change outside
    /// the operations. Returns how many segments it removed and added: 0 when nothing changed,
    /// or when not recording.
    size_t resync_curve_history(const std::vector<std::array<size_t, 2>>& edges);
    /// Every tracked edge, each with its smaller vertex first.
    std::vector<std::array<size_t, 2>> tracked_edges() const;
    /// Whether local edge `j` of tet `tid` is on a tracked curve, for a curve history. `tid` is
    /// the edge's lowest tet, whose slot (tid * 6 + j) holds the edge's attributes. None is,
    /// unless an application says so. Called from inside an operation for the edges at the
    /// vertices it holds, so it must read through const attribute access.
    virtual bool is_tracked_edge(size_t tid, int j) const { return false; }
    /// The feature points of the tracked curves, for a curve history: vertices the operations
    /// keep by the history's rules (a collapse of one renames it to the survivor). None, unless
    /// an application says otherwise.
    virtual std::vector<size_t> tracked_feature_points() const { return {}; }

protected:
    /// The tracked faces of the tets at the vertices `vs` that have a corner among them -- or,
    /// with `all`, all three -- as sorted vertex triples.
    std::vector<std::array<size_t, 3>> tracked_faces_around(const std::vector<size_t>& vs, bool all)
        const;
    /// A face at a vertex: its corners sorted, its face id (Tuple::fid) and its tets, sorted.
    struct VertexFace
    {
        std::array<size_t, 3> face;
        size_t fid;
        std::vector<size_t> tets;
    };
    /**
     * @brief The faces with v as a corner, found from v's tets alone.
     *
     * Those are all the tets of each face, so nothing is read of the other corners. An
     * operation that holds v but not them must not read their tets: a thread changing those
     * need not hold v. tuple_from_face, Tuple::fid and tets_of_face read all three corners'.
     */
    std::vector<VertexFace> faces_at_vertex(size_t v) const;
    /// The face id (Tuple::fid) of f, a face of tet tid, its lowest; from tid alone.
    size_t face_id_in(const std::array<size_t, 3>& f, size_t tid) const;

    /**
     * @brief Checks an application makes on what an operation does to the tracked surface.
     *
     * When checks_tracked_surface() says so, every operation that can change the tracked
     * surface -- a collapse, a swap, a smoothing -- calls tracked_surface_before() once its
     * before-hook and screening have passed, with the vertices around which the tracked faces
     * may change (faces with a corner among them, or with all three when `all`), and then
     * tracked_surface_after(), with those after it, once its after-hook and invariants have
     * passed; false there refuses it, as a failed after-hook does. Both run while the operation
     * holds its locks. A split moves nothing and is not checked.
     */
    virtual bool checks_tracked_surface() const { return false; }
    virtual void tracked_surface_before(const std::vector<size_t>& vs, bool all) {}
    virtual bool tracked_surface_after(const std::vector<size_t>& vs, bool all) { return true; }

public:
    /// The tets with the face `f`, sorted: one on the boundary, two inside.
    std::vector<size_t> tets_of_face(const std::array<size_t, 3>& f) const;

    /**
     * Get all unique undirected edges in the mesh.
     *
     * @return std::vector<Tuple> each Tuple owns a distinct edge.
     */
    std::vector<Tuple> get_edges() const;
    /**
     * Get all unique faces in the mesh.
     *
     * @return std::vector<Tuple> each Tuple owns a distinct face.
     */
    std::vector<Tuple> get_faces() const;
    /**
     * Get all unique vertices in the mesh.
     *
     * @return std::vector<Tuple> each Tuple owns a distinct vertex
     */
    std::vector<Tuple> get_vertices() const;
    /**
     * Get all unique tet in the mesh.
     *
     * @return std::vector<Tuple> each Tuple owns a distinct tet
     */
    std::vector<Tuple> get_tets() const;
    /**
     * @brief looping through all the unique edges and perform the given function
     *
     */
    // virtual void for_each_edge(const std::function<void(const TetMesh::Tuple&)>&);

    // TODO: make this concurrent
    /**
     * @brief looping through all the unique faces and perform the given function
     *
     */
    virtual void for_each_face(const std::function<void(const TetMesh::Tuple&)>&);
    // /**
    //  * @brief looping through all the unique vertices and perform the given function
    //  *
    //  */
    // virtual void for_each_vertex(const std::function<void(const TetMesh::Tuple&)>&);
    // /**
    //  * @brief looping through all the unique tet and perform the given function
    //  *
    //  */
    // virtual void for_each_tetra(const std::function<void(const TetMesh::Tuple&)>&);

public:
    template <typename T>
    using vector = std::vector<T>;

public:
    AbstractAttributeContainer* p_vertex_attrs = nullptr;
    AbstractAttributeContainer* p_edge_attrs = nullptr;
    AbstractAttributeContainer* p_face_attrs = nullptr;
    AbstractAttributeContainer* p_tet_attrs = nullptr;
    // AbstractAttributeContainer vertex_attrs, edge_attrs, face_attrs, tet_attrs;


public:
    /**
     * @brief Preallocation factor: init/consolidate reserve capacity =
     * max(floor, ceil(factor * live_count)) so operations can grab fresh slots
     * without resizing the storage. When a pass exhausts the reserved capacity the
     * affected operations fail (and are retried later after a consolidate). Tune
     * per application (e.g. from JSON); values < 1 are clamped to 1.
     */
    void set_preallocation_factor(double factor)
    {
        if (factor >= 1.0) m_preallocation_factor = factor;
    }
    double preallocation_factor() const { return m_preallocation_factor; }

    // Atomically reserve `n` contiguous fresh tet/vertex slots. Returns the first
    // index of the block, or -1 if that would exceed the preallocated capacity (the
    // caller must then abort the operation before mutating any connectivity).

    /**
     * @brief True if any slot request has been refused since the last clear.
     *
     * The pass boundary uses this to decide whether to consolidate: a refusal means an
     * operation was abandoned for want of storage, and consolidating reclaims the slots that
     * removed elements still hold (the counter only ever advances during a pass) and re-derives
     * the capacity from the real element count.
     */
    /**
     * @name Storage capacity
     *
     * How many slots the storage holds, as opposed to tet_capacity()/vert_capacity(), which
     * report the LIVE count -- the end of the handed-out region. Exhaustion is `live ==
     * storage capacity`, and consolidate re-derives the latter as
     * `reserved_capacity(real element count)`.
     * @{
     */
    size_t tet_storage_capacity() const { return m_tet_connectivity.capacity(); }
    size_t vert_storage_capacity() const { return m_vertex_connectivity.capacity(); }
    /** @} */

    bool slots_exhausted() const
    {
        return m_vertex_connectivity.refused() || m_tet_connectivity.refused();
    }
    void clear_slots_exhausted()
    {
        m_vertex_connectivity.clear_refused();
        m_tet_connectivity.clear_refused();
    }

    size_t request_tet_slots(size_t n);
    size_t request_vert_slots(size_t n);

    /**
     * @name Growing the storage at serial points
     *
     * The storage cannot grow while operations run in parallel -- growing reallocates it out
     * from under concurrent readers -- which is why it is preallocated. A serial pass has no
     * concurrent readers, and between two of its operations nothing holds a reference into the
     * storage either: so it can grow there, and only there, with no synchronisation at all.
     *
     * The scheduler does exactly that: before each operation of a serial pass it reserves
     * cell_slot_bound() cells and one vertex. Every local operation creates its cells inside
     * the stars of the vertices of its tuple's cell and adds at most one vertex, so the
     * reservation covers whatever the operation requests, and a serial pass never refuses
     * an operation for want of slots. The ids handed out are unchanged -- the same counter, in
     * the same order -- so the result is the one an unbounded preallocation would give.
     *
     * With that in place a serial mesh only needs a small slack at init/consolidate, instead
     * of the preallocation factor (see storage_grows_on_demand()).
     * @{
     */
    /// Upper bound on the fresh cell slots one local operation on `t` can take: the sum of the
    /// star sizes of the vertices of t's cell. `t` must be valid.
    size_t cell_slot_bound(const Tuple& t) const;
    /// Serial points only: make `cells` fresh cell slots and `verts` fresh vertex slots
    /// available, growing the storage (connectivity and attributes) by at least half if not.
    void reserve_free_slots(size_t cells, size_t verts);
    /// Whether this mesh's passes run serially and so grow the storage on demand; if so,
    /// init/consolidate reserve a small slack instead of the preallocation factor.
    virtual bool storage_grows_on_demand() const { return false; }

    /// Cell and vertex slots this thread has taken from meshes of this type, ever; see
    /// SlotPool::taken_by_this_thread. Differences measure what an operation consumed.
    struct SlotUsage
    {
        size_t cells = 0;
        size_t verts = 0;
    };
    static SlotUsage slot_usage_of_this_thread()
    {
        return {
            SlotPool<TetrahedronConnectivity>::taken_by_this_thread(),
            SlotPool<VertexConnectivity>::taken_by_this_thread()};
    }
    /** @} */

protected:
    /// Called after reserve_free_slots() grew the storage, for derived classes that keep
    /// per-slot side arrays.
    virtual void on_slot_storage_grown() {}

public:
    // Construction/insertion helpers (single-threaded ONLY): guarantee at least
    // `extra` free tet/vertex slots beyond the current used count, growing the
    // storage geometrically if necessary. Unlike request_*_slots these never fail;
    // they are used by the (legacy, non-concurrent) triangle-insertion path where
    // the mesh is being built rather than edited by concurrent operations.
    void ensure_free_tet_capacity(size_t extra)
    {
        const size_t need = m_tet_connectivity.live() + extra;
        if (m_tet_connectivity.capacity() >= need) return;
        const size_t newcap = std::max(need, m_tet_connectivity.capacity() * 2 + 1);
        m_tet_connectivity.resize(newcap);
        if (p_tet_attrs) p_tet_attrs->resize(newcap);
        if (p_face_attrs) p_face_attrs->resize(4 * newcap);
        if (p_edge_attrs) p_edge_attrs->resize(6 * newcap);
    }
    void ensure_free_vert_capacity(size_t extra)
    {
        const size_t need = m_vertex_connectivity.live() + extra;
        if (m_vertex_connectivity.capacity() >= need) return;
        const size_t newcap = std::max(need, m_vertex_connectivity.capacity() * 2 + 1);
        m_vertex_connectivity.resize(newcap);
        resize_vertex_mutex(newcap);
        if (p_vertex_attrs) p_vertex_attrs->resize(newcap);
    }

private:
    // capacity to reserve for a live element count
    size_t reserved_capacity(size_t live_count) const
    {
        const size_t floor = 64;
        // A mesh that grows on demand only needs room for the passes not to grow at once.
        const double factor = storage_grows_on_demand() ? 1.25 : m_preallocation_factor;
        double c = std::ceil(factor * static_cast<double>(live_count));
        size_t capacity = static_cast<size_t>(c);
        if (capacity < live_count) capacity = live_count;
        return capacity < floor ? floor : capacity;
    }

    // Stores the connectivity of the mesh
    SlotPool<VertexConnectivity> m_vertex_connectivity;
    /// Whether every attribute entry past the live slots is default -- true from the end of a
    /// consolidation until the mesh is (re)initialized, which may leave the records of a larger
    /// earlier mesh up there. consolidate_mesh() then resets only the slots handed out since,
    /// and otherwise the whole tail.
    bool m_attr_tail_clean = false;
    SlotPool<TetrahedronConnectivity> m_tet_connectivity;

    double m_preallocation_factor = 6.0;

    int m_t_empty_slot = 0;
    int m_v_empty_slot = 0;
    size_t get_next_empty_slot_t();
    size_t get_next_empty_slot_v();

    // TODO: subdivide_tets function should not be in the TetMesh API.
    void subdivide_tets(
        const std::vector<size_t> t_ids,
        const std::vector<bool>& mark_surface,
        const std::map<std::array<size_t, 2>, size_t>& map_edge2vid,
        std::map<std::array<size_t, 3>, std::vector<std::array<size_t, 5>>>& new_face_vids,
        const std::vector<size_t>& new_vids,
        std::vector<size_t>& new_tids,
        std::vector<size_t>& new_center_vids,
        std::vector<std::array<size_t, 4>>& center_split_tets);
    void subdivide_a_tet(
        size_t t_id,
        const std::array<int, 6>& new_v_ids,
        bool mark_surface,
        std::map<std::array<size_t, 3>, std::vector<std::array<size_t, 5>>>& new_face_vids,
        std::vector<size_t>& new_tids,
        std::vector<size_t>& new_center_vids,
        std::vector<std::array<size_t, 4>>& center_split_tets);

public:
    virtual bool invariants(const std::vector<Tuple>&) { return true; }

    // ---- OPERATION ACCOUNTING (counting only) ----
    // Every call into split_edge, collapse_edge, swap_edge, swap_edge_44, swap_edge_56 and
    // swap_face reports `attempt` on entry and exactly ONE other event on the way out: `committed`,
    // or the place that refused it. The application's hooks are two of those places (before_hook,
    // after_hook); why a hook said no is the hook's own to count. So for each kind, attempt equals
    // the sum of the other events, and a subclass that counts can check both that identity and a
    // hook's refusals against the reasons the hook counted. Added because the refusals made here,
    // below every hook, were visible only as a difference: on the deliverable cube at
    // target_distance_rel 1e-2 / front_conv_rel 1e-4, 521142 of the 542123 edge swaps that
    // passed every before-hook in turn 5 were refused inside this class with no reason recorded.
    //
    // The default does nothing and no site reads a count: the mesh behaves identically with or
    // without an override.
    enum class OpKind : int { split, collapse, swap_32, swap_44, swap_56, swap_face, COUNT };
    enum class OpEvent : int {
        attempt,
        before_hook, // the application's *_before said no
        link_condition, // collapse: the classical link condition (m_collapse_check_link_condition)
        no_return_tet, // collapse: both probes for the return tuple hit a boundary face
        duplicate_tet, // a new tet repeats an existing one (collapse manifold check, 4-4, 5-6)
        topology, // collapse: m_collapse_check_topology found a face missing
        valence, // edge swap: the edge does not have this swap's number of tets around it
        boundary, // edge swap: the edge's ring of tets is open; face swap: a boundary face
        exists, // 3-2: the new face already exists; face swap: the new edge already exists
        no_case_allowed, // 4-4 / 5-6: every candidate was vetoed by *_accept_case
        no_better_case, // 4-4 / 5-6: no allowed candidate scored below the current cells
        out_of_slots, // the preallocated vertex or tet slots ran out
        after_hook, // the application's *_after said no, so the operation was rolled back
        invariants, // invariants() said no after the after-hook passed; rolled back
        committed,
        screened, // a dry run passed every check that precedes the change (see dry_run())
        COUNT
    };
    virtual void op_event(OpKind, OpEvent) const {}
    /// op_event() for a refusal, returning false so a site reads `return op_refused(...)`.
    bool op_refused(const OpKind k, const OpEvent e) const
    {
        op_event(k, e);
        return false;
    }

    /// Whether operations on this thread are dry runs (see wmtk/OperationDryRun.hpp).
    static bool dry_run() { return operation_dry_run(); }
    /// The end of a dry run that would have gone on to change the mesh: true, and counted.
    bool op_screened(const OpKind k) const
    {
        op_event(k, OpEvent::screened);
        return true;
    }

protected:
    virtual bool triangle_insertion_before(const std::vector<Tuple>& faces) { return true; }
    virtual bool triangle_insertion_after(const std::vector<std::vector<Tuple>>&) { return true; }

    //// Split the edge in the tuple
    // Checks if the split should be performed or not (user controlled)
    /**
     * @brief User specified preparations and desideratas for an edge split before changing the
     * connectivity
     * @param the edge Tuple to be split
     * @return true if the preparation succeed
     */
    virtual bool split_edge_before(const Tuple& t) { return true; } // check edge condition
    // This function computes the attributes for the added simplices
    // if it returns false then the operation is undone
    /**
     * @brief  This function computes the attributes for the added simplices. User specified
     * modifications and desideratas for after an edge split
     * @param the edge Tuple to be split
     * @return true if the modification succeed
     */
    virtual bool split_edge_after(const Tuple& t) { return true; } // check tet condition

    //// Collapse the edge in the tuple
    // Checks if the collapse should be performed or not (user controlled)
    /**
     * @brief User specified preparations and desideratas for an edge collapse before changing the
     * connectivity
     *
     * @param t edge Tuple to be collapsed
     * @return true is the preparation succeed
     */
    virtual bool collapse_edge_before(const Tuple& t) { return true; }
    // If it returns false then the operation is undone (the tuple indexes a vertex and tet that
    // survived)
    /**
     * @brief  User specified modifications and desideratas for after an edge collapse
     *
     * @param t edge Tuple that's collapsed
     * @return true if the modification succeed
     */
    virtual bool collapse_edge_after(const Tuple& t) { return true; }
    /**
     * @brief User specified preparations and desideratas for an 4-4 edge swap before changing the
     * connectivity
     *
     * @param t edge Tuple to be swaped
     * @return true if the preparation succeed
     */
    virtual bool swap_edge_44_before(const Tuple& t) { return true; }
    /**
     * @brief User specified energy to decide which of the 4 possible orientations should be
     * chosen.
     *
     * Accepts the last shown orientation if not overridden.
     *
     * @param tets New tets after performing a 4-4 swap.
     * @param op_case The operation case, where 0 are the tets before swap.
     * @return energy The swap giving the tets with the lowest energy are chosen.
     */
    virtual double swap_edge_44_energy(
        const std::vector<std::array<size_t, 4>>& tets,
        const int op_case)
    {
        return -op_case;
    }
    /**
     * @brief User specified modifications and desideratas for after a 4-4 edge swap
     *
     * @param t edge Tuple that's swaped
     * @return true if the modification succeed
     */
    virtual bool swap_edge_44_after(const Tuple& t) { return true; }
    /**
     * @brief Filter which of the 4-4 orientations may be chosen.
     *
     * Called for every candidate 4-4 case (identified by its new edge) BEFORE the energy-based
     * selection; a candidate whose new edge is rejected here is not considered. The default
     * accepts everything, so interior edges keep the pure min-energy behavior. A derived mesh can
     * override this to force a specific retetrahedralization (e.g. tetwild forces the case that
     * realizes a surface diagonal flip).
     *
     * @param new_edge The two vertices of the candidate's new edge. The ordering is
     * implementation-defined (currently new_edge[0] is the case-selector vertex).
     */
    virtual bool swap_edge_44_accept_case(const std::array<size_t, 2>& new_edge) { return true; }
    /**
     * @brief User specified preparations and desideratas for a 5-6 edge swap before changing the
     * connectivity
     *
     * @param t edge Tuple to be swaped
     * @return true if the preparation succeed
     */
    virtual bool swap_edge_56_before(const Tuple& t) { return true; }
    /**
     * @brief User specified energy to decide which of the 5 possible orientations should be
     * chosen.
     *
     * Accepts the last shown orientation if not overridden.
     *
     * @param tets New tets after performing a 5-6 swap.
     * @param op_case The operation case, where 0 are the tets before swap.
     * @return energy The swap giving the tets with the lowest energy are chosen.
     */
    virtual double swap_edge_56_energy(
        const std::vector<std::array<size_t, 4>>& tets,
        const int op_case)
    {
        return -op_case;
    }
    /**
     * @brief User specified modifications and desideratas for after a 5-6 edge swap
     *
     * @param t edge Tuple that's swaped
     * @return true if the modification succeed
     */
    virtual bool swap_edge_56_after(const Tuple& t) { return true; }
    /**
     * @brief Filter which of the 5-6 orientations may be chosen.
     *
     * Called for every candidate 5-6 case (identified by its new fan face) BEFORE the energy-based
     * selection; a candidate whose new face is rejected here is not considered. The default accepts
     * everything, so interior edges keep the pure min-energy behavior. `new_face[0]` is the fan
     * apex. A derived mesh can override this to force a specific retetrahedralization (e.g. tetwild
     * forces the fan that realizes a surface diagonal flip).
     *
     * @param new_face The candidate's new fan face; new_face[0] is the fan apex.
     * @return true if this candidate case is allowed.
     */
    virtual bool swap_edge_56_accept_case(const std::array<size_t, 3>& new_face) { return true; }
    /**
     * @brief User specified preparations and desideratas for an 3-2 edge swap before changing the
     * conenctivity
     *
     * @param t edge Tuple to be swaped
     * @return true if the preparation succeed
     */
    virtual bool swap_edge_before(const Tuple& t) { return true; }
    /**
     * @brief User specified modifications and desideratas for after a 3-2 edge swap
     *
     * @param t edge Tuple that's swaped
     * @return true if the modification succeed
     */
    virtual bool swap_edge_after(const Tuple& t) { return true; }
    /**
     * @brief User specified preparations and desideratas for an 2-3 face swap befroe changing the
     * geometry
     *
     * @param t edge Tuple to be swaped
     * @return true if the preparation succeed
     */
    virtual bool swap_face_before(const Tuple& t) { return true; }
    /**
     * @brief User specified modifications and desideratas for after a 2-3 face swap
     *
     * @param t edge Tuple that's swaped
     * @return true if the modification succeed
     */
    virtual bool swap_face_after(const Tuple& t) { return true; }
    /**
     * @brief  User specified preparations and desideratas for smoothing a vertex
     *
     * @param t Tuple refering to a vertex Tuple
     * @return true if the preparation succeed
     */
    virtual bool smooth_before(const Tuple& t) { return true; }
    /**
     * @brief  User specified modifications and desideratas for after smoothing a vertex
     *
     * @param t Tuple refering to a vertex
     * @return true if the preparation succeed
     */
    virtual bool smooth_after(const Tuple& t) { return true; }

    /**
     * @brief User specified preparations and desideratas for a face split before changing the
     * connectivity.
     * @param t The face tuple to be split.
     * @return true if the preparation succeed.
     */
    virtual bool split_face_before(const Tuple& t) { return true; }

    /**
     * @brief Compute the attributes for the added simplices.
     *
     * User specified modifications and desideratas for after a face split
     * @param t The face tuple to be split.
     * @return true if the modification succeed
     */
    virtual bool split_face_after(const Tuple& t) { return true; }

    /**
     * @brief User specified preparations and desideratas for a tet split before changing the
     * connectivity.
     * @param t The tet tuple to be split.
     * @return true if the preparation succeed.
     */
    virtual bool split_tet_before(const Tuple& t) { return true; }

    /**
     * @brief Compute the attributes for the added simplices.
     *
     * User specified modifications and desideratas for after a tet split
     * @param t The tet tuple to be split.
     * @return true if the modification succeed
     */
    virtual bool split_tet_after(const Tuple& t) { return true; }

    // virtual void resize_vertex_mutex(size_t v) {}

public:
    /**
     * @brief get a Tuple from global tetra index and __local__ edge index (from 0-5).
     *
     * @param tid Global tetra index
     * @param local_eid local edge index
     */
    Tuple tuple_from_edge(size_t tid, int local_eid) const;
    /**
     * @brief get a Tuple from global vids of the 2 end of an edge
     *
     * @param vids an array of the 2 vertex id of the edge
     */
    Tuple tuple_from_edge(const std::array<size_t, 2>& vids) const;

    /**
     * @brief get a Tuple from global tetra index and __local__ face index (from 0-3).
     *
     * @param tid Global tetra index
     * @param local_fid local face index
     */
    Tuple tuple_from_face(size_t tid, int local_fid) const;

    /**
     * @brief get a Tuple and the global face index from global vertex index of the face.
     *
     * @param vids Global vertex index of the face
     */
    std::tuple<Tuple, size_t> tuple_from_face(const std::array<size_t, 3>& vids) const;
    /**
     * @brief tuple_from_face for callers where a missing face is an answer, not a bug.
     *
     * The asserting form is right for the many callers that ask for a face they know exists.
     * collapse_edge_after is not one of them: it asks for a face across the merged vertex that
     * the collapse may have just removed, and it already has a branch for that case.
     */
    std::optional<std::tuple<Tuple, size_t>> try_tuple_from_face(
        const std::array<size_t, 3>& vids) const;

    /**
     * @brief Lowest tet id incident to all three vertices, or size_t(-1) if there is none.
     *
     * Costs O(smallest incident-tet fan) rather than O(largest), which matters when the
     * fans are skewed -- see the implementation for the case that motivated it.
     */
    size_t lowest_common_tet(size_t v0_id, size_t v1_id, size_t v2_id) const;

    /**
     * @brief Number of tets incident to a vertex, in O(1).
     *
     * Around 20-30 on a well-shaped mesh. Worth checking before anything that walks the
     * one ring, since a degenerate mesh can push it into the thousands.
     */
    size_t vertex_valence(const size_t vid) const
    {
        return m_vertex_connectivity[vid].m_conn_tets.size();
    }
    std::tuple<Tuple, size_t> tuple_from_face(const simplex::Face& f) const;

    /**
     * @brief get a Tuple from global vertex index
     *
     * @param vid Global vertex index
     */
    Tuple tuple_from_vertex(size_t vid) const;

    /**
     * @brief get a Tuple from global tetra index
     *
     * @param tid Global tetra index
     */
    Tuple tuple_from_tet(size_t tid) const;

    /**
     * @brief Get a Tuple from global vertex IDs.
     *
     */
    Tuple tuple_from_vids(size_t vid0, size_t vid1, size_t vid2, size_t vid3) const;

    simplex::Tet simplex_from_tet(const Tuple& t) const;
    simplex::Tet simplex_from_tet(const size_t tid) const;
    simplex::Face simplex_from_face(const Tuple& t) const;
    simplex::Edge simplex_from_edge(const Tuple& t) const;


    /**
     * @brief wrapper function from Tuple::switch_vertex
     */
    Tuple switch_vertex(const Tuple& t) const
    {
        auto loc = t.switch_vertex(*this);
        check_tuple_validity(loc);
        return loc;
    }
    /**
     * @brief wrapper function from Tuple::switch_edge
     */
    Tuple switch_edge(const Tuple& t) const
    {
        auto loc = t.switch_edge(*this);
        check_tuple_validity(loc);
        return loc;
    }
    /**
     * @brief wrapper function from Tuple::switch_face
     */
    Tuple switch_face(const Tuple& t) const
    {
        auto loc = t.switch_face(*this);
        check_tuple_validity(loc);
        return loc;
    }
    /**
     * @brief wrapper function from Tuple::switch_tetrahedron
     */
    std::optional<Tuple> switch_tetrahedron(const Tuple& t) const
    {
        auto loc = t.switch_tetrahedron(*this);
        if (loc.has_value()) check_tuple_validity(loc.value());
        return loc;
    }

    /**
     * @brief Get the one ring tets for a vertex
     *
     * @param t tuple pointing to a vertex
     * @return one-ring
     */
    std::vector<Tuple> get_one_ring_tets_for_vertex(const Tuple& t) const;
    /**
     * @brief Get the one ring tids for vertex
     *
     * @param t a Tuple that refers to a vertex
     * @return std::vector<size_t> a vector of vids
     */
    const std::vector<size_t>& get_one_ring_tids_for_vertex(const Tuple& t) const;
    const std::vector<size_t>& get_one_ring_tids_for_vertex(const size_t vid) const;

    /**
     * @brief Get the one ring vertices for a vertex
     *
     * @param t tuple pointing to a vertex
     * @return a vector of Tupels that refers to the one-ring vertices
     */
    std::vector<Tuple> get_one_ring_vertices_for_vertex(const Tuple& t) const;
    /**
     * @brief Get the one ring vids for vertex
     *
     * @param vid size_t type vertex id
     * @param[output] cache stores a verctor of vids with duplicate
     * @return std::vector<size_t> vectotr of one-ring vids
     */
    std::vector<size_t> get_one_ring_vids_for_vertex(size_t vid, std::vector<size_t>& cache);
    /**
     * @brief Get the one ring vids for vertex
     *
     * @param vid size_t type vertex id
     * @return std::vector<size_t> a vecotr of unique one-ring vids
     */
    std::vector<size_t> get_one_ring_vids_for_vertex(size_t vid) const;

    /**
     * @brief Calls f(eid) once for each edge incident to vid, eid being the id Tuple::eid() gives
     * that edge, until f returns true; returns whether it did.
     *
     * Tuple::eid() names an edge by the lowest tet holding both its vertices. m_conn_tets is
     * sorted, so walking vid's tets in order, the first one that holds a neighbour u is that
     * tet: one pass over the fan, with no one-ring sort and no set intersection per neighbour.
     * Edges come in fan order, not neighbour order.
     */
    template <typename F>
    bool for_each_incident_edge_eid(size_t vid, F&& f) const
    {
        // local edge id (as in m_local_edges) of the tet's local vertices a, b
        static constexpr int local_edge[4][4] = {
            {-1, 0, 2, 3},
            {0, -1, 1, 4},
            {2, 1, -1, 5},
            {3, 4, 5, -1}};
        constexpr size_t n_inline = 64;
        size_t inline_seen[n_inline];
        std::vector<size_t> heap_seen;
        size_t n_seen = 0;
        const auto seen = [&](size_t u) {
            const size_t* b = heap_seen.empty() ? inline_seen : heap_seen.data();
            return std::find(b, b + n_seen, u) != b + n_seen;
        };
        const auto add = [&](size_t u) {
            if (heap_seen.empty() && n_seen == n_inline) {
                heap_seen.assign(inline_seen, inline_seen + n_inline);
            }
            if (heap_seen.empty()) {
                inline_seen[n_seen] = u;
            } else {
                heap_seen.push_back(u);
            }
            ++n_seen;
        };
        for (const size_t t : m_vertex_connectivity[vid].m_conn_tets) {
            const auto& tet = m_tet_connectivity[t];
            const int a = tet.find(vid);
            for (int k = 0; k < 4; ++k) {
                if (k == a || seen(tet[k])) continue;
                add(tet[k]);
                if (f(t * 6 + size_t(local_edge[a][k]))) return true;
            }
        }
        return false;
    }
    /**
     * @brief Duplicate of the function TetMesh::get_one_ring_vids_for_vertex
     *
     */
    std::vector<size_t> get_one_ring_vids_for_vertex_adj(size_t vid) const;
    /**
     * @brief Duplicate of the function TetMesh::get_one_ring_vids_for_vertex
     *
     */
    std::vector<size_t> get_one_ring_vids_for_vertex_adj(size_t vid, std::vector<size_t>& cache);

    /**
     * @brief Get the incident tets for edge
     *
     * @param t tuple pointing to an edge
     * @return incident tets
     */
    std::vector<Tuple> get_incident_tets_for_edge(const Tuple& t) const;
    std::vector<Tuple> get_incident_tets_for_edge(const size_t vid0, const size_t vid1) const;

    std::vector<size_t> get_incident_tids_for_edge(const Tuple& t) const;
    std::vector<size_t> get_incident_tids_for_edge(const size_t vid0, const size_t vid1) const;

    /**
     * @brief Get the one ring tets for edge
     *
     * @param t tuple pointing to an edge
     * @return one ring
     */
    std::vector<Tuple> get_one_ring_tets_for_edge(const Tuple& t) const;

    /**
     * @brief
     *
     * @param m
     * @return std::vector<std::array<size_t,3>>
     */
    std::vector<std::array<size_t, 3>> vertex_adjacent_boundary_faces(const Tuple& t) const;
    /**
     * Positively oriented 4 vertices (represented by Tuples) in a tetra.
     * @return std::array<Tuple, 4> each tuple owns a different vertex.
     */
    std::array<Tuple, 4> oriented_tet_vertices(const Tuple& t) const;
    /**
     * Positively oriented 4 vertices ids in a tetra.
     * @return std::array<size_t, 4> of the vertex ids.
     */
    std::array<size_t, 4> oriented_tet_vids(const Tuple& t) const;
    std::array<size_t, 4> oriented_tet_vids(const size_t tid) const;
    /**
     * @brief Get the 3 vertices of a face represented by Tuple
     *
     * @param t
     * @return std::array<Tuple, 3> an array of 3 Tuple points to the 3 vertices of a face
     */
    std::array<Tuple, 3> get_face_vertices(const Tuple& t) const;
    std::array<size_t, 3> get_face_vids(const Tuple& t) const;

    /**
     * @brief get the 6 edges of a tet represented by Tuples
     *
     * @param t
     * @return std::array<Tuple, 6> an array of 6 Tuples pointing to the 6 edges of a tet that share
     * the same tid
     */
    std::array<Tuple, 6> tet_edges(const Tuple& t) const;
    /**
     * wrapper function for Tuple::check_validity
     */
    void check_tuple_validity(const Tuple& t) const { t.check_validity(*this); }
    /**
     * @brief checks the validity of the connectivity of the mesh. Including the validity of each
     * Tuple
     *
     * @return true if the mesh is valid
     */
    bool check_mesh_connectivity_validity() const;
    /**
     * @brief remove the tetrahedrons in the mesh that have given tet ids
     *
     * @param tids
     */
    void remove_tets_by_ids(const std::vector<size_t>& tids)
    {
        // A face or edge attribute lives at ONE canonical slot, (lowest incident tet) * 4
        // or 6 + local index. Deleting a tet that is a simplex's canonical owner silently
        // re-canonicalizes the simplex onto a surviving tet whose cell was never
        // maintained -- the operations only ever write the canonical slot -- so the
        // surviving cell holds stale garbage. Measured: after filtering, interior faces
        // read back m_is_surface_fs = true 0.12 (eps 0.09) from the real surface, and the
        // extracted "tracked surface" grows phantom triangles. Migrate every attribute
        // whose owner dies to the simplex's new owner BEFORE touching the connectivity.
        if (p_face_attrs != nullptr || p_edge_attrs != nullptr) {
            std::vector<bool> removed(tet_capacity(), false);
            for (const size_t tid : tids) {
                removed[tid] = true;
            }
            for (const size_t tid : tids) {
                const auto& tconn = m_tet_connectivity[tid];
                if (p_face_attrs != nullptr) {
                    for (int lf = 0; lf < 4; ++lf) {
                        std::array<size_t, 3> vids = {
                            {tconn[m_local_faces[lf][0]],
                             tconn[m_local_faces[lf][1]],
                             tconn[m_local_faces[lf][2]]}};
                        // The face's other incident tet, if any.
                        auto common = set_intersection(
                            m_vertex_connectivity[vids[0]].m_conn_tets,
                            m_vertex_connectivity[vids[1]].m_conn_tets);
                        common =
                            set_intersection(common, m_vertex_connectivity[vids[2]].m_conn_tets);
                        size_t other = std::numeric_limits<size_t>::max();
                        for (const size_t t : common) {
                            if (t != tid) {
                                other = t;
                            }
                        }
                        // Migrate only when this tet was the canonical owner (tid < other)
                        // and the other side survives; other < tid means the attribute
                        // already lives on the survivor.
                        if (other == std::numeric_limits<size_t>::max() || removed[other] ||
                            other < tid) {
                            continue;
                        }
                        std::array<size_t, 3> sorted = vids;
                        std::sort(sorted.begin(), sorted.end());
                        for (int lo = 0; lo < 4; ++lo) {
                            std::array<size_t, 3> ovids = {
                                {m_tet_connectivity[other][m_local_faces[lo][0]],
                                 m_tet_connectivity[other][m_local_faces[lo][1]],
                                 m_tet_connectivity[other][m_local_faces[lo][2]]}};
                            std::sort(ovids.begin(), ovids.end());
                            if (ovids == sorted) {
                                p_face_attrs->move(tid * 4 + lf, other * 4 + lo);
                                break;
                            }
                        }
                    }
                }
                if (p_edge_attrs != nullptr) {
                    for (int le = 0; le < 6; ++le) {
                        const size_t v0 = tconn[m_local_edges[le][0]];
                        const size_t v1 = tconn[m_local_edges[le][1]];
                        const auto fan = set_intersection(
                            m_vertex_connectivity[v0].m_conn_tets,
                            m_vertex_connectivity[v1].m_conn_tets);
                        // Only the canonical owner migrates, once, to the lowest survivor.
                        if (fan.empty() || fan.front() != tid) {
                            continue;
                        }
                        size_t new_owner = std::numeric_limits<size_t>::max();
                        for (const size_t t : fan) {
                            if (!removed[t]) {
                                new_owner = t; // fan is sorted ascending; first kept wins
                                break;
                            }
                        }
                        if (new_owner == std::numeric_limits<size_t>::max()) {
                            continue; // the edge dies with its whole fan
                        }
                        for (int lo = 0; lo < 6; ++lo) {
                            const size_t w0 = m_tet_connectivity[new_owner][m_local_edges[lo][0]];
                            const size_t w1 = m_tet_connectivity[new_owner][m_local_edges[lo][1]];
                            if ((w0 == v0 && w1 == v1) || (w0 == v1 && w1 == v0)) {
                                p_edge_attrs->move(tid * 6 + le, new_owner * 6 + lo);
                                break;
                            }
                        }
                    }
                }
            }
        }

        for (size_t tid : tids) {
            m_tet_connectivity[tid].m_is_removed = true;
            for (int j = 0; j < 4; j++)
                vector_erase(m_vertex_connectivity[m_tet_connectivity[tid][j]].m_conn_tets, tid);
        }
        for (auto& v : m_vertex_connectivity) {
            if (v.m_is_removed) continue;
            if (v.m_conn_tets.empty()) v.m_is_removed = true;
        }
        if (m_surface_history) resync_surface_history();
        if (m_curve_history) resync_curve_history(tracked_edges());
    }
    bool m_collapse_check_link_condition = true; // classical link condition
    bool m_collapse_check_topology = false; // sanity check
    bool m_collapse_check_manifold = true; // manifoldness check after collapse

private:
    // `ok` is set to false if the operation ran out of preallocated tet slots; in
    // that case no connectivity is mutated and the caller must abort the operation.
    std::map<size_t, VertexConnectivity> operation_update_connectivity_impl(
        std::vector<size_t>& affected_tid,
        const std::vector<std::array<size_t, 4>>& new_tet_conn,
        bool& ok);
    void operation_failure_rollback_imp(
        std::map<size_t, VertexConnectivity>& rollback_vert_conn,
        const std::vector<size_t>& affected,
        const std::vector<size_t>& new_tet_id,
        const std::vector<TetrahedronConnectivity>& old_tets);
    std::map<size_t, VertexConnectivity> operation_update_connectivity_impl(
        const std::vector<size_t>& remove_id,
        const std::vector<std::array<size_t, 4>>& new_tet_conn,
        std::vector<size_t>& allocate_id,
        bool& ok);
    static std::vector<TetrahedronConnectivity> record_old_tet_connectivity(
        const SlotPool<TetrahedronConnectivity>& conn,
        const std::vector<size_t>& tets)
    {
        std::vector<TetrahedronConnectivity> tet_conn;
        for (size_t i : tets) {
            tet_conn.push_back(conn[i]);
        }
        return tet_conn;
    }

public:
    void start_protect_attributes()
    {
        if (p_vertex_attrs) {
            p_vertex_attrs->begin_protect();
        }
        if (p_edge_attrs) {
            p_edge_attrs->begin_protect();
        }
        if (p_face_attrs) {
            p_face_attrs->begin_protect();
        }
        if (p_tet_attrs) {
            p_tet_attrs->begin_protect();
        }
    }

    void release_protect_attributes()
    {
        if (p_vertex_attrs) {
            p_vertex_attrs->end_protect();
        }
        if (p_edge_attrs) {
            p_edge_attrs->end_protect();
        }
        if (p_face_attrs) {
            p_face_attrs->end_protect();
        }
        if (p_tet_attrs) {
            p_tet_attrs->end_protect();
        }
    }

    void rollback_protected_attributes()
    {
        if (p_vertex_attrs) {
            p_vertex_attrs->rollback();
        }
        if (p_edge_attrs) {
            p_edge_attrs->rollback();
        }
        if (p_face_attrs) {
            p_face_attrs->rollback();
        }
        if (p_tet_attrs) {
            p_tet_attrs->rollback();
        }
    }

public:
    /// @see wmtk::threading::VertexMutex. Aliased rather than nested so TriMesh and TetMesh
    /// cannot drift apart again -- they already had.
    using VertexMutex = wmtk::threading::VertexMutex;

private:
    std::vector<VertexMutex> m_vertex_mutex;

    bool try_set_vertex_mutex(const Tuple& v, int threadid)
    {
        bool got = m_vertex_mutex[v.vid(*this)].trylock();
        if (got) m_vertex_mutex[v.vid(*this)].set_owner(threadid);
        return got;
    }
    bool try_set_vertex_mutex(size_t vid, int threadid)
    {
        bool got = m_vertex_mutex[vid].trylock();
        if (got) m_vertex_mutex[vid].set_owner(threadid);
        return got;
    }

    void unlock_vertex_mutex(const Tuple& v) { m_vertex_mutex[v.vid(*this)].unlock(); }
    void unlock_vertex_mutex(size_t vid) { m_vertex_mutex[vid].unlock(); }

    /**
     * @brief Per-thread buffers for the n-ring lock, so a lock acquisition allocates nothing.
     *
     * `stamp[vid] == epoch` marks a vertex already in the ball being built; the epoch is
     * bumped per acquisition instead of clearing the vector.
     */
    struct RingLockScratch
    {
        std::vector<uint32_t> stamp;
        uint32_t epoch = 0;
        std::vector<size_t> frontier;
        std::vector<size_t> next;
        std::vector<size_t> one_ring;
    };
    wmtk::threading::enumerable_thread_specific<RingLockScratch> m_ring_lock_scratch;

    std::shared_ptr<history::TrackedSurfaceRecorder> m_surface_history;
    /// The tracked faces around the operation this thread is in, as they were before it.
    wmtk::threading::enumerable_thread_specific<std::vector<std::array<size_t, 3>>>
        m_surface_history_before;
    /// An operation's tracked faces before it changes the mesh, and at its commit point, which
    /// returns the range of surface edits it made.
    void surface_history_before(const std::vector<size_t>& vs, bool all);
    std::array<size_t, 2> surface_history_commit(
        history::EditKind kind,
        std::vector<size_t> v,
        const std::vector<size_t>& vs_after,
        bool all);

    std::shared_ptr<history::TrackedCurveRecorder> m_curve_history;
    /// The tracked edges around the operation this thread is in, as they were before it.
    wmtk::threading::enumerable_thread_specific<std::vector<std::array<size_t, 2>>>
        m_curve_history_before;
    /// The tracked edges at the vertices `vs`, each with its smaller vertex first. Reads only the
    /// tets at those vertices, which an operation holding them may read: an edge's slot is its
    /// lowest tet's, the first tet of a corner's fan to hold it, since fans are sorted.
    std::vector<std::array<size_t, 2>> tracked_edges_around(const std::vector<size_t>& vs) const;
    void curve_history_before(const std::vector<size_t>& vs);
    /// Reports the operation to the curve recorder: the tracked edges at `vs_after` against those
    /// curve_history_before() saw, and the vertices it wrote (the vertex journal, so call it
    /// before release_protect_attributes()).
    void curve_history_commit(
        history::EditKind kind,
        std::vector<size_t> v,
        const std::vector<size_t>& vs_after);

    /// The volume history being recorded (TetMesh.cpp): its recorder, the positions it is given,
    /// and the tets around the operation each thread is in, as they were before it.
    struct VolumeRecording;
    std::shared_ptr<VolumeRecording> m_volume_history;
    /// The tets at the vertices `vs`, with what a volume history keeps of them.
    history::VolumeCapture volume_capture(const std::vector<size_t>& vs) const;
    /// An operation's tets before it changes the mesh, and at its commit point, given the
    /// surface edits it made: recorded if it made any.
    void volume_history_before(const std::vector<size_t>& vs);
    void volume_history_commit(
        history::VolumeOp op,
        std::array<size_t, 2> surface_edits,
        const std::vector<size_t>& op_vertices,
        const std::vector<size_t>& vs_after);
    /// The vertices of the tets `tids`, sorted.
    std::vector<size_t> vertices_of_tets(const std::vector<size_t>& tids) const;

    /// The n-ring BFS. @p mark is the release-stack watermark to unwind to on failure.
    bool lock_vertex_ball(const size_t* seeds, size_t n_seeds, int threadid, int n, size_t mark);

    /// See m_check_smoothing_stays_in_star; throws, after dropping the record, if the check fails.
    void check_smoothing_stayed_in_star(size_t vid);

protected:
    void resize_vertex_mutex(size_t v)
    {
        if (m_vertex_mutex.size() < v) m_vertex_mutex.resize(v);
    }

public:
    wmtk::threading::enumerable_thread_specific<std::vector<size_t>> mutex_release_stack;
    wmtk::threading::enumerable_thread_specific<std::vector<size_t>> get_one_ring_cache;

    // void init(size_t n_vertices, const std::vector<std::array<size_t, 4>>& tets);
    int release_vertex_mutex_in_stack();
    /**
     * @brief Release the mutexes taken since the release stack held @p mark entries.
     *
     * Unwinding to a watermark rather than clearing the whole stack is what lets one lock
     * acquisition be composed out of several, and what lets a failed acquisition leave the
     * caller's own locks alone. `release_vertex_mutex_in_stack()` is this with mark = 0.
     */
    int release_vertex_mutex_to(size_t mark);

    /**
     * @brief Lock every vertex within graph distance @p n of @p v, the seed included.
     *
     * A true breadth-first ball, expanded only through vertices this thread holds, so every
     * connectivity read is made under a lock. On failure it releases exactly what it took and
     * returns false; the caller must not assume anything about the mesh afterwards.
     *
     * n == 0 locks the seed alone; n == 1 the seed and its one-ring, and so on. Sizing the
     * ball is the caller's job: an operation must claim every vertex it READS as well as
     * every vertex it writes, which for an operation that also re-smooths a k-ring means k+1
     * (smoothing a vertex reads its one-ring and writes the quality of its incident cells).
     *
     * @warning This is NOT a drop-in replacement for the *_two_ring / *_one_ring helpers
     * below, which claim a strictly smaller set. Read the note on them before "simplifying"
     * one into the other -- in 3D it has a very large, measured cost.
     */
    bool try_set_vertex_mutex_n_ring(const Tuple& v, int threadid, int n);
    bool try_set_vertex_mutex_n_ring(size_t vid, int threadid, int n);
    /**
     * @brief try_set_vertex_mutex_n_ring seeded from both ends of an edge.
     */
    bool try_set_edge_mutex_n_ring(const Tuple& e, int threadid, int n);
    /**
     * @brief try_set_vertex_mutex_n_ring seeded from the three vertices of a face.
     */
    bool try_set_face_mutex_n_ring(size_t v1, size_t v2, size_t v3, int threadid, int n);

    /**
     * @name Ring lockers -- NOT balls
     *
     * The helpers below are the ones every pass actually uses, and **none of the two-ring
     * ones claims the ball its name suggests**. Each walks the ring with
     *
     *     if (m_vertex_mutex[w].get_owner() == threadid) continue;
     *
     * and that `continue` skips the EXPANSION as well as the lock. So a vertex this thread
     * already holds contributes none of its neighbours. In try_set_edge_mutex_two_ring the
     * effect is systematic rather than incidental: v2 is locked up front, so walking v1's
     * ring skips straight past it, and by the time v2's ring is walked almost everything in
     * it is already owned from v1's expansion and is skipped in turn. What comes out is
     * roughly *2-ring(v1) union N(v2)* -- the vertices at distance 2 from v2 and 3 from v1
     * are simply not claimed. The face variants compose the same helper three times and
     * inherit the same shortfall.
     *
     * **This is deliberate, and swapping in try_set_vertex_mutex_n_ring is a performance
     * regression, not a cleanup.** Measured: routing the passes through the complete ball
     * cost +80% wall clock on the 14 challenging tetwild models at 16 threads (844s -> 1522s),
     * against -0.4% on the 16 challenging triwild ones. 3D is where it hurts, because a tet
     * vertex has ~30 neighbours and the honest 2-ring ball is enormous next to what these
     * claim.
     *
     * It is also a coverage-vs-name mismatch rather than a known race. What the operations
     * rely on is that the whole ONE-ring of the seed simplex is held, and that they do hold:
     * the outer loops lock every unowned neighbour directly and only skip expanding through
     * owned ones, so `{v1, v2} u N(v1) u N(v2)` is always claimed. That set is the operation's
     * entire write set, and two operations interfere only if their one-rings meet -- in which
     * case they contend on the shared vertex and serialise. The second ring is defensive
     * margin. No failing case is known for the part that is missing; if you find one, the fix
     * is to widen the specific pass that needs it via try_set_vertex_mutex_n_ring, not to
     * widen all of them.
     *
     * A caller that genuinely needs a complete ball asks for one explicitly, as the 2D
     * coarsening pass does: it re-smooths a k-ring, so it writes the k-ring and reads the
     * (k+1)-ring, well past what a plain collapse claims.
     * @{
     */
    /// Lock v's one-ring and, partially, its two-ring. See the note above.
    bool try_set_vertex_mutex_two_ring(const Tuple& v, int threadid);
    /// try_set_vertex_mutex_two_ring reached through vids rather than Tuples.
    bool try_set_vertex_mutex_two_ring_vid(const Tuple& v, int threadid);
    /// try_set_vertex_mutex_two_ring reached through vids rather than Tuples.
    bool try_set_vertex_mutex_two_ring_vid(size_t v, int threadid);
    /// Lock the edge's one-ring and, partially, its two-ring. See the note above.
    bool try_set_edge_mutex_two_ring(const Tuple& e, int threadid = 0);
    /// Lock the face's one-ring and, partially, its two-ring. See the note above.
    bool try_set_face_mutex_two_ring(const Tuple& f, int threadid = 0);
    /// Lock the face's one-ring and, partially, its two-ring. See the note above.
    bool try_set_face_mutex_two_ring(
        const Tuple& v1,
        const Tuple& v2,
        const Tuple& v3,
        int threadid = 0);
    /// Lock the face's one-ring and, partially, its two-ring. See the note above.
    bool try_set_face_mutex_two_ring(size_t v1, size_t v2, size_t v3, int threadid = 0);
    /// Lock v and its one-ring. Complete, unlike the two-ring family.
    bool try_set_vertex_mutex_one_ring(const Tuple& v, int threadid = 0);
    /** @} */

public:
    /**
     * @brief perform the given function for each edge
     *
     */
    void for_each_edge(const std::function<void(const TetMesh::Tuple&)>&);
    /**
     * @brief perform the given function for each vertex
     *
     */
    void for_each_vertex(const std::function<void(const TetMesh::Tuple&)>&);
    /**
     * @brief perform the given function for each tet
     *
     */
    void for_each_tetra(const std::function<void(const TetMesh::Tuple&)>&);
    int NUM_THREADS = 0;

public:
    // substructure functionality

    /**
     * @brief Is a vertex part of the substructure
     *
     * @param vid Vertex ID
     */
    virtual bool vertex_is_on_surface(const size_t vid) const { return false; }

    /**
     * @brief Is a face part of the substructure
     *
     * @param fid Face ID
     */
    virtual bool face_is_on_surface(const size_t fid) const { return false; }

    /**
     * @brief Get all faces on the surface that are incident to vid.
     *
     * @param vid Vertex ID
     */
    simplex::SimplexCollection get_surface_faces_for_vertex(const size_t vid) const;

    /**
     * @brief Get all faces on the surface that are incident to the edge.
     *
     * @param vids The vertex IDs of the edge
     */
    simplex::SimplexCollection get_surface_faces_for_edge(const std::array<size_t, 2>& vids) const;
    /**
     * @brief Get the number of surface faces incident to the edge.
     *
     * @param vids The vertex IDs of the edge
     */
    size_t get_num_surface_faces_for_edge(const std::array<size_t, 2>& vids) const;


    /**
     * @brief Compute the vertex order for a single vertex.
     *
     * This is expensive. It is recommended to store the vertex order as vertex attribute and only
     * compute it once.
     *
     * @param vid Vertex ID
     */
    size_t compute_vertex_order(const size_t vid) const;

    /**
     * @brief Get the order of a vertex
     *
     * The order of a vertex in a TetMesh is as follows:
     * 0: vertex is not on the surface
     * 1: vertex is on the surface
     * 2: vertex is on the surface boundary or a non-manifold edge
     * 3: vertex is at the boundary of a non-manifold edge or a non-manifold vertex
     *
     * Computing the vertex order is expensive. It is recommended to store the vertex order as a
     * vertex attribute and override this method.
     *
     * @param vid Vertex ID
     */
    virtual size_t get_order_of_vertex(const size_t vid) const { return compute_vertex_order(vid); }

    /**
     * @brief Compute the order of an edge.
     *
     * The order of an edge in a TetMesh is as follows:
     * 0: the edge is not on the surface
     * 1: the edge is on the surface
     * 2: the edge is on the surface boundary or non-manifold
     *
     * @param vids The vertex IDs of the edge
     */
    size_t get_order_of_edge(const std::array<size_t, 2>& vids) const;

    /**
     * @brief The orders substructure_link_condition consults, overridable so an application
     * can widen the 1D substructure beyond what the surface complex derives.
     *
     * The paper's condition is written in terms of simplex orders; TetOptimizerMesh overrides
     * these so an input FEATURE edge counts as order 2 (and its endpoints accordingly) without
     * touching the meaning of get_order_of_* anywhere else -- the feature tags are
     * deliberately not part of the order classification.
     */
    virtual size_t substructure_order_of_edge(const std::array<size_t, 2>& vids) const
    {
        return get_order_of_edge(vids);
    }
    virtual size_t substructure_order_of_vertex(const size_t vid) const
    {
        return get_order_of_vertex(vid);
    }
    /**
     * @brief One-ring vertices x of `vid` where (vid, x) is 1D substructure NOT derivable
     * from the surface complex (feature edges through the interior, for instance). The link
     * condition's order-2 edge collection walks surface faces and would never see them.
     */
    virtual void substructure_feature_neighbors(size_t, std::vector<size_t>&) const {}

    /**
     * @brief Link condition that also considers substructures.
     *
     * Implementation based on the pseudo code from the paper:
     * Vivodtzev et. al. - Substructure Topology Preserving Simplification of Tetrahedral Meshes
     *
     * The math and the pseudo code in the paper contain errors! The theory itself is correct.
     *
     * The link condition must be evaluated for the mesh and all substructures (surfaces, lines,
     * points). If there is a substructure simplex in the star, the simplex is extended with a dummy
     * vertex (e.g., an edge becomes a face) and this extended simplex must also be considered for
     * the link.
     */
    bool substructure_link_condition(const Tuple& e_tuple) const;
};


} // namespace wmtk
