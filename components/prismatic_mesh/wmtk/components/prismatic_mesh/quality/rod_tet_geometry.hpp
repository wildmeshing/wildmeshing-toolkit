#pragma once

#include <wmtk/Types.hpp>
#include <wmtk/envelope/Envelope.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace wmtk::components::prismatic_mesh::quality {

// Captured once at entry to quality repair. Every batch, including restored
// checkpoints, holds to this same surface rather than accumulating tolerances.
class RodTetGeometry
{
public:
    using Point = wmtk::Vector3d;
    using Triangle = std::array<Point, 3>;
    std::vector<Point> points;
    std::vector<Eigen::Vector3i> faces;
    std::vector<uint8_t> joint_faces;
    std::shared_ptr<Envelope> surface;
    std::shared_ptr<Envelope> curve;
    double radius;
    double tolerance;
    bool radius_driven;
    double radius_weight;
    double radius_limit;
    bool face_fitting;
    double face_distance_tolerance_ratio;
    double reference_area = 0;

    struct RadiusSample
    {
        double residual;
        Point gradient;
    };

    struct FaceRadiusSample
    {
        double energy = 0;
        double area = 0;
        double maximum_relative_error = 0;
        std::array<Point, 3> gradient{Point::Zero(), Point::Zero(), Point::Zero()};
    };

    static std::array<Point, 7> triangle_samples(const Triangle& t)
    {
        return {
            t[0],
            t[1],
            t[2],
            .5 * (t[0] + t[1]),
            .5 * (t[1] + t[2]),
            .5 * (t[2] + t[0]),
            (t[0] + t[1] + t[2]) / 3};
    }

    RodTetGeometry(
        const std::vector<Point>& vertices,
        const std::vector<Eigen::Vector3i>& triangles,
        const std::vector<uint8_t>& joints,
        double r,
        double eps,
        const std::vector<std::array<Point, 2>>& segments = {},
        bool use_radius = false,
        double weight = 100,
        bool fit_faces = false,
        double face_tolerance = .1)
        : points(vertices)
        , faces(triangles)
        , joint_faces(joints)
        , radius(r)
        , tolerance(eps)
        , radius_driven(use_radius)
        , radius_weight(weight)
        , radius_limit(2 * r)
        , face_fitting(use_radius && fit_faces)
        , face_distance_tolerance_ratio(face_tolerance)
    {
        if (faces.empty() || faces.size() != joint_faces.size() || !(radius > 0) ||
            !(tolerance > 0))
            throw std::invalid_argument("rod_tet_invalid_geometry_reference");
        if (radius_driven && segments.empty())
            throw std::invalid_argument("rod_tet_radius_field_requires_centerline");
        for (const auto& f : faces)
            reference_area +=
                .5 * (points[f[1]] - points[f[0]]).cross(points[f[2]] - points[f[0]]).norm();
        if (face_fitting &&
            (!(reference_area > 0) || !std::isfinite(face_distance_tolerance_ratio) ||
             !(face_distance_tolerance_ratio > 0)))
            throw std::invalid_argument("rod_tet_invalid_face_fitting_reference");
        if (!radius_driven) {
            surface = std::make_shared<Envelope>(true);
            surface->init(points, faces, tolerance);
        }
        if (!segments.empty()) {
            std::vector<Point> v;
            std::vector<Eigen::Vector2i> e;
            for (const auto& s : segments) {
                if (!s[0].allFinite() || !s[1].allFinite() || s[0] == s[1])
                    throw std::invalid_argument("rod_tet_invalid_centerline_segment");
                e.emplace_back(int(v.size()), int(v.size() + 1));
                v.push_back(s[0]);
                v.push_back(s[1]);
            }
            curve = std::make_shared<Envelope>(true);
            curve->init(v, e, radius_driven ? 2 * radius_limit : radius);
            if (radius_driven) {
                // A face spanning multiple centerline segments can have an
                // interior sample farther from the curve than its vertices.
                // Initialize the bound with the same samples used for checks.
                for (const auto& f : faces)
                    for (const auto& p :
                         triangle_samples({points[f[0]], points[f[1]], points[f[2]]}))
                        radius_limit = std::max(
                            radius_limit,
                            std::sqrt(curve->squared_distance(p)) * (1 + 1e-8));
                curve->init(v, e, 2 * radius_limit);
            }
        }
    }

    RadiusSample radius_sample(const Point& p) const
    {
        Point foot;
        curve->nearest_point(p, foot);
        const Point d = p - foot;
        const double length = d.norm();
        return {
            length / radius - 1,
            length > 1e-12 * radius ? Point(d / (length * radius)) : Point::Zero()};
    }

    FaceRadiusSample face_radius_sample(const Triangle& t) const
    {
        FaceRadiusSample result;
        const Point u = t[1] - t[0], v = t[2] - t[0];
        const Point cross = u.cross(v);
        const double length = cross.norm();
        result.area = .5 * length;
        if (!(length > 0)) return result;
        const Point normal = cross / length;
        std::array<Point, 3> area_gradient;
        area_gradient[1] = .5 * v.cross(normal);
        area_gradient[2] = .5 * normal.cross(u);
        area_gradient[0] = -area_gradient[1] - area_gradient[2];
        // Area weighting makes the objective insensitive to simply duplicating
        // samples by subdividing a face. Include area derivatives in relocation.
        const std::array<std::array<double, 3>, 4> barycentric{
            {{{.5, .5, 0}}, {{0, .5, .5}}, {{.5, 0, .5}}, {{1. / 3, 1. / 3, 1. / 3}}}};
        double mean_squared = 0;
        for (const auto& b : barycentric) {
            const auto sample = radius_sample(b[0] * t[0] + b[1] * t[1] + b[2] * t[2]);
            mean_squared += .25 * sample.residual * sample.residual;
            result.maximum_relative_error =
                std::max(result.maximum_relative_error, std::abs(sample.residual));
            for (int k = 0; k < 3; ++k)
                result.gradient[k] += .5 * result.area * b[k] * sample.residual * sample.gradient;
        }
        result.energy = result.area * mean_squared;
        for (int k = 0; k < 3; ++k) result.gradient[k] += mean_squared * area_gradient[k];
        return result;
    }

    bool point_allowed(const Point& p) const
    {
        if (!p.allFinite()) return false;
        if (radius_driven)
            return curve->squared_distance(p) <= radius_limit * radius_limit * (1 + 1e-10);
        if (surface->is_outside(p)) return false;
        if (!curve) return true;
        Point foot, direction;
        int dimension;
        long long feature;
        surface->nearest_point_feature(p, foot, dimension, direction, feature);
        // Creases/vertices and joint faces use the original offset shape. An
        // ordinary surface face also cannot acquire additional radius error.
        if (dimension != 2 || feature < 0 || size_t(feature) >= joint_faces.size() ||
            joint_faces[size_t(feature)])
            return true;
        const double before = std::abs(std::sqrt(curve->squared_distance(foot)) - radius);
        const double after = std::abs(std::sqrt(curve->squared_distance(p)) - radius);
        return after <= std::max(tolerance, before) + 1e-10 * radius;
    }

    bool triangle_allowed(const Triangle& t) const
    {
        if (radius_driven) {
            for (const auto& p : triangle_samples(t))
                if (!point_allowed(p)) return false;
            return true;
        }
        if (surface->is_outside(t)) return false;
        return point_allowed(t[0]) && point_allowed(t[1]) && point_allowed(t[2]);
    }

    // Exact, full-triangle containment in BOTH directions. This also refuses
    // deleting an old protrusion by mapping onto another nearby surface patch.
    bool covers_reference(
        const std::vector<Point>& vertices,
        const std::vector<Eigen::Vector3i>& triangles) const
    {
        if (radius_driven)
            throw std::logic_error("Old-surface coverage is not a radius-field constraint.");
        if (triangles.empty()) return false;
        Envelope candidate(true);
        candidate.init(vertices, triangles, tolerance);
        for (const auto& f : faces)
            if (candidate.is_outside(Triangle{points[f[0]], points[f[1]], points[f[2]]}))
                return false;
        return true;
    }
};

} // namespace wmtk::components::prismatic_mesh::quality
