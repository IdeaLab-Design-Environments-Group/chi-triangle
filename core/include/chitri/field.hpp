#ifndef CHITRI_FIELD_HPP
#define CHITRI_FIELD_HPP

#include <vector>

#include <Eigen/Core>

#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Per-face cross field (N=4 power field), softly aligned perpendicular to the face's hinges.
namespace chitri {

struct face_mesh {
    int face{};
    Eigen::MatrixXd V;  // #V x 3, flat coordinates with z = 0
    Eigen::MatrixXi F;
};

struct face_field {
    face_mesh mesh;
    Eigen::MatrixXd dirs;              // #F x 4: unit u (x, y) then unit v (x, y); -u and -v complete the cross
    std::vector<int> aligned_triangles;  // triangles that carry a hinge alignment constraint
};

// The face triangle split by params::subdivisions rounds of midpoint subdivision.
face_mesh subdivide_face(const face& f, int rounds);

face_field compute_field(const face& f, const params& p);

// Index of the triangle containing p, or the one with the nearest centroid if p lies outside.
int locate(const face_mesh& m, const vec2& p);

// Angle in [0, pi/4] between direction d and the nearest field direction at p.
double field_angle(const face_field& field, const vec2& p, const vec2& d);

}  // namespace chitri

#endif  // CHITRI_FIELD_HPP
