#ifndef CHITRI_NET_HPP
#define CHITRI_NET_HPP

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Core>

// Regular tetrahedron cut along three edges into one large triangle: a centre face and three flaps.
namespace chitri {

using vec2 = Eigen::Vector2d;
using vec3 = Eigen::Vector3d;

enum class side_kind { hinge, seam };

// Side k of a face runs from corner k to corner k+1.
struct face_side {
    side_kind kind{side_kind::hinge};
    int partner_face{-1};
    int partner_side{-1};  // runs the opposite way, so t along this side is 1-t along the partner
};

enum class face_role { centre, flap };

struct face {
    int id{};
    face_role role{face_role::centre};
    std::array<vec2, 3> flat;     // CCW seen from the top side
    std::array<vec3, 3> folded;
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};  // folded = rotation * (x, y, 0) + offset
    vec3 offset{vec3::Zero()};
    std::array<face_side, 3> sides;
    std::optional<int> hinge_side;  // flaps only: the side shared with the centre
    double fold_angle{};            // flaps only: signed rotation about the hinge, flat to folded

    vec3 to_folded(const vec2& p) const;
    vec2 side_point(int side, double t) const;
};

struct seam {
    int face_a{};
    int side_a{};
    int face_b{};
    int side_b{};
};

struct tet_net {
    double edge_length{};
    std::vector<face> faces;  // 0 is the centre, 1..3 the flaps
    std::vector<seam> seams;  // each seam once
};

// Flaps fold down, so the top side of every tile ends up outside.
tet_net make_tet_net(double edge_length);

}  // namespace chitri

#endif  // CHITRI_NET_HPP
