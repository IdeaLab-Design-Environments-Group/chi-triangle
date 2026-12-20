#ifndef CHITRI_NET_HPP
#define CHITRI_NET_HPP

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

// A closed polyhedron cut along some edges and laid flat: one tile per face, joined by hinges where the
// unfolding tree keeps an edge and by seams where it cuts one.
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
    int parent{-1};               // face this one hangs from in the unfolding tree; -1 for the root
    std::vector<vec2> flat;       // convex, CCW seen from the top side
    std::vector<vec3> folded;
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};  // folded = rotation * (x, y, 0) + offset
    vec3 offset{vec3::Zero()};
    std::vector<face_side> sides;
    std::optional<int> hinge_side;  // non-root faces: the side shared with the parent
    double fold_angle{};            // non-root faces: signed turn about hinge_side's line, flat to folded

    int corners() const { return static_cast<int>(flat.size()); }
    vec3 to_folded(const vec2& p) const;
    vec2 side_point(int side, double t) const;
    double side_length(int side) const;
    vec2 centroid() const;  // mean of the corners
};

struct seam {
    int face_a{};
    int side_a{};
    int face_b{};
    int side_b{};
};

struct hinge {
    int parent{};
    int parent_side{};
    int child{};
    int child_side{};
};

struct net {
    std::vector<face> faces;  // faces[0] is the root, which stays flat
    std::vector<seam> seams;  // each seam once
    std::vector<hinge> hinges;
    std::vector<int> fold_order;  // non-root faces, each folding its whole subtree, leaves first

    // Whether face f lies in the subtree hanging from face top (top included).
    bool in_subtree(int f, int top) const;

    // The face whose fold brings faces a and b to their folded places relative to each other: the last fold
    // on the tree path between them.
    int closing_fold(int a, int b) const;
};

// Regular tetrahedron cut along three edges into one large triangle: a centre face and three flaps that
// fold down, so the top side of every tile ends up outside.
net make_tet_net(double edge_length);

// OBJ mesh (v and f lines, faces CCW seen from outside) unfolded from its largest face along a breadth-first
// tree. Throws std::runtime_error on a malformed or open mesh, or if two flat tiles overlap.
net load_obj_net(const std::string& path, double scale = 1.0);

}  // namespace chitri

#endif  // CHITRI_NET_HPP
