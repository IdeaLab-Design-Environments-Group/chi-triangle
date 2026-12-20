#include "chitri/net.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace chitri {

namespace {

constexpr int flap_count = 3;
constexpr int hinge_side_of_flap = 1;

vec2 midpoint(const vec2& a, const vec2& b) { return (a + b) / 2; }

// Dihedral angle of a regular tetrahedron is acos(1/3); a flap turns by its supplement.
double tet_fold_angle() { return M_PI - std::acos(1.0 / 3.0); }

void fold_about_hinge(face& f, const vec2& h0, const vec2& h1, double angle)
{
    const vec3 a{h0.x(), h0.y(), 0};
    const vec3 axis = vec3{h1.x() - h0.x(), h1.y() - h0.y(), 0}.normalized();
    f.rotation = Eigen::AngleAxisd{angle, axis}.toRotationMatrix();
    f.offset = a - f.rotation * a;
    f.fold_angle = angle;
}

}  // namespace

vec3 face::to_folded(const vec2& p) const { return rotation * vec3{p.x(), p.y(), 0} + offset; }

vec2 face::side_point(int side, double t) const
{
    return (1 - t) * flat[side] + t * flat[(side + 1) % corners()];
}

double face::side_length(int side) const { return (flat[(side + 1) % corners()] - flat[side]).norm(); }

vec2 face::centroid() const
{
    vec2 sum = vec2::Zero();
    for (const vec2& p : flat) sum += p;
    return sum / corners();
}

bool net::in_subtree(int f, int top) const
{
    for (; f >= 0; f = faces[f].parent)
        if (f == top) return true;
    return false;
}

int net::closing_fold(int a, int b) const
{
    // the path's folds are its faces below the common ancestor; fold_order says which comes last
    int last = -1;
    for (const int f : fold_order)
        if (in_subtree(a, f) != in_subtree(b, f)) last = f;
    return last;
}

net make_tet_net(double edge_length)
{
    if (!(edge_length > 0)) throw std::invalid_argument{"edge length must be positive"};
    const double L = edge_length;
    const std::array<vec2, 3> big{vec2{0, 0}, vec2{2 * L, 0}, vec2{L, std::sqrt(3.0) * L}};
    // mid[i] sits between big[i] and big[i+1]
    std::array<vec2, 3> mid;
    for (int i = 0; i < 3; ++i) mid[i] = midpoint(big[i], big[(i + 1) % 3]);

    net out;

    face centre;
    centre.id = 0;
    centre.role = face_role::centre;
    centre.flat = {mid[0], mid[1], mid[2]};
    centre.sides.resize(3);
    // centre side j is the hinge with flap j+1
    for (int j = 0; j < 3; ++j)
        centre.sides[j] = {side_kind::hinge, 1 + (j + 1) % 3, hinge_side_of_flap};
    out.faces.push_back(centre);

    // flap i: corner big[i], then the midpoints after and before it
    for (int i = 0; i < flap_count; ++i) {
        const int next = (i + 1) % 3;
        const int prev = (i + 2) % 3;
        face f;
        f.id = 1 + i;
        f.role = face_role::flap;
        f.parent = 0;
        f.flat = {big[i], mid[i], mid[prev]};
        f.sides = {{side_kind::seam, 1 + next, 2}, {side_kind::hinge, 0, prev}, {side_kind::seam, 1 + prev, 0}};
        f.hinge_side = hinge_side_of_flap;
        // negative turn about the flap's own hinge direction folds it below the sheet
        fold_about_hinge(f, mid[i], mid[prev], -tet_fold_angle());
        out.faces.push_back(f);
        out.hinges.push_back({0, prev, f.id, hinge_side_of_flap});
        out.fold_order.push_back(f.id);
    }

    for (face& f : out.faces) {
        f.folded.clear();
        for (const vec2& p : f.flat) f.folded.push_back(f.to_folded(p));
    }

    for (int i = 0; i < flap_count; ++i) out.seams.push_back({1 + i, 0, 1 + (i + 1) % 3, 2});
    return out;
}

}  // namespace chitri
