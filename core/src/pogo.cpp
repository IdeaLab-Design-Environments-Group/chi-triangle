#include "chitri/pogo.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include <Eigen/Geometry>

namespace chitri {

namespace {

constexpr double parallel_tol = 1e-9;

vec3 lift(const vec2& p) { return {p.x(), p.y(), 0}; }

vec2 inward_normal(const face& f, int side)
{
    const vec2 d = (f.flat[(side + 1) % 3] - f.flat[side]).normalized();
    return {-d.y(), d.x()};  // faces are CCW, so the interior is on the left
}

bool inside(const face& f, const vec2& p)
{
    for (int k = 0; k < 3; ++k) {
        const vec2 e = f.flat[(k + 1) % 3] - f.flat[k];
        const vec2 r = p - f.flat[k];
        if (e.x() * r.y() - e.y() * r.x() < 0) return false;
    }
    return true;
}

// Velocity direction of point x (folded) on a flap turning about its hinge.
vec3 hinge_velocity(const face& f, const vec3& x)
{
    const int s = *f.hinge_side;
    const vec3 h0 = lift(f.flat[s]);
    const vec3 axis = (lift(f.flat[(s + 1) % 3]) - h0).normalized();
    return axis.cross(x - h0);
}

std::optional<pogo_pair> make_pair(const tet_net& net, int seam_id, int pin_face, int pin_side,
                                   int pad_face, double t, const params& p)
{
    const face& pf = net.faces[pin_face];
    const face& qf = net.faces[pad_face];
    pogo_pair q;
    q.seam = seam_id;
    q.pin_face = pin_face;
    q.pad_face = pad_face;
    q.pin = pf.side_point(pin_side, t) + p.pogoPinSetback * inward_normal(pf, pin_side);

    const vec3 base = pf.to_folded(q.pin);
    const vec3 axis = folded_normal(pf);
    const vec3 qn = folded_normal(qf);
    const double denom = qn.dot(axis);
    if (std::abs(denom) < parallel_tol) return std::nullopt;
    q.meet = base + axis * (qn.dot(qf.folded[0] - base) / denom);
    q.pad = (qf.rotation.transpose() * (q.meet - qf.offset)).head<2>();
    if (!inside(qf, q.pad)) return std::nullopt;

    // the later flap closes the seam; take its motion relative to the fixed earlier one
    const face& moving = net.faces[std::max(pin_face, pad_face)];
    const vec3 v = hinge_velocity(moving, q.meet);
    q.axis_angle = std::acos(std::min(1.0, std::abs(v.normalized().dot(axis))));
    if (q.axis_angle > p.pogoMaxAxisAngle) return std::nullopt;
    return q;
}

}  // namespace

vec3 folded_normal(const face& f) { return f.rotation * vec3::UnitZ(); }

std::vector<pogo_pair> pogo_candidates(const tet_net& net, const params& p)
{
    std::vector<pogo_pair> out;
    const double L = net.edge_length;
    const double span = L - 2 * p.pogoCornerInset;
    if (span < 0 || p.pogoPitch <= 0) return out;
    const int count = static_cast<int>(std::floor(span / p.pogoPitch)) + 1;
    const double start = (L - (count - 1) * p.pogoPitch) / 2;

    for (int s = 0; s < static_cast<int>(net.seams.size()); ++s) {
        const seam& sm = net.seams[s];
        for (int k = 0; k < count; ++k) {
            const double t = (start + k * p.pogoPitch) / L;
            if (auto q = make_pair(net, s, sm.face_a, sm.side_a, sm.face_b, t, p)) out.push_back(*q);
            if (auto q = make_pair(net, s, sm.face_b, sm.side_b, sm.face_a, t, p)) out.push_back(*q);
        }
    }
    return out;
}

}  // namespace chitri
