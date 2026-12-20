#include "chitri/field.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <igl/upsample.h>

#include "directional_ops.hpp"

namespace chitri {

namespace {

constexpr double on_line_tol = 1e-9;

double cross2(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

vec2 vertex(const face_mesh& m, int t, int k) { return m.V.row(m.F(t, k)).head<2>(); }

bool on_side(const face& f, int side, const vec2& p)
{
    const vec2 a = f.flat[side];
    const vec2 d = (f.flat[(side + 1) % 3] - a).normalized();
    return std::abs(cross2(d, p - a)) < on_line_tol * f.flat[0].norm() + on_line_tol;
}

// Triangles with an edge on a hinge side, each with the hinge's inward normal.
void hinge_constraints(const face& f, const face_mesh& m, std::vector<int>& tris,
                       std::vector<vec2>& normals)
{
    for (int s = 0; s < 3; ++s) {
        if (f.sides[s].kind != side_kind::hinge) continue;
        const vec2 d = (f.flat[(s + 1) % 3] - f.flat[s]).normalized();
        const vec2 n{-d.y(), d.x()};
        for (int t = 0; t < m.F.rows(); ++t) {
            int hits = 0;
            for (int k = 0; k < 3; ++k) hits += on_side(f, s, vertex(m, t, k)) ? 1 : 0;
            if (hits >= 2) {
                tris.push_back(t);
                normals.push_back(n);
            }
        }
    }
}

bool contains(const face_mesh& m, int t, const vec2& p)
{
    for (int k = 0; k < 3; ++k)
        if (cross2(vertex(m, t, (k + 1) % 3) - vertex(m, t, k), p - vertex(m, t, k)) < -on_line_tol)
            return false;
    return true;
}

}  // namespace

face_mesh subdivide_face(const face& f, int rounds)
{
    face_mesh m;
    m.face = f.id;
    Eigen::MatrixXd V(3, 3);
    for (int k = 0; k < 3; ++k) V.row(k) << f.flat[k].x(), f.flat[k].y(), 0;
    Eigen::MatrixXi F(1, 3);
    F << 0, 1, 2;
    igl::upsample(V, F, m.V, m.F, rounds);
    return m;
}

face_field compute_field(const face& f, const params& p)
{
    face_field out;
    out.mesh = subdivide_face(f, p.subdivisions);

    std::vector<vec2> normals;
    hinge_constraints(f, out.mesh, out.aligned_triangles, normals);
    const int k = static_cast<int>(normals.size());
    Eigen::VectorXi const_faces(k);
    Eigen::MatrixXd const_vectors(k, 3);
    for (int i = 0; i < k; ++i) {
        const_faces(i) = out.aligned_triangles[i];
        const_vectors.row(i) << normals[i].x(), normals[i].y(), 0;
    }
    const Eigen::VectorXd weights = Eigen::VectorXd::Constant(k, p.hingeAlignWeight);

    const Eigen::MatrixXd u_field = cross_field_u(out.mesh.V, out.mesh.F, const_faces, const_vectors, weights);

    out.dirs.resize(out.mesh.F.rows(), 4);
    for (int t = 0; t < out.mesh.F.rows(); ++t) {
        const vec2 u = u_field.row(t).head<2>().transpose().normalized();
        const vec2 v{-u.y(), u.x()};
        out.dirs.row(t) << u.x(), u.y(), v.x(), v.y();
    }
    return out;
}

int locate(const face_mesh& m, const vec2& p)
{
    int best = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (int t = 0; t < m.F.rows(); ++t) {
        if (contains(m, t, p)) return t;
        const vec2 c = (vertex(m, t, 0) + vertex(m, t, 1) + vertex(m, t, 2)) / 3;
        const double d = (c - p).squaredNorm();
        if (d < best_d) {
            best_d = d;
            best = t;
        }
    }
    return best;
}

double field_angle(const face_field& field, const vec2& p, const vec2& d)
{
    const int t = locate(field.mesh, p);
    const vec2 u = field.dirs.row(t).segment<2>(0);
    const double a = std::fmod(std::abs(std::atan2(cross2(u, d), u.dot(d))), M_PI / 2);
    return std::min(a, M_PI / 2 - a);
}

}  // namespace chitri
