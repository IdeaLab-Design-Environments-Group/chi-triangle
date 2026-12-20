#include "chitri/lanes.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <exception>
#include <stdexcept>
#include <map>
#include <utility>

#include <Eigen/LU>

#include "directional_ops.hpp"

namespace chitri {

namespace {

constexpr double inside_tol = 1e-9;
constexpr double level_nudge = 1e-9;   // keeps a level off exact vertex values
constexpr double merge_fraction = 0.3;  // crossings closer than this many pitches are one hole
constexpr double min_hole_ratio = 0.5;  // fewer holes than this share of the expected count means failure

double cross2(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

vec2 corner(const face_mesh& m, int t, int k) { return m.V.row(m.F(t, k)).head<2>(); }

vec2 side_dir(const face& f, int s) { return (f.flat[(s + 1) % 3] - f.flat[s]).normalized(); }

bool on_side(const face& f, int s, const vec2& p)
{
    return std::abs(cross2(side_dir(f, s), p - f.flat[s])) < 1e-7;
}

int family_of(const face_field& field, int t, const vec2& dir)
{
    const vec2 u = field.dirs.row(t).segment<2>(0);
    return std::abs(u.dot(dir.normalized())) >= std::sqrt(0.5) ? 0 : 1;
}

double expected_holes(const face& f, const params& p)
{
    const double area = 0.5 * std::abs(cross2(f.flat[1] - f.flat[0], f.flat[2] - f.flat[0]));
    const double inradius = 2 * area / ((f.flat[1] - f.flat[0]).norm() + (f.flat[2] - f.flat[1]).norm() +
                                        (f.flat[0] - f.flat[2]).norm());
    const double scale = std::max(0.0, (inradius - p.holeEdgeClearance) / inradius);
    return area * scale * scale / (p.wire_pitch() * p.wire_pitch());
}

void add_unique(std::vector<vec2>& pts, const vec2& q, double min_gap)
{
    for (const vec2& r : pts)
        if ((r - q).norm() < min_gap) return;
    pts.push_back(q);
}

std::vector<vec2> clear_of_edges(const face& f, const std::vector<vec2>& pts, double clearance)
{
    std::vector<vec2> out;
    for (const vec2& q : pts)
        if (distance_to_edge(f, q) >= clearance) out.push_back(q);
    return out;
}

// Joins segments that share endpoints into polylines.
std::vector<std::vector<vec2>> chain(std::vector<std::pair<vec2, vec2>> segs)
{
    constexpr double join_tol = 1e-7;
    std::vector<std::vector<vec2>> out;
    while (!segs.empty()) {
        std::vector<vec2> line{segs.back().first, segs.back().second};
        segs.pop_back();
        for (bool grew = true; grew;) {
            grew = false;
            for (std::size_t i = 0; i < segs.size(); ++i) {
                const auto [a, b] = segs[i];
                if ((a - line.back()).norm() < join_tol) line.push_back(b);
                else if ((b - line.back()).norm() < join_tol) line.push_back(a);
                else if ((a - line.front()).norm() < join_tol) line.insert(line.begin(), b);
                else if ((b - line.front()).norm() < join_tol) line.insert(line.begin(), a);
                else continue;
                segs.erase(segs.begin() + static_cast<std::ptrdiff_t>(i));
                grew = true;
                break;
            }
        }
        out.push_back(std::move(line));
    }
    return out;
}

struct corner_values {
    Eigen::MatrixXd u;  // #F x 3
    Eigen::MatrixXd v;
};

corner_values integrate_field(const face_field& field, const params& p)
{
    const face_mesh& m = field.mesh;
    const double diag = (m.V.colwise().maxCoeff() - m.V.colwise().minCoeff()).norm();
    // with a unit field, integer levels land one pitch apart
    const Eigen::MatrixXd n_corner = integrate_cross_field(m.V, m.F, field.dirs, p.wire_pitch() / diag);
    if (!n_corner.allFinite() || n_corner.rows() != m.F.rows())
        throw std::runtime_error{"integration gave no usable values"};

    corner_values cv{Eigen::MatrixXd(m.F.rows(), 3), Eigen::MatrixXd(m.F.rows(), 3)};
    for (int t = 0; t < m.F.rows(); ++t)
        for (int k = 0; k < 3; ++k) {
            cv.u(t, k) = n_corner(t, cross_n * k);
            cv.v(t, k) = n_corner(t, cross_n * k + 1);
        }
    return cv;
}

// Level-c segment of a linear function over a triangle, if it crosses.
bool level_segment(const std::array<vec2, 3>& P, const std::array<double, 3>& f, double c,
                   std::pair<vec2, vec2>& seg)
{
    std::vector<vec2> hits;
    for (int k = 0; k < 3; ++k) {
        const int j = (k + 1) % 3;
        const double a = f[k] - c;
        const double b = f[j] - c;
        if ((a < 0) != (b < 0)) hits.push_back(P[k] + (a / (a - b)) * (P[j] - P[k]));
    }
    if (hits.size() != 2) return false;
    seg = {hits[0], hits[1]};
    return true;
}

face_lanes from_integration(const face& f, const face_field& field, const corner_values& cv,
                            const params& p)
{
    face_lanes out;
    out.face = f.id;
    const face_mesh& m = field.mesh;
    std::map<std::pair<int, int>, std::vector<std::pair<vec2, vec2>>> by_level;  // (function, value)
    std::map<std::pair<int, int>, std::array<int, 2>> family_votes;
    std::vector<vec2> crossings;
    const double merge_gap = merge_fraction * p.wire_pitch();

    for (int t = 0; t < m.F.rows(); ++t) {
        const std::array<vec2, 3> P{corner(m, t, 0), corner(m, t, 1), corner(m, t, 2)};
        const std::array<std::array<double, 3>, 2> fn{
            std::array<double, 3>{cv.u(t, 0), cv.u(t, 1), cv.u(t, 2)},
            std::array<double, 3>{cv.v(t, 0), cv.v(t, 1), cv.v(t, 2)}};

        for (int k = 0; k < 2; ++k) {
            const auto [lo, hi] = std::minmax_element(fn[k].begin(), fn[k].end());
            for (int c = static_cast<int>(std::ceil(*lo)); c <= static_cast<int>(std::floor(*hi)); ++c) {
                std::pair<vec2, vec2> seg;
                if (!level_segment(P, fn[k], c + level_nudge, seg)) continue;
                by_level[{k, c}].push_back(seg);
                ++family_votes[{k, c}][family_of(field, t, seg.second - seg.first)];
                for (int s = 0; s < 3; ++s) {
                    if (f.sides[s].kind != side_kind::hinge) continue;
                    for (const vec2& q : {seg.first, seg.second})
                        if (on_side(f, s, q)) {
                            const auto before = out.hinge_ends.size();
                            add_unique(out.hinge_ends, q, 1e-6);
                            if (out.hinge_ends.size() > before) out.hinge_end_sides.push_back(s);
                        }
                }
            }
        }

        // integer (u, v) points inside this triangle are lane crossings
        Eigen::Matrix2d E;
        E << P[1] - P[0], P[2] - P[0];
        Eigen::Matrix2d D;
        D << fn[0][1] - fn[0][0], fn[0][2] - fn[0][0], fn[1][1] - fn[1][0], fn[1][2] - fn[1][0];
        const Eigen::Matrix2d A = D * E.inverse();
        if (std::abs(A.determinant()) < 1e-12) continue;
        const Eigen::Matrix2d A_inv = A.inverse();
        const auto [ulo, uhi] = std::minmax_element(fn[0].begin(), fn[0].end());
        const auto [vlo, vhi] = std::minmax_element(fn[1].begin(), fn[1].end());
        for (int a = static_cast<int>(std::ceil(*ulo)); a <= static_cast<int>(std::floor(*uhi)); ++a)
            for (int b = static_cast<int>(std::ceil(*vlo)); b <= static_cast<int>(std::floor(*vhi)); ++b) {
                const vec2 q = P[0] + A_inv * vec2{a - fn[0][0], b - fn[1][0]};
                bool in = true;
                for (int k = 0; k < 3; ++k)
                    in = in && cross2(P[(k + 1) % 3] - P[k], q - P[k]) >= -inside_tol;
                if (in) add_unique(crossings, q, merge_gap);
            }
    }

    for (auto& [key, segs] : by_level) {
        const auto votes = family_votes[key];
        const int family = votes[1] > votes[0] ? 1 : 0;
        for (auto& pts : chain(std::move(segs))) out.lanes.push_back({f.id, family, key.second, std::move(pts)});
    }
    out.holes = clear_of_edges(f, crossings, p.holeEdgeClearance);
    return out;
}

// Clips the infinite line o + s d to the triangle, returning the chord if it crosses.
bool clip_line(const face& f, const vec2& o, const vec2& d, std::pair<vec2, vec2>& chord)
{
    double s_min = -1e300;
    double s_max = 1e300;
    for (int k = 0; k < 3; ++k) {
        const vec2 e = f.flat[(k + 1) % 3] - f.flat[k];
        // inside means cross(e, x - flat[k]) >= 0
        const double c0 = cross2(e, o - f.flat[k]);
        const double c1 = cross2(e, d);
        if (std::abs(c1) < 1e-15) {
            if (c0 < 0) return false;
            continue;
        }
        const double s = -c0 / c1;
        if (c1 > 0) s_min = std::max(s_min, s);
        else s_max = std::min(s_max, s);
    }
    if (s_max - s_min < 1e-9) return false;
    chord = {o + s_min * d, o + s_max * d};
    return true;
}

}  // namespace

double distance_to_edge(const face& f, const vec2& p)
{
    double best = 1e300;
    for (int s = 0; s < 3; ++s) best = std::min(best, cross2(side_dir(f, s), p - f.flat[s]));
    return best;
}

face_lanes build_lattice(const face& f, const face_field& field, const params& p)
{
    face_lanes out;
    out.face = f.id;
    out.method = lane_method::lattice_fallback;

    // mean of a 4-fold direction: average u^4 as a complex number, then take the 4th root
    std::complex<double> sum{0, 0};
    for (int t = 0; t < field.dirs.rows(); ++t)
        sum += std::pow(std::complex<double>{field.dirs(t, 0), field.dirs(t, 1)}, cross_n);
    const double theta = std::arg(sum) / cross_n;
    const vec2 u{std::cos(theta), std::sin(theta)};
    const vec2 v{-u.y(), u.x()};

    const vec2 centre = (f.flat[0] + f.flat[1] + f.flat[2]) / 3;
    double radius = 0;
    for (const vec2& c : f.flat) radius = std::max(radius, (c - centre).norm());
    const int n = static_cast<int>(std::ceil(radius / p.wire_pitch())) + 1;

    std::vector<vec2> crossings;
    for (int a = -n; a <= n; ++a)
        for (int b = -n; b <= n; ++b) crossings.push_back(centre + p.wire_pitch() * (a * u + b * v));
    out.holes = clear_of_edges(f, crossings, p.holeEdgeClearance);

    for (int family = 0; family < 2; ++family) {
        const vec2 along = family == 0 ? u : v;
        const vec2 across = family == 0 ? v : u;
        for (int k = -n; k <= n; ++k) {
            std::pair<vec2, vec2> chord;
            if (!clip_line(f, centre + k * p.wire_pitch() * across, along, chord)) continue;
            out.lanes.push_back({f.id, family, k, {chord.first, chord.second}});
            for (int s = 0; s < 3; ++s) {
                if (f.sides[s].kind != side_kind::hinge) continue;
                for (const vec2& q : {chord.first, chord.second})
                    if (on_side(f, s, q)) {
                        out.hinge_ends.push_back(q);
                        out.hinge_end_sides.push_back(s);
                    }
            }
        }
    }
    return out;
}

face_lanes build_lanes(const face& f, const face_field& field, const params& p)
{
    try {
        face_lanes out = from_integration(f, field, integrate_field(field, p), p);
        const double expected = expected_holes(f, p);
        if (static_cast<double>(out.holes.size()) >= min_hole_ratio * expected) return out;
        face_lanes fb = build_lattice(f, field, p);
        fb.note = "integration gave " + std::to_string(out.holes.size()) + " crossings, expected about " +
                  std::to_string(static_cast<int>(expected));
        return fb;
    } catch (const std::exception& e) {
        face_lanes fb = build_lattice(f, field, p);
        fb.note = std::string{"integration failed: "} + e.what();
        return fb;
    }
}

}  // namespace chitri
