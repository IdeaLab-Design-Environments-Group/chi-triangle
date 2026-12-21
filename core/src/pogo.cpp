#include "chitri/pogo.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <cmath>
#include <numeric>
#include <optional>

#include <Eigen/Geometry>

namespace chitri {

namespace {

vec3 lift(const vec2& p) { return {p.x(), p.y(), 0}; }

vec2 inward_normal(const face& f, int side)
{
    const vec2 d = (f.flat[(side + 1) % f.corners()] - f.flat[side]).normalized();
    return {-d.y(), d.x()};  // faces are CCW, so the interior is on the left
}

bool inside(const face& f, const vec2& p)
{
    for (int k = 0; k < f.corners(); ++k) {
        const vec2 e = f.flat[(k + 1) % f.corners()] - f.flat[k];
        const vec2 r = p - f.flat[k];
        if (e.x() * r.y() - e.y() * r.x() < 0) return false;
    }
    return true;
}

// Velocity direction of point x (folded) while face f turns about its hinge; the parent's pose places the
// hinge where it ends up, which is all the relative motion needs.
vec3 hinge_velocity(const net& net, const face& f, const vec3& x)
{
    const int s = *f.hinge_side;
    const face& parent = net.faces[f.parent];
    const vec3 h0 = parent.to_folded(f.flat[s]);
    const vec3 axis = (parent.to_folded(f.flat[(s + 1) % f.corners()]) - h0).normalized();
    return axis.cross(x - h0);
}

std::optional<pogo_pair> make_pair(const net& net, int pin_face, int pad_face, int pad_side, double t,
                                   const joint_geometry& jg, const params& p)
{
    const face& pf = net.faces[pin_face];
    const face& qf = net.faces[pad_face];
    pogo_pair q;
    q.pin_face = pin_face;
    q.pad_face = pad_face;
    q.pad = qf.side_point(pad_side, t) + jg.pad_setback * inward_normal(qf, pad_side);
    if (!inside(qf, q.pad)) return std::nullopt;
    q.meet = qf.to_folded(q.pad);

    // pins come from the inner side and press straight down onto the pad
    const vec3 axis = -folded_normal(qf);
    q.base = q.meet + axis * jg.standoff;
    const vec3 pin_normal = folded_normal(pf);
    q.riser = -pin_normal.dot(q.base - pf.folded[0]);
    if (q.riser <= 0) return std::nullopt;
    // the male housing, back corners included, stays on the inner side of the pin tile
    const vec3 across = qf.rotation * lift(inward_normal(qf, pad_side)) * (p.pogoHousingWidth / 2);
    const vec3 back = q.base + axis * p.pogoMaleHeight;
    for (const vec3& corner : {vec3{back + across}, vec3{back - across}})
        if (-pin_normal.dot(corner - pf.folded[0]) < -1e-9) return std::nullopt;
    const vec3 foot = q.base + pin_normal * q.riser;
    q.pin = (pf.rotation.transpose() * (foot - pf.offset)).head<2>();
    if (!inside(pf, q.pin)) return std::nullopt;

    // motion of the closing fold, relative to the faces already in place
    const face& moving = net.faces[net.closing_fold(pin_face, pad_face)];
    const vec3 v = hinge_velocity(net, moving, q.meet);
    q.axis_angle = std::acos(std::min(1.0, std::abs(v.normalized().dot(axis))));
    if (q.axis_angle > p.pogoMaxAxisAngle) return std::nullopt;
    return q;
}

// Pins of a housing centred at distance `along` from the start of the pad face's seam side, if all pass.
std::optional<std::vector<pogo_pair>> make_row(const net& net, int pins, int pin_face, int pad_face,
                                               int pad_side, double along, const joint_geometry& jg, const params& p)
{
    std::vector<pogo_pair> row;
    const double length = net.faces[pad_face].side_length(pad_side);
    for (int k = 0; k < pins; ++k) {
        const double t = (along + (k - (pins - 1) / 2.0) * p.pogoPitch) / length;
        auto q = make_pair(net, pin_face, pad_face, pad_side, t, jg, p);
        if (!q) return std::nullopt;
        row.push_back(*q);
    }
    return row;
}

pogo_connector shape_of(int seam_id, const std::vector<pogo_pair>& row, const joint_geometry& jg, const params& p)
{
    const int pins = static_cast<int>(row.size());
    pogo_connector c;
    c.seam = seam_id;
    c.pins = pins;
    c.pin_face = row.front().pin_face;
    c.pad_face = row.front().pad_face;
    c.length = pogo_housing_length(pins, p);
    c.female_length = pogo_female_length(pins, p);
    c.standoff = jg.standoff;
    c.male_dir = (row.back().pin - row.front().pin).normalized();
    c.female_dir = (row.back().pad - row.front().pad).normalized();
    for (const pogo_pair& q : row) {
        c.male_centre += q.pin / pins;
        c.female_centre += q.pad / pins;
    }
    return c;
}

void commit(pogo_connector c, std::vector<pogo_pair> row, pogo_set& out)
{
    const int id = static_cast<int>(out.connectors.size());
    for (int k = 0; k < static_cast<int>(row.size()); ++k) {
        row[k].seam = c.seam;
        row[k].connector = id;
        row[k].index = k;
        c.pairs.push_back(static_cast<int>(out.pairs.size()));
        out.pairs.push_back(row[k]);
    }
    out.connectors.push_back(std::move(c));
}

struct box {
    vec2 centre;
    vec2 dir;
    double half_length;
    double half_width;
};

// Separating axis test; boxes that touch count as overlapping.
bool boxes_overlap(const box& a, const box& b)
{
    const vec2 d = b.centre - a.centre;
    const auto reach = [](const box& x, const vec2& n) {
        const vec2 side{-x.dir.y(), x.dir.x()};
        return x.half_length * std::abs(x.dir.dot(n)) + x.half_width * std::abs(side.dot(n));
    };
    for (const vec2& n : {a.dir, vec2{-a.dir.y(), a.dir.x()}, b.dir, vec2{-b.dir.y(), b.dir.x()}})
        if (std::abs(d.dot(n)) > reach(a, n) + reach(b, n)) return false;
    return true;
}

bool housings_overlap(const pogo_connector& a, const pogo_connector& b, const params& p, double margin)
{
    const auto housings = [&](const pogo_connector& c) {
        const box male{c.male_centre, c.male_dir, c.length / 2 + margin, p.pogoHousingWidth / 2 + margin};
        const box female{c.female_centre, c.female_dir, c.female_length / 2 + margin, p.pogoFemaleWidth / 2 + margin};
        return std::array<std::pair<int, box>, 2>{std::pair{c.pin_face, male}, std::pair{c.pad_face, female}};
    };
    for (const auto& [fa, ba] : housings(a))
        for (const auto& [fb, bb] : housings(b))
            if (fa == fb && boxes_overlap(ba, bb)) return true;
    return false;
}

constexpr int interval_samples = 200;
constexpr double interval_tolerance = 1e-4;
constexpr double shift_step = 0.25;  // mm between tried group centres

// Which tile carries the pins at a joint; t is measured along side_a of face_a.
struct orientation {
    int pin_face{};
    int pad_face{};
    int pad_side{};
    bool pad_on_a{};
    double length{};  // of the joint
    joint_geometry jg;
};

using intervals = std::vector<std::pair<double, double>>;

double pad_t(const orientation& o, double t) { return o.pad_on_a ? t : 1 - t; }

bool closes(const net& net, const orientation& o, double t, const params& p)
{
    return make_pair(net, o.pin_face, o.pad_face, o.pad_side, pad_t(o, t), o.jg, p).has_value();
}

// Bisects towards the boundary between a closing t and a failing one; returns the closing side.
double refine(const net& net, const orientation& o, double good, double bad, const params& p)
{
    while (std::abs(good - bad) > interval_tolerance) {
        const double mid = (good + bad) / 2;
        (closes(net, o, mid, p) ? good : bad) = mid;
    }
    return good;
}

intervals sweep(const net& net, const orientation& o, const params& p)
{
    const double lo = p.pogoCornerInset / o.length;
    const double hi = 1 - lo;
    intervals out;
    if (lo >= hi) return out;
    const auto sample = [&](int i) { return lo + (hi - lo) * i / (interval_samples - 1); };
    int start = -1;
    for (int i = 0; i <= interval_samples; ++i) {
        const bool ok = i < interval_samples && closes(net, o, sample(i), p);
        if (ok && start < 0) start = i;
        if (ok || start < 0) continue;
        const double a = start == 0 ? lo : refine(net, o, sample(start), sample(start - 1), p);
        const double b = i == interval_samples ? hi : refine(net, o, sample(i - 1), sample(i), p);
        if (b > a) out.emplace_back(a, b);
        start = -1;
    }
    return out;
}

double measure(const intervals& iv)
{
    double sum = 0;
    for (const auto& [a, b] : iv) sum += b - a;
    return sum;
}

// Both orientations are swept; the longer closing span wins, ties going to pads on the face that moves.
std::pair<orientation, intervals> closing_side(const net& net, const joint& j, const params& p)
{
    const double length = net.faces[j.face_a].side_length(j.side_a);
    const joint_geometry jg = pogo_geometry(dihedral_angle(net, j), p);
    const orientation pad_b{j.face_a, j.face_b, j.side_b, false, length, jg};
    const orientation pad_a{j.face_b, j.face_a, j.side_a, true, length, jg};
    const bool b_later = net.in_subtree(j.face_b, net.closing_fold(j.face_a, j.face_b));
    std::pair<orientation, intervals> first{b_later ? pad_b : pad_a, {}};
    std::pair<orientation, intervals> second{b_later ? pad_a : pad_b, {}};
    first.second = sweep(net, first.first, p);
    second.second = sweep(net, second.first, p);
    return measure(second.second) > measure(first.second) + 1e-9 ? second : first;
}

// Rows of `count` housings spaced along the joint, centred in the interval moved by `shift` mm, or nothing if
// they do not fit.
std::optional<std::vector<std::vector<pogo_pair>>> make_group(const net& net, int count, int pins,
                                                              const orientation& o,
                                                              const std::pair<double, double>& iv, double shift,
                                                              const params& p)
{
    const double L = o.length;
    const double housing = pogo_housing_length(pins, p);
    const double step = housing + p.pogoConnectorGap;
    const double pin_span = (count - 1) * step + (pins - 1) * p.pogoPitch;
    const double housing_span = (count - 1) * step + housing;
    const double lo = std::max(iv.first * L + pin_span / 2, p.pogoCornerInset + housing_span / 2);
    const double hi = std::min(iv.second * L - pin_span / 2, L - p.pogoCornerInset - housing_span / 2);
    if (lo > hi) return std::nullopt;
    const double centre = std::clamp((iv.first + iv.second) * L / 2, lo, hi) + shift;
    if (centre < lo - 1e-9 || centre > hi + 1e-9) return std::nullopt;
    std::vector<std::vector<pogo_pair>> rows;
    for (int k = 0; k < count; ++k) {
        const double along = centre + (k - (count - 1) / 2.0) * step;
        auto row = make_row(net, pins, o.pin_face, o.pad_face, o.pad_side, o.pad_on_a ? along : L - along, o.jg, p);
        if (!row) return std::nullopt;
        rows.push_back(std::move(*row));
    }
    return rows;
}

// Largest group of up to max_count that fits one interval and keeps clear of housings already placed; off
// centre only if the centred group crowds a corner or another housing.
std::vector<pogo_connector> place_joint(const net& net, const joint& j, int joint_id, int max_count,
                                        const std::vector<pogo_connector>& placed,
                                        std::vector<std::vector<pogo_pair>>& rows_out, const params& p)
{
    const int pins = joint_id < static_cast<int>(p.pogoPins.size()) ? p.pogoPins[joint_id] : p.pogoPins.back();
    auto [o, iv] = closing_side(net, j, p);
    std::sort(iv.begin(), iv.end(), [](const auto& a, const auto& b) { return a.second - a.first > b.second - b.first; });
    const auto clear = [&](const pogo_connector& c) {
        return std::none_of(placed.begin(), placed.end(), [&](const pogo_connector& other) {
            return housings_overlap(c, other, p, p.pogoConnectorGap / 2);
        });
    };
    for (int count = max_count; count > 0; --count)
        for (const auto& range : iv)
            for (int step = 0; step * shift_step <= o.length; ++step)
                for (const double shift : {step * shift_step, -step * shift_step}) {
                    auto rows = make_group(net, count, pins, o, range, shift, p);
                    if (!rows) continue;
                    std::vector<pogo_connector> shapes;
                    for (const auto& row : *rows) shapes.push_back(shape_of(joint_id, row, o.jg, p));
                    if (!std::all_of(shapes.begin(), shapes.end(), clear)) continue;
                    rows_out = std::move(*rows);
                    return shapes;
                }
    return {};
}

bool in_box(const vec2& centre, const vec2& dir, double length, double width, const vec2& q, double margin)
{
    const vec2 r = q - centre;
    const double u = r.dot(dir);
    const double v = r.x() * dir.y() - r.y() * dir.x();
    return std::abs(u) <= length / 2 + margin && std::abs(v) <= width / 2 + margin;
}

}  // namespace

vec3 folded_normal(const face& f) { return f.rotation * vec3::UnitZ(); }

joint_geometry pogo_geometry(double dihedral, const params& p)
{
    joint_geometry g;
    g.dihedral = dihedral;
    g.riser_angle = M_PI - dihedral;
    g.standoff = p.pogoStandoff;
    g.pad_setback = std::max(p.pogoPadSetback, p.pogoHousingWidth / 2);
    // far enough in that the male back corner nearest the joint stays above the pin tile
    if (dihedral > 0 && dihedral < M_PI / 2)
        g.pad_setback = std::max(g.pad_setback, p.pogoHousingWidth / 2 + (p.pogoStandoff + p.pogoMaleHeight) / std::tan(dihedral));
    // an obtuse joint lifts the female housing on a spacer so the male one stays on its tile
    if (dihedral > M_PI / 2 && dihedral < M_PI)
        g.standoff = std::max(g.standoff, (p.pogoHousingWidth / 2 - g.pad_setback * std::cos(dihedral)) / std::sin(dihedral));
    g.pin_setback = g.pad_setback * std::cos(dihedral) + g.standoff * std::sin(dihedral);
    return g;
}

double dihedral_angle(const net& net, const joint& j)
{
    const face& a = net.faces[j.face_a];
    const face& b = net.faces[j.face_b];
    const vec3 ua = a.rotation * lift(inward_normal(a, j.side_a));
    const vec3 ub = b.rotation * lift(inward_normal(b, j.side_b));
    const double angle = std::atan2(-folded_normal(a).dot(ub), ua.dot(ub));
    return angle < 0 ? angle + 2 * M_PI : angle;
}

std::vector<joint> net_joints(const net& net)
{
    std::vector<joint> out;
    for (const seam& s : net.seams) out.push_back({s.face_a, s.side_a, s.face_b, s.side_b, false});
    for (const face& f : net.faces)
        if (f.hinge_side) {
            const face_side& h = f.sides[*f.hinge_side];
            out.push_back({h.partner_face, h.partner_side, f.id, *f.hinge_side, true});
        }
    return out;
}

double pogo_housing_length(int pins, const params& p) { return (pins - 1) * p.pogoPitch + 2 * p.pogoHousingEnd; }

double pogo_female_length(int pins, const params& p) { return (pins - 1) * p.pogoPitch + 2 * p.pogoFemaleEnd; }

pogo_set pogo_candidates(const net& net, const params& p)
{
    const std::vector<joint> joints = net_joints(net);
    std::vector<pogo_connector> placed;
    std::vector<std::vector<pogo_pair>> placed_rows;
    // one housing on every joint before any joint takes a second
    for (int round = 0; round < p.pogoCandidatesPerJoint; ++round)
        for (int s = 0; s < static_cast<int>(joints.size()); ++s) {
            std::vector<std::vector<pogo_pair>> rows;
            const std::vector<pogo_connector> shapes = place_joint(net, joints[s], s, 1, placed, rows, p);
            for (std::size_t k = 0; k < shapes.size(); ++k) {
                placed.push_back(shapes[k]);
                placed_rows.push_back(std::move(rows[k]));
            }
        }
    std::vector<std::size_t> order(placed.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return placed[a].seam < placed[b].seam; });
    pogo_set out;
    for (const std::size_t k : order) commit(placed[k], std::move(placed_rows[k]), out);
    return out;
}

std::vector<std::pair<double, double>> closing_intervals(const net& net, const joint& j, const params& p)
{
    return closing_side(net, j, p).second;
}

bool pogo_overlap(const pogo_connector& a, const pogo_connector& b, const params& p)
{
    return housings_overlap(a, b, p, 0);
}

bool pogo_covers(const pogo_connector& c, int face, const vec2& q, double margin, const params& p)
{
    if (face == c.pin_face && in_box(c.male_centre, c.male_dir, c.length, p.pogoHousingWidth, q, margin)) return true;
    return face == c.pad_face && in_box(c.female_centre, c.female_dir, c.female_length, p.pogoFemaleWidth, q, margin);
}

}  // namespace chitri
