#include "chitri/pogo.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <cmath>
#include <optional>
#include <tuple>

#include <Eigen/Geometry>

namespace chitri {

namespace {

constexpr double placement_step = 0.25;  // mm between tried housing centres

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

std::optional<pogo_pair> make_pair(const tet_net& net, int pin_face, int pad_face, int pad_side, double t,
                                   const params& p)
{
    const face& pf = net.faces[pin_face];
    const face& qf = net.faces[pad_face];
    pogo_pair q;
    q.pin_face = pin_face;
    q.pad_face = pad_face;
    q.pad = qf.side_point(pad_side, t) + p.pogoPadSetback * inward_normal(qf, pad_side);
    if (!inside(qf, q.pad)) return std::nullopt;
    q.meet = qf.to_folded(q.pad);

    // pins come from the inner side and press straight down onto the pad
    const vec3 axis = -folded_normal(qf);
    q.base = q.meet + axis * p.pogoStandoff;
    const vec3 pin_normal = folded_normal(pf);
    q.riser = -pin_normal.dot(q.base - pf.folded[0]);
    if (q.riser <= 0) return std::nullopt;
    const vec3 foot = q.base + pin_normal * q.riser;
    q.pin = (pf.rotation.transpose() * (foot - pf.offset)).head<2>();
    if (!inside(pf, q.pin)) return std::nullopt;

    // the later flap closes the seam; take its motion relative to the fixed earlier one
    const face& moving = net.faces[std::max(pin_face, pad_face)];
    const vec3 v = hinge_velocity(moving, q.meet);
    q.axis_angle = std::acos(std::min(1.0, std::abs(v.normalized().dot(axis))));
    if (q.axis_angle > p.pogoMaxAxisAngle) return std::nullopt;
    return q;
}

// Pins of a housing centred at distance `along` from the start of the pad face's seam side, if all pass.
std::optional<std::vector<pogo_pair>> make_row(const tet_net& net, int pins, int pin_face, int pad_face,
                                               int pad_side, double along, const params& p)
{
    std::vector<pogo_pair> row;
    for (int k = 0; k < pins; ++k) {
        const double t = (along + (k - (pins - 1) / 2.0) * p.pogoPitch) / net.edge_length;
        auto q = make_pair(net, pin_face, pad_face, pad_side, t, p);
        if (!q) return std::nullopt;
        row.push_back(*q);
    }
    return row;
}

pogo_connector shape_of(int seam_id, const std::vector<pogo_pair>& row, const params& p)
{
    const int pins = static_cast<int>(row.size());
    pogo_connector c;
    c.seam = seam_id;
    c.pins = pins;
    c.pin_face = row.front().pin_face;
    c.pad_face = row.front().pad_face;
    c.length = pogo_housing_length(pins, p);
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

bool housings_overlap(const pogo_connector& a, const pogo_connector& b, double width, double margin)
{
    const auto housings = [&](const pogo_connector& c) {
        const double hl = c.length / 2 + margin;
        const double hw = width / 2 + margin;
        return std::array<std::pair<int, box>, 2>{std::pair{c.pin_face, box{c.male_centre, c.male_dir, hl, hw}},
                                                  std::pair{c.pad_face, box{c.female_centre, c.female_dir, hl, hw}}};
    };
    for (const auto& [fa, ba] : housings(a))
        for (const auto& [fb, bb] : housings(b))
            if (fa == fb && boxes_overlap(ba, bb)) return true;
    return false;
}

// Picks the one feasible shape nearest the middle of the joint that does not crowd a placed
// housing, leaning towards its start or end on ties.
std::vector<std::size_t> pack(const std::vector<pogo_connector>& shapes, const std::vector<pogo_connector>& placed,
                              bool from_start, const params& p)
{
    std::vector<std::size_t> order(shapes.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    const double mid = (static_cast<double>(shapes.size()) - 1) / 2;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const double da = std::abs(a - mid) + (from_start ? 0.0 : 1e-3) * (a < mid);
        const double db = std::abs(b - mid) + (from_start ? 0.0 : 1e-3) * (b < mid);
        return da < db;
    });
    const double margin = p.pogoConnectorGap / 2;
    for (const std::size_t k : order) {
        const auto clash = [&](const pogo_connector& other) {
            return housings_overlap(shapes[k], other, p.pogoHousingWidth, margin);
        };
        if (!std::any_of(placed.begin(), placed.end(), clash)) return {k};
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

std::vector<joint> net_joints(const tet_net& net)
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

pogo_set pogo_candidates(const tet_net& net, const params& p)
{
    struct option {
        std::vector<pogo_connector> shapes;
        std::vector<std::vector<pogo_pair>> rows;
    };
    std::vector<option> options;  // per joint and orientation, feasible housings along the joint
    const double L = net.edge_length;
    const std::vector<joint> joints = net_joints(net);
    for (int s = 0; s < static_cast<int>(joints.size()); ++s) {
        const joint& sm = joints[s];
        const int pins = p.pogoPins[s];
        const double housing = pogo_housing_length(pins, p);
        const double lo = p.pogoCornerInset + housing / 2;
        const double hi = L - p.pogoCornerInset - housing / 2;
        for (const auto& [pin_face, pad_face, pad_side] :
             {std::tuple{sm.face_a, sm.face_b, sm.side_b}, std::tuple{sm.face_b, sm.face_a, sm.side_a}}) {
            option o;
            for (double along = lo; along <= hi + 1e-9; along += placement_step)
                if (auto row = make_row(net, pins, pin_face, pad_face, pad_side, along, p)) {
                    o.shapes.push_back(shape_of(s, *row, p));
                    o.rows.push_back(std::move(*row));
                }
            if (!o.shapes.empty()) options.push_back(std::move(o));
        }
    }

    // Housings from neighbouring joints crowd the shared corners, so try every packing
    // direction per option and keep the one covering most joints, then most connectors.
    const int n = static_cast<int>(options.size());
    std::vector<std::vector<std::size_t>> best;
    std::pair<int, int> best_score{-1, -1};
    for (unsigned mask = 0; mask < (1u << n); ++mask) {
        std::vector<pogo_connector> placed;
        std::vector<std::vector<std::size_t>> picks;
        std::vector<bool> taken(joints.size(), false);
        for (int i = 0; i < n; ++i) {
            const int joint = options[i].shapes.front().seam;
            picks.push_back(taken[joint] ? std::vector<std::size_t>{}
                                         : pack(options[i].shapes, placed, ((mask >> i) & 1u) == 0, p));
            if (!picks.back().empty()) taken[joint] = true;
            for (const std::size_t k : picks.back()) placed.push_back(options[i].shapes[k]);
        }
        std::vector<bool> covered(joints.size(), false);
        for (const pogo_connector& c : placed) covered[c.seam] = true;
        const std::pair<int, int> score{static_cast<int>(std::count(covered.begin(), covered.end(), true)),
                                        static_cast<int>(placed.size())};
        if (score > best_score) {
            best_score = score;
            best = std::move(picks);
        }
    }

    pogo_set out;
    for (int i = 0; i < n; ++i)
        for (const std::size_t k : best[i]) commit(options[i].shapes[k], options[i].rows[k], out);
    return out;
}

bool pogo_overlap(const pogo_connector& a, const pogo_connector& b, const params& p)
{
    return housings_overlap(a, b, p.pogoHousingWidth, 0);
}

bool pogo_covers(const pogo_connector& c, int face, const vec2& q, double margin, const params& p)
{
    if (face == c.pin_face && in_box(c.male_centre, c.male_dir, c.length, p.pogoHousingWidth, q, margin)) return true;
    return face == c.pad_face && in_box(c.female_centre, c.female_dir, c.length, p.pogoHousingWidth, q, margin);
}

}  // namespace chitri
