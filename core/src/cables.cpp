#include "chitri/cables.hpp"

#include "chitri/funnel.hpp"
#include "chitri/homotopy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <tuple>
#include <utility>

namespace chitri {

namespace {

constexpr double coin_cell_radius = 10.0;  // CR2032: 20 mm across
constexpr int cell_sides = 32;
constexpr double same_point = 1e-6;
constexpr double pass_step = 0.25;  // mm between tried pass-through positions
constexpr int pass_shifts = 2;  // pass-through positions tried per piece end
constexpr double ring_reach = 3.0;  // mm a pad ring slot may move out to clear its pad
constexpr int pad_ring_slots = 8;  // hole slots tried around each top pad

polygon box_polygon(const vec2& centre, const vec2& axis, double lo_x, double hi_x, double half_y)
{
    const vec2 across(-axis.y(), axis.x());
    return {centre + axis * lo_x - across * half_y, centre + axis * hi_x - across * half_y,
            centre + axis * hi_x + across * half_y, centre + axis * lo_x + across * half_y};
}

double to_segment(const vec2& q, const vec2& a, const vec2& b)
{
    const vec2 d = b - a;
    const double t = d.squaredNorm() > 0 ? std::clamp((q - a).dot(d) / d.squaredNorm(), 0.0, 1.0) : 0.0;
    return (q - (a + t * d)).norm();
}

double edge_distance(const polygon& ring, const vec2& q)
{
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < ring.size(); ++i) best = std::min(best, to_segment(q, ring[i], ring[(i + 1) % ring.size()]));
    return best;
}

const region& side_region(const face_sides& fs, layer_side s) { return s == layer_side::bottom ? fs.bottom : fs.top; }

layer_side other(layer_side s) { return s == layer_side::top ? layer_side::bottom : layer_side::top; }

bool clear_of(const std::vector<polygon>& pads, const vec2& q, double clearance)
{
    return std::none_of(pads.begin(), pads.end(), [&](const polygon& pad) {
        return contains(region{{pad}, {}}, q) || edge_distance(pad, q) < clearance;
    });
}

bool hole_fits(const face_sides& fs, const vec2& q, const params& p)
{
    return contains(fs.top, q) && contains(fs.bottom, q) && edge_distance(fs.tile, q) >= p.holeEdgeClearance &&
           clear_of(fs.pads, q, p.hole_diameter() / 2 + p.holeWeb);
}

bool piece_ok(const face_sides& fs, layer_side s, const vec2& a, const vec2& b)
{
    return (a - b).norm() <= same_point || segment_inside(side_region(fs, s), a, b);
}

// Where on a-b a pass-through hole can sit so that a..h lies on side sa and h..b on the other.
// Scans from a's end; the first fit is the shortest stretch on sa.
bool find_pass(const face_sides& fs, const vec2& a, const vec2& b, layer_side sa, double from, double to,
               const params& p, vec2& hole)
{
    const double len = (b - a).norm();
    for (double d = from; d <= to; d += pass_step) {
        const vec2 h = a + (b - a) * (d / len);
        if (!hole_fits(fs, h, p)) continue;
        if (piece_ok(fs, sa, a, h) && piece_ok(fs, other(sa), h, b)) {
            hole = h;
            return true;
        }
    }
    return false;
}

struct path_result {
    std::vector<int> nodes;
    std::vector<int> arcs;  // arc index within out[node]
    double cost{};
};

double arc_cost(const cable_graph::arc& a, bool into_hole, const params& p)
{
    return p.wLen * a.length + p.wHole * (static_cast<double>(a.pass_holes.size()) + (into_hole ? 1 : 0));
}

// Dijkstra with banned nodes and banned (node, arc) pairs.
path_result shortest(const cable_graph& g, int s, int t, const std::vector<char>& banned_node,
                     const std::set<std::pair<int, int>>& banned_arc, const params& p)
{
    const int n = static_cast<int>(g.pos.size());
    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    std::vector<std::pair<int, int>> via(n, {-1, -1});
    using item = std::pair<double, int>;
    std::priority_queue<item, std::vector<item>, std::greater<>> q;
    dist[s] = 0;
    q.push({0, s});
    while (!q.empty()) {
        const auto [d, v] = q.top();
        q.pop();
        if (d > dist[v]) continue;
        if (v == t) break;
        for (int i = 0; i < static_cast<int>(g.out[v].size()); ++i) {
            const cable_graph::arc& a = g.out[v][i];
            if (banned_node[a.to] || banned_arc.count({v, i})) continue;
            const double nd = d + arc_cost(a, g.is_hole[a.to] != 0, p);
            if (nd < dist[a.to]) {
                dist[a.to] = nd;
                via[a.to] = {v, i};
                q.push({nd, a.to});
            }
        }
    }
    path_result r;
    if (!std::isfinite(dist[t])) return r;
    r.cost = dist[t];
    for (int v = t; v != s; v = via[v].first) {
        r.nodes.push_back(v);
        r.arcs.push_back(via[v].second);
    }
    r.nodes.push_back(s);
    std::reverse(r.nodes.begin(), r.nodes.end());
    std::reverse(r.arcs.begin(), r.arcs.end());
    return r;
}

double path_cost(const cable_graph& g, const std::vector<int>& nodes, const std::vector<int>& arcs, std::size_t upto,
                 const params& p)
{
    double c = 0;
    for (std::size_t i = 0; i < upto; ++i) {
        const cable_graph::arc& a = g.out[nodes[i]][arcs[i]];
        c += arc_cost(a, g.is_hole[a.to] != 0, p);
    }
    return c;
}

// Yen's k shortest simple paths.
std::vector<path_result> k_shortest(const cable_graph& g, int s, int t, int k, const params& p)
{
    const int n = static_cast<int>(g.pos.size());
    std::vector<path_result> found;
    std::vector<path_result> pending;
    path_result first = shortest(g, s, t, std::vector<char>(n, 0), {}, p);
    if (first.nodes.empty()) return found;
    found.push_back(first);
    while (static_cast<int>(found.size()) < k) {
        const path_result& last = found.back();
        for (std::size_t i = 0; i + 1 < last.nodes.size(); ++i) {
            const int spur = last.nodes[i];
            std::set<std::pair<int, int>> banned_arc;
            for (const path_result& f : found)
                if (f.nodes.size() > i && std::equal(f.nodes.begin(), f.nodes.begin() + static_cast<long>(i) + 1,
                                                     last.nodes.begin()))
                    banned_arc.insert({spur, f.arcs[i]});
            std::vector<char> banned_node(n, 0);
            for (std::size_t j = 0; j < i; ++j) banned_node[last.nodes[j]] = 1;
            const path_result tail = shortest(g, spur, t, banned_node, banned_arc, p);
            if (tail.nodes.empty()) continue;
            path_result total;
            total.nodes.assign(last.nodes.begin(), last.nodes.begin() + static_cast<long>(i));
            total.arcs.assign(last.arcs.begin(), last.arcs.begin() + static_cast<long>(i));
            total.nodes.insert(total.nodes.end(), tail.nodes.begin(), tail.nodes.end());
            total.arcs.insert(total.arcs.end(), tail.arcs.begin(), tail.arcs.end());
            total.cost = path_cost(g, total.nodes, total.arcs, total.arcs.size(), p);
            const auto same = [&](const path_result& o) { return o.nodes == total.nodes && o.arcs == total.arcs; };
            if (std::none_of(found.begin(), found.end(), same) && std::none_of(pending.begin(), pending.end(), same))
                pending.push_back(total);
        }
        if (pending.empty()) break;
        const auto best = std::min_element(pending.begin(), pending.end(),
                                           [](const path_result& x, const path_result& y) { return x.cost < y.cost; });
        found.push_back(*best);
        pending.erase(best);
    }
    return found;
}

}  // namespace

double cable_margin(const params& p) { return p.cableDiameter / 2 + p.holeClearance; }

std::vector<polygon> part_obstacles(const board& b, int face)
{
    const double m = cable_margin(b.params);
    std::vector<polygon> out;
    for (const part& pt : b.parts) {
        if (pt.face != face) continue;
        if (pt.kind == part_kind::battery) {
            polygon cell;
            // circumscribed, so the polygon covers the round cell
            const double r = coin_cell_radius / std::cos(M_PI / cell_sides);
            for (int i = 0; i < cell_sides; ++i) {
                const double a = 2 * M_PI * i / cell_sides;
                cell.push_back(pt.pos + r * vec2(std::cos(a), std::sin(a)));
            }
            out.push_back(cell);
            double tab_inner = -pt.body.x() / 2;
            for (const part_pad& pad : pt.pads)
                if (!pad.round) tab_inner = (pad.pos - pt.pos).dot(pt.axis) + pad.size.x() / 2;
            // pulled back by the margin so the + tab stays reachable once grown
            out.push_back(box_polygon(pt.pos, pt.axis, tab_inner + m, pt.body.x() / 2, pt.body.y() / 2));
            continue;
        }
        double inner = std::numeric_limits<double>::infinity();
        double half_height = 0;
        for (const part_pad& pad : pt.pads) {
            inner = std::min(inner, std::abs((pad.pos - pt.pos).dot(pt.axis)) - pad.size.x() / 2);
            half_height = std::max(half_height, pad.size.y() / 2);
        }
        // the package between its pads; pulled back along the axis so the pads stay reachable
        const double half = std::max(inner - m, 0.05);
        out.push_back(box_polygon(pt.pos, pt.axis, -half, half, half_height));
    }
    return out;
}

std::vector<polygon> housing_footprints(const board& b, int face)
{
    const params& p = b.params;
    std::vector<polygon> out;
    for (const pogo_connector& c : b.connectors) {
        if (c.pin_face == face)
            out.push_back(box_polygon(c.male_centre, c.male_dir, -c.length / 2, c.length / 2, p.pogoHousingWidth / 2));
        if (c.pad_face == face)
            out.push_back(box_polygon(c.female_centre, c.female_dir, -c.female_length / 2, c.female_length / 2,
                                      p.pogoFemaleWidth / 2));
    }
    return out;
}

std::vector<polygon> pad_outlines(const board& b, int face)
{
    std::vector<polygon> out;
    for (const part& pt : b.parts) {
        if (pt.face != face) continue;
        for (const part_pad& pad : pt.pads) {
            if (!pad.round) {
                out.push_back(box_polygon(pad.pos, pt.axis, -pad.size.x() / 2, pad.size.x() / 2, pad.size.y() / 2));
                continue;
            }
            polygon disc;
            const double r = pad.size.x() / 2 / std::cos(M_PI / cell_sides);
            for (int i = 0; i < cell_sides; ++i) {
                const double a = 2 * M_PI * i / cell_sides;
                disc.push_back(pad.pos + r * vec2(std::cos(a), std::sin(a)));
            }
            out.push_back(disc);
        }
    }
    return out;
}

bool clear_of_pads(const board& b, int face, const vec2& q, double clearance)
{
    return clear_of(pad_outlines(b, face), q, clearance);
}

face_sides face_free_space(const board& b, int face)
{
    face_sides fs;
    fs.face = face;
    const auto& corners = b.net.faces[face].flat;
    fs.tile.assign(corners.begin(), corners.end());
    const double m = cable_margin(b.params);
    fs.top = free_region(fs.tile, part_obstacles(b, face), m);
    fs.bottom = free_region(fs.tile, {}, m);
    fs.top_tri = triangulate(fs.top);
    fs.top_corners = free_corners(fs.top);
    fs.pads = pad_outlines(b, face);
    return fs;
}

face_sides clear_of_housings(const board& b, face_sides fs)
{
    fs.bottom = free_region(fs.tile, housing_footprints(b, fs.face), cable_margin(b.params));
    return fs;
}

std::vector<vec2> hole_slots(const face_sides& fs, const std::vector<solder_point>& points, const params& p)
{
    std::set<int> bent;  // corners the taut paths bend at
    for (std::size_t i = 0; i < points.size(); ++i)
        for (std::size_t j = i + 1; j < points.size(); ++j)
            for (const auto& c : corridors(fs.top_tri, points[i].pos, points[j].pos, p.homotopyK)) {
                const std::vector<vec2> path = funnel(fs.top_tri, c, points[i].pos, points[j].pos);
                for (std::size_t k = 1; k + 1 < path.size(); ++k)
                    for (int ci = 0; ci < static_cast<int>(fs.top_corners.size()); ++ci)
                        if ((fs.top_corners[ci].pos - path[k]).norm() < 1e-6) bent.insert(ci);
            }
    std::vector<vec2> slots;
    for (const int ci : bent)
        for (int k = 0; k < p.holeSlots; ++k) {
            const corner& c = fs.top_corners[ci];
            const vec2 q = c.pos + c.bisector * (p.hole_diameter() / 2 + p.holeWeb + k * p.wire_pitch());
            if (!hole_fits(fs, q, p)) continue;
            if (std::any_of(slots.begin(), slots.end(), [&](const vec2& s) { return (s - q).norm() < p.hole_diameter() + p.holeWeb; }))
                continue;
            slots.push_back(q);
        }
    // a ring around each top pad, so several cables leaving one pad can each dive through their own hole
    const double ring = p.hole_diameter() + p.holeWeb;
    for (const solder_point& sp : points) {
        if (sp.side != layer_side::top) continue;
        for (int k = 0; k < pad_ring_slots; ++k) {
            const vec2 dir(std::cos(2 * M_PI * k / pad_ring_slots), std::sin(2 * M_PI * k / pad_ring_slots));
            // pushed out until it clears the pad itself
            double d = ring;
            while (d <= ring + ring_reach && !hole_fits(fs, sp.pos + d * dir, p)) d += pass_step;
            const vec2 q = sp.pos + d * dir;
            if (d > ring + ring_reach) continue;
            if (std::any_of(slots.begin(), slots.end(), [&](const vec2& s) { return (s - q).norm() < p.hole_diameter() + p.holeWeb; }))
                continue;
            slots.push_back(q);
        }
    }
    return slots;
}

std::vector<vec2> pin_approach_slots(const face_sides& fs, const board& b, const params& p)
{
    vec2 centre = vec2::Zero();
    for (const vec2& c : fs.tile) centre += c;
    centre /= static_cast<double>(fs.tile.size());
    std::vector<vec2> out;
    for (const pogo_connector& c : b.connectors) {
        if (c.pin_face != fs.face && c.pad_face != fs.face) continue;
        const vec2& dir = c.pin_face == fs.face ? c.male_dir : c.female_dir;
        const vec2& mid = c.pin_face == fs.face ? c.male_centre : c.female_centre;
        vec2 in(-dir.y(), dir.x());
        if (in.dot(centre - mid) < 0) in = -in;
        for (std::size_t k = 0; k < c.pairs.size(); ++k) {
            const int q = c.pairs[k];
            const int v = c.pin_face == fs.face ? b.pogo_pin_nodes[q] : b.pogo_pad_nodes[q];
            // every other pin a wire pitch further out: neighbouring slots one pin pitch apart would clash
            const double width = c.pin_face == fs.face ? p.pogoHousingWidth : p.pogoFemaleWidth;
            const double reach = width / 2 + p.hole_diameter() / 2 + p.holeWeb +
                                 static_cast<double>(k % 2) * p.wire_pitch();
            const vec2 s = b.graph.nodes[v].pos + in * reach;
            if (hole_fits(fs, s, p)) out.push_back(s);
        }
    }
    return out;
}

cable_graph build_cable_graph(const face_sides& fs, const std::vector<vec2>& slots,
                              const std::vector<solder_point>& points, const params& p)
{
    cable_graph g;
    const auto add = [&](const vec2& pos, layer_side s, bool hole) {
        g.pos.push_back(pos);
        g.side.push_back(s);
        g.is_hole.push_back(hole ? 1 : 0);
        g.out.emplace_back();
        return static_cast<int>(g.pos.size()) - 1;
    };
    // a slot has an arrival and a departure node per side; arriving on one side leaves on the other
    struct slot_nodes {
        int in_top, in_bottom, out_top, out_bottom;
    };
    std::vector<slot_nodes> sn;
    for (const vec2& q : slots) {
        slot_nodes s{add(q, layer_side::top, true), add(q, layer_side::bottom, true), add(q, layer_side::top, false),
                     add(q, layer_side::bottom, false)};
        g.out[s.in_top].push_back({s.out_bottom, 0, {}, layer_side::bottom});
        g.out[s.in_bottom].push_back({s.out_top, 0, {}, layer_side::top});
        sn.push_back(s);
    }
    for (const solder_point& sp : points) {
        g.start_of.push_back(add(sp.pos, sp.side, false));
        g.end_of.push_back(add(sp.pos, sp.side, false));
        g.solder_node.push_back(sp.node);
    }

    struct end {
        int node;
        vec2 pos;
        layer_side side;
    };
    std::vector<end> starts;
    std::vector<end> ends;
    for (const slot_nodes& s : sn) {
        starts.push_back({s.out_top, g.pos[s.out_top], layer_side::top});
        starts.push_back({s.out_bottom, g.pos[s.out_bottom], layer_side::bottom});
        ends.push_back({s.in_top, g.pos[s.in_top], layer_side::top});
        ends.push_back({s.in_bottom, g.pos[s.in_bottom], layer_side::bottom});
    }
    for (std::size_t i = 0; i < points.size(); ++i) {
        starts.push_back({g.start_of[i], points[i].pos, points[i].side});
        ends.push_back({g.end_of[i], points[i].pos, points[i].side});
    }

    const double gap = p.hole_diameter() / 2 + p.holeWeb;  // hole kept off the piece's ends
    const double hole_spacing = p.hole_diameter() + p.holeWeb;
    for (const end& u : starts)
        for (const end& v : ends) {
            const double len = (v.pos - u.pos).norm();
            if (len <= same_point || len > p.maxRun) continue;
            if (u.side == v.side) {
                if (piece_ok(fs, u.side, u.pos, v.pos)) {
                    g.out[u.node].push_back({v.node, len, {}, u.side});
                    continue;
                }
                // dive: two pass-through holes, the middle on the other side
                // and the same one hole spacing further in, so two cables leaving one pad need not share a hole
                if (len <= 2 * gap + p.wire_pitch()) continue;
                double from_u = gap;
                for (int shift = 0; shift < pass_shifts; ++shift) {
                    vec2 h1;
                    vec2 h2;
                    if (!find_pass(fs, u.pos, v.pos, u.side, from_u, len - gap - p.wire_pitch(), p, h1)) break;
                    double from_v = gap;
                    for (int shift2 = 0; shift2 < pass_shifts; ++shift2) {
                        if (!find_pass(fs, v.pos, h1, v.side, from_v, (v.pos - h1).norm() - p.wire_pitch(), p, h2)) break;
                        g.out[u.node].push_back({v.node, len, {h1, h2}, u.side});
                        from_v = (h2 - v.pos).norm() + hole_spacing;
                    }
                    from_u = (h1 - u.pos).norm() + hole_spacing;
                }
            } else if (len > 2 * gap) {
                // the hole as near either end as it fits, and one hole spacing further in
                std::vector<vec2> placed;
                for (const auto& [a, b, sa] : {std::tuple{u.pos, v.pos, u.side}, std::tuple{v.pos, u.pos, v.side}}) {
                    double from = gap;
                    for (int shift = 0; shift < pass_shifts; ++shift) {
                        vec2 h;
                        if (!find_pass(fs, a, b, sa, from, len - gap, p, h)) break;
                        from = (h - a).norm() + hole_spacing;
                        if (std::any_of(placed.begin(), placed.end(), [&](const vec2& q) { return (q - h).norm() < hole_spacing; }))
                            continue;
                        placed.push_back(h);
                        g.out[u.node].push_back({v.node, len, {h}, u.side});
                    }
                }
            }
        }
    return g;
}

std::vector<cable_candidate> cable_candidates(const cable_graph& g, int face, int a, int b, const params& p)
{
    std::vector<cable_candidate> out;
    const int want = std::max(1, p.cableCandidates);
    for (const path_result& r : k_shortest(g, g.start_of[a], g.end_of[b], 2 * want, p)) {
        cable_candidate c;
        c.face = face;
        c.from = g.solder_node[a];
        c.to = g.solder_node[b];
        vec2 at = g.pos[r.nodes.front()];
        for (std::size_t i = 0; i < r.arcs.size(); ++i) {
            const cable_graph::arc& arc = g.out[r.nodes[i]][r.arcs[i]];
            const int to = arc.to;
            if (g.is_hole[to] == 0 && g.is_hole[r.nodes[i]] != 0) continue;  // the through step inside a slot
            layer_side s = arc.side;
            for (const vec2& h : arc.pass_holes) {
                c.segments.push_back({at, h, s});
                c.holes.push_back(h);
                at = h;
                s = other(s);
            }
            c.segments.push_back({at, g.pos[to], s});
            c.length += arc.length;
            at = g.pos[to];
            if (g.is_hole[to] != 0) c.holes.push_back(at);
        }
        if (static_cast<int>(c.holes.size()) > p.maxCableHoles) continue;
        out.push_back(std::move(c));
        if (static_cast<int>(out.size()) == want) break;
    }
    return out;
}

}  // namespace chitri
