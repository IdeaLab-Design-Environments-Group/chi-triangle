#include "chitri/select.hpp"

#include "chitri/overlap.hpp"
#include "chitri/pogo.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>

namespace chitri {

namespace {

constexpr std::size_t pin_pads = 2;  // pads each pogo end is paired with, nearest first

bool is_pad(node_kind k) { return k == node_kind::led_pad || k == node_kind::battery_pad; }

// Pogo pair index per pogo end node of the board graph.
std::map<int, int> pogo_of_node(const board& b)
{
    std::map<int, int> out;
    for (std::size_t i = 0; i < b.pogos.size(); ++i) {
        out[b.pogo_pin_nodes[i]] = static_cast<int>(i);
        out[b.pogo_pad_nodes[i]] = static_cast<int>(i);
    }
    return out;
}

double segment_distance(const vec2& q, const vec2& a, const vec2& b)
{
    const vec2 d = b - a;
    const double t = d.squaredNorm() > 0 ? std::clamp((q - a).dot(d) / d.squaredNorm(), 0.0, 1.0) : 0.0;
    return (q - (a + t * d)).norm();
}

bool holes_clash(const cable_candidate& x, const cable_candidate& y, double min_gap)
{
    for (const vec2& h : x.holes)
        for (const vec2& k : y.holes)
            if ((h - k).norm() < min_gap) return true;
    return false;
}

bool strips_clash(const cable_candidate& x, const cable_candidate& y, double cable)
{
    for (const cable_segment& s : x.segments)
        for (const cable_segment& t : y.segments)
            if (s.side == t.side && same_strip(s.a, s.b, t.a, t.b, cable)) return true;
    return false;
}

int crossings(const cable_candidate& x, const cable_candidate& y)
{
    int n = 0;
    for (const cable_segment& s : x.segments)
        for (const cable_segment& t : y.segments)
            if (s.side == t.side && segments_cross(s.a, s.b, t.a, t.b)) ++n;
    return n;
}

// Whether a cable clashes with housing c on its face: an underside piece passing within a cable radius of
// it, a hole in it, or a top piece over one of its tails.
bool under_housing(const board& b, const cable_candidate& x, const pogo_connector& c, const params& p)
{
    const double r = p.cableDiameter / 2;
    for (const int q : c.pairs)
        for (const int v : {b.pogo_pin_nodes[q], b.pogo_pad_nodes[q]}) {
            const node& tail = b.graph.nodes[v];
            if (tail.face != x.face) continue;
            for (const cable_segment& s : x.segments)
                if (s.side == layer_side::top && segment_distance(tail.pos, s.a, s.b) < r) return true;
        }
    for (const vec2& h : x.holes)
        if (pogo_covers(c, x.face, h, p.hole_diameter() / 2, p)) return true;
    for (const cable_segment& s : x.segments) {
        if (s.side != layer_side::bottom) continue;
        const double len = (s.b - s.a).norm();
        const int n = std::max(1, static_cast<int>(std::ceil(len / (r / 2))));
        // ends sit on pins and pads of their own housing; leave them out
        for (int i = 1; i < n; ++i)
            if (pogo_covers(c, x.face, s.a + (s.b - s.a) * (static_cast<double>(i) / n), r, p)) return true;
    }
    return false;
}

// A cable ending at a pin of housing c reaches the pin's tail from outside: no hole under c, and no
// piece within a cable radius of c's other pins and pads.
bool threads_housing(const board& b, const cable_candidate& x, const pogo_connector& c, const params& p)
{
    for (const vec2& h : x.holes)
        if (pogo_covers(c, x.face, h, p.hole_diameter() / 2, p)) return true;
    for (const int q : c.pairs)
        for (const int v : {b.pogo_pin_nodes[q], b.pogo_pad_nodes[q]}) {
            const node& e = b.graph.nodes[v];
            if (v == x.from || v == x.to || e.face != x.face) continue;
            for (const cable_segment& s : x.segments)
                if (segment_distance(e.pos, s.a, s.b) < p.cableDiameter / 2) return true;
        }
    return false;
}

struct offered {
    cable_candidate cable;
    int net{};
};

std::vector<offered> offer_cables(const board& b, const params& p)
{
    const std::map<int, int> pogo_at = pogo_of_node(b);
    std::vector<offered> out;
    for (const face& f : b.net.faces) {
        const face_sides fs = face_free_space(b, f.id);
        std::vector<solder_point> points;
        std::vector<int> net_of;  // -1 for pogo ends, usable by any net
        for (int n = 0; n < static_cast<int>(b.terminals.size()); ++n)
            for (const int v : b.terminals[n].nodes)
                if (b.graph.nodes[v].face == f.id) {
                    points.push_back({v, b.graph.nodes[v].pos, b.graph.nodes[v].side});
                    net_of.push_back(n);
                }
        for (const auto& [v, q] : pogo_at)
            if (b.graph.nodes[v].face == f.id) {
                points.push_back({v, b.graph.nodes[v].pos, b.graph.nodes[v].side});
                net_of.push_back(-1);
            }
        std::vector<vec2> slots = hole_slots(fs, points, p);
        for (const vec2& s : pin_approach_slots(fs, b, p)) slots.push_back(s);
        // a second graph whose underside skips every housing, so some cables survive whichever are chosen
        const std::array<cable_graph, 2> graphs{build_cable_graph(fs, slots, points, p),
                                                build_cable_graph(clear_of_housings(b, fs), slots, points, p)};

        const auto connector_of = [&](int i) {
            const auto it = pogo_at.find(points[i].node);
            return it == pogo_at.end() ? -1 : b.pogos[it->second].connector;
        };
        const auto joint_of = [&](int i) {
            const int c = connector_of(i);
            return c < 0 ? -1 : b.connectors[c].seam;
        };
        for (int n = 0; n < static_cast<int>(b.terminals.size()); ++n) {
            std::vector<int> mine;
            for (int i = 0; i < static_cast<int>(points.size()); ++i)
                if (net_of[i] == n || net_of[i] < 0) mine.push_back(i);
            std::set<std::pair<int, int>> pairs;
            // every two pads of the net, then each point to its nearest pogo ends on other joints
            for (const int i : mine)
                for (const int j : mine)
                    if (i < j && net_of[i] >= 0 && net_of[j] >= 0) pairs.insert({i, j});
            for (const int i : mine) {
                std::vector<int> near;
                for (const int j : mine)
                    if (j != i && net_of[j] < 0 && !(joint_of(i) >= 0 && joint_of(i) == joint_of(j))) near.push_back(j);
                std::sort(near.begin(), near.end(), [&](int x, int y) {
                    return (points[x].pos - points[i].pos).norm() < (points[y].pos - points[i].pos).norm();
                });
                if (static_cast<int>(near.size()) > p.cableNeighbours) near.resize(p.cableNeighbours);
                for (const int j : near) pairs.insert({std::min(i, j), std::max(i, j)});
            }
            // and each pogo end to its nearest pads, so every pin has a way in
            for (const int i : mine) {
                if (net_of[i] >= 0) continue;
                std::vector<int> pads;
                for (const int j : mine)
                    if (net_of[j] >= 0) pads.push_back(j);
                std::sort(pads.begin(), pads.end(), [&](int x, int y) {
                    return (points[x].pos - points[i].pos).norm() < (points[y].pos - points[i].pos).norm();
                });
                if (pads.size() > pin_pads) pads.resize(pin_pads);
                for (const int j : pads) pairs.insert({std::min(i, j), std::max(i, j)});
            }
            for (const auto& [i, j] : pairs) {
                std::vector<cable_candidate> found = cable_candidates(graphs[0], f.id, i, j, p);
                const auto clears_all = [&](const cable_candidate& c) {
                    return std::none_of(b.connectors.begin(), b.connectors.end(), [&](const pogo_connector& con) {
                        return (con.pin_face == f.id || con.pad_face == f.id) && under_housing(b, c, con, p);
                    });
                };
                if (std::none_of(found.begin(), found.end(), clears_all))
                    for (cable_candidate& c : cable_candidates(graphs[1], f.id, i, j, p))
                        if (std::none_of(found.begin(), found.end(), [&](const cable_candidate& d) { return d.holes == c.holes; }))
                            found.push_back(std::move(c));
                for (cable_candidate& c : found) {
                    const bool through_own = std::any_of(points.begin(), points.end(), [&](const solder_point& sp) {
                        const int con = connector_of(static_cast<int>(&sp - points.data()));
                        return con >= 0 && (sp.node == c.from || sp.node == c.to) &&
                               threads_housing(b, c, b.connectors[con], p);
                    });
                    if (!through_own) out.push_back({std::move(c), n});
                }
            }
        }
    }
    return out;
}

}  // namespace

selection select_cables(const board& b, const params& p)
{
    const std::vector<offered> cands = offer_cables(b, p);
    const int nets = static_cast<int>(b.terminals.size());
    const std::map<int, int> pogo_at = pogo_of_node(b);
    milp_model m;
    std::vector<int> x(cands.size());
    for (std::size_t i = 0; i < cands.size(); ++i)
        x[i] = m.add_var(p.wLen * cands[i].cable.length + p.wHole * static_cast<double>(cands[i].cable.holes.size()), 0, 1,
                         true);
    std::vector<int> y(b.connectors.size());
    for (std::size_t c = 0; c < b.connectors.size(); ++c) y[c] = m.add_var(p.wConnector, 0, 1, true);
    std::map<int, std::vector<std::pair<int, double>>> per_joint;
    for (std::size_t c = 0; c < b.connectors.size(); ++c) per_joint[b.connectors[c].seam].push_back({y[c], 1});
    for (const auto& [joint, row] : per_joint) m.add_row(row, -1e30, 1);  // one housing per joint
    std::vector<std::vector<int>> z(b.pogos.size(), std::vector<int>(nets));
    for (std::size_t q = 0; q < b.pogos.size(); ++q) {
        std::vector<std::pair<int, double>> row;
        for (int n = 0; n < nets; ++n) {
            z[q][n] = m.add_var(p.wPogo, 0, 1, true);
            row.push_back({z[q][n], 1});
        }
        row.push_back({y[b.pogos[q].connector], -1});
        m.add_row(row, -1e30, 0);
    }

    for (int n = 0; n < nets; ++n) {
        const std::vector<int>& terms = b.terminals[n].nodes;
        const double cap = static_cast<double>(terms.size()) - 1;
        std::map<int, std::vector<std::pair<int, double>>> balance;  // node -> flow terms (out +, in -)
        const auto add_flow = [&](int u, int v, int gate) {
            for (const auto& [from, to] : {std::pair{u, v}, std::pair{v, u}}) {
                const int f = m.add_var(0, 0, cap, false);
                m.add_row({{f, 1}, {gate, -cap}}, -1e30, 0);
                balance[from].push_back({f, 1});
                balance[to].push_back({f, -1});
            }
        };
        for (std::size_t i = 0; i < cands.size(); ++i)
            if (cands[i].net == n) add_flow(cands[i].cable.from, cands[i].cable.to, x[i]);
        for (std::size_t q = 0; q < b.pogos.size(); ++q) add_flow(b.pogo_pin_nodes[q], b.pogo_pad_nodes[q], z[q][n]);
        const std::set<int> term_set(terms.begin(), terms.end());
        for (const int v : terms) balance[v];
        for (auto& [v, row] : balance) {
            const double rhs = v == terms.front() ? cap : (term_set.count(v) ? -1.0 : 0.0);
            m.add_row(row, rhs, rhs);
        }

        // cables meeting at each pad or pogo end
        std::map<int, std::vector<std::pair<int, double>>> degree;
        for (std::size_t i = 0; i < cands.size(); ++i)
            if (cands[i].net == n) {
                degree[cands[i].cable.from].push_back({x[i], 1});
                degree[cands[i].cable.to].push_back({x[i], 1});
            }
        for (auto& [v, row] : degree) {
            const node& nd = b.graph.nodes[v];
            if (is_pad(nd.kind)) {
                const int limit = cable_limit(nd, p);
                m.add_row(row, 1, limit >= 0 ? limit : 1e30);
            } else if (const auto it = pogo_at.find(v); it != pogo_at.end()) {
                // one cable soldered at each end of a contact in use
                row.push_back({z[it->second][n], -1});
                m.add_row(row, 0, 0);
            }
        }
        for (const int v : terms)
            if (!degree.count(v)) m.add_row({}, 1, 1e30);  // a pad no cable reaches: infeasible, as it should be

        // a tree: edges = nodes - 1, each contact adding two nodes and one edge
        std::vector<std::pair<int, double>> tree;
        for (std::size_t i = 0; i < cands.size(); ++i)
            if (cands[i].net == n) tree.push_back({x[i], 1});
        for (std::size_t q = 0; q < b.pogos.size(); ++q) tree.push_back({z[q][n], -1});
        m.add_row(tree, cap, cap);
    }

    // pairwise rules: clashes forbid a pair, crossings price it
    const double hole_gap = p.hole_diameter() + p.holeWeb;
    std::vector<std::pair<int, int>> clashes;           // candidate pairs never chosen together
    std::vector<std::pair<int, int>> housing_clashes;   // (candidate, connector)
    std::map<std::pair<int, int>, int> crossing_count;  // two nets' candidates crossing on one side
    for (std::size_t i = 0; i < cands.size(); ++i) {
        const cable_candidate& ci = cands[i].cable;
        for (std::size_t j = i + 1; j < cands.size(); ++j) {
            const cable_candidate& cj = cands[j].cable;
            if (ci.face != cj.face) continue;
            const bool same_net = cands[i].net == cands[j].net;
            if (holes_clash(ci, cj, hole_gap) || (!same_net && strips_clash(ci, cj, p.cableDiameter)))
                clashes.push_back({static_cast<int>(i), static_cast<int>(j)});
            else if (!same_net)
                if (const int k = crossings(ci, cj); k > 0) crossing_count[{static_cast<int>(i), static_cast<int>(j)}] = k;
        }
        for (std::size_t c = 0; c < b.connectors.size(); ++c) {
            const pogo_connector& con = b.connectors[c];
            if (con.pin_face != ci.face && con.pad_face != ci.face) continue;
            const auto ends_at = [&](int v) {
                const auto it = pogo_at.find(v);
                return it != pogo_at.end() && b.pogos[it->second].connector == static_cast<int>(c);
            };
            if (!ends_at(ci.from) && !ends_at(ci.to) && under_housing(b, ci, con, p))
                housing_clashes.push_back({static_cast<int>(i), static_cast<int>(c)});
        }
    }

    for (const std::vector<int>& clique : clique_cover(static_cast<int>(cands.size()), clashes)) {
        std::vector<std::pair<int, double>> row;
        for (const int i : clique) row.push_back({x[i], 1});
        m.add_row(std::move(row), -1e30, 1);
    }
    for (const auto& [i, c] : housing_clashes) m.add_row({{x[i], 1}, {y[c], 1}}, -1e30, 1);

    // w is 1 when both crossing candidates are chosen
    for (const auto& [ij, k] : crossing_count) {
        const int w = m.add_var(p.wCross * k, 0, 1, false);
        m.add_row({{x[ij.first], 1}, {x[ij.second], 1}, {w, -1}}, -1e30, 1);
    }

    selection s;
    s.candidates = static_cast<int>(cands.size());
    const milp_result r = solve_milp(m, p.milpTimeLimit, p.milpGap);
    s.status = r.status;
    if (r.status != milp_status::optimal && r.status != milp_status::feasible) return s;

    s.objective = r.objective;
    const auto on = [&](int v) { return r.values[v] > 0.5; };
    for (std::size_t i = 0; i < cands.size(); ++i)
        if (on(x[i])) {
            s.cables.push_back(cands[i].cable);
            s.cable_net.push_back(cands[i].net);
        }
    for (std::size_t c = 0; c < b.connectors.size(); ++c)
        if (on(y[c])) s.connectors.push_back(static_cast<int>(c));
    for (std::size_t q = 0; q < b.pogos.size(); ++q)
        for (int n = 0; n < nets; ++n)
            if (on(z[q][n])) s.pogo_use.push_back({static_cast<int>(q), n});
    return s;
}

std::vector<std::string> pogo_threading_errors(const board& b, const std::vector<net_route>& routes)
{
    const routing_graph& g = b.graph;
    const params& p = b.params;
    const std::map<int, int> pogo_at = pogo_of_node(b);
    std::set<int> used;
    for (const net_route& r : routes)
        for (const int e : r.edges)
            if (g.edges[e].kind == edge_kind::pogo) used.insert(b.pogos[pogo_at.at(g.edges[e].a)].connector);
    std::vector<std::string> out;
    const double r = p.cableDiameter / 2;
    for (const int c : used) {
        const pogo_connector& con = b.connectors[c];
        std::vector<int> ends;
        for (const int q : con.pairs) {
            ends.push_back(b.pogo_pin_nodes[q]);
            ends.push_back(b.pogo_pad_nodes[q]);
        }
        for (const net_route& route : routes)
            for (const int e : route.edges) {
                const edge& ed = g.edges[e];
                const node& a = g.nodes[ed.a];
                const node& bn = g.nodes[ed.b];
                if (ed.kind == edge_kind::through && a.kind == node_kind::hole &&
                    pogo_covers(con, a.face, a.pos, p.hole_diameter() / 2, p))
                    out.push_back(route.net + ": hole " + std::to_string(a.source_id) + " under connector " +
                                  std::to_string(c));
                if ((ed.kind != edge_kind::run && ed.kind != edge_kind::pad) || a.face != bn.face) continue;
                for (const int v : ends) {
                    if (v == ed.a || v == ed.b || g.nodes[v].face != a.face) continue;
                    if (segment_distance(g.nodes[v].pos, a.pos, bn.pos) < r)
                        out.push_back(route.net + ": cable over pogo end " + std::to_string(v) + " of connector " +
                                      std::to_string(c));
                }
            }
    }
    return out;
}

std::vector<std::string> pad_hole_errors(const board& b, const std::vector<net_route>& routes)
{
    const routing_graph& g = b.graph;
    const double clearance = b.params.hole_diameter() / 2 + b.params.holeWeb;
    std::vector<std::string> out;
    for (const net_route& route : routes)
        for (const int e : route.edges) {
            const edge& ed = g.edges[e];
            const node& a = g.nodes[ed.a];
            if (ed.kind != edge_kind::through || a.kind != node_kind::hole) continue;
            if (!clear_of_pads(b, a.face, a.pos, clearance))
                out.push_back(route.net + ": hole " + std::to_string(a.source_id) + " on a pad");
        }
    return out;
}

std::vector<net_route> apply_selection(board& b, const selection& s)
{
    const routing_graph old = std::move(b.graph);
    routing_graph g;
    std::map<int, int> remap;
    const auto keep = [&](int v) {
        const auto it = remap.find(v);
        if (it != remap.end()) return it->second;
        node n = old.nodes[v];
        n.resource = g.resource_count++;
        g.nodes.push_back(n);
        return remap[v] = static_cast<int>(g.nodes.size()) - 1;
    };
    for (terminal_set& t : b.terminals)
        for (int& v : t.nodes) v = keep(v);
    for (part& pt : b.parts)
        for (int& v : pt.pad_nodes) v = keep(v);
    std::vector<int> pogo_edge(b.pogos.size());
    for (std::size_t q = 0; q < b.pogos.size(); ++q) {
        const int pin = keep(b.pogo_pin_nodes[q]);
        const int pad = keep(b.pogo_pad_nodes[q]);
        // the two ends of a contact touch once folded
        g.nodes[pad].resource = g.nodes[pin].resource;
        b.pogo_pin_nodes[q] = pin;
        b.pogo_pad_nodes[q] = pad;
        pogo_edge[q] = static_cast<int>(g.edges.size());
        edge e{pin, pad, edge_kind::pogo, layer_side::none, 0};
        e.group = b.pogos[q].connector;
        g.edges.push_back(e);
    }

    std::vector<net_route> routes(b.terminals.size());
    for (std::size_t n = 0; n < b.terminals.size(); ++n) routes[n].net = b.terminals[n].net;
    b.holes.clear();
    const auto add_node = [&](node_kind kind, int face, layer_side side, const vec2& pos, int resource, int source) {
        node n;
        n.kind = kind;
        n.face = face;
        n.side = side;
        n.pos = pos;
        n.folded = b.net.faces[face].to_folded(pos);
        n.resource = resource;
        n.source_id = source;
        g.nodes.push_back(n);
        return static_cast<int>(g.nodes.size()) - 1;
    };
    for (std::size_t k = 0; k < s.cables.size(); ++k) {
        const cable_candidate& c = s.cables[k];
        std::vector<int>& edges = routes[s.cable_net[k]].edges;
        int at = remap.at(c.from);
        for (std::size_t i = 0; i < c.segments.size(); ++i) {
            const cable_segment& seg = c.segments[i];
            int next = -1;
            int after = -1;
            if (i + 1 < c.segments.size()) {
                const int id = static_cast<int>(b.holes.size());
                const int r = g.resource_count++;
                hole_site h;
                h.face = c.face;
                h.pos = seg.b;
                h.top_node = add_node(node_kind::hole, c.face, layer_side::top, seg.b, r, id);
                h.bottom_node = add_node(node_kind::hole, c.face, layer_side::bottom, seg.b, r, id);
                b.holes.push_back(h);
                next = seg.side == layer_side::top ? h.top_node : h.bottom_node;
                after = seg.side == layer_side::top ? h.bottom_node : h.top_node;
            } else {
                next = remap.at(c.to);
            }
            const bool pad = is_pad(g.nodes[at].kind) || is_pad(g.nodes[next].kind) ||
                             g.nodes[at].kind == node_kind::pogo_end || g.nodes[next].kind == node_kind::pogo_end;
            edges.push_back(static_cast<int>(g.edges.size()));
            g.edges.push_back({at, next, pad ? edge_kind::pad : edge_kind::run, seg.side, (seg.b - seg.a).norm()});
            if (after >= 0) {
                edges.push_back(static_cast<int>(g.edges.size()));
                g.edges.push_back({next, after, edge_kind::through, layer_side::none, 0});
                at = after;
            }
        }
    }
    for (const auto& [q, n] : s.pogo_use) routes[n].edges.push_back(pogo_edge[q]);
    b.graph = std::move(g);
    return routes;
}

}  // namespace chitri
