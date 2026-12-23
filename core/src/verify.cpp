#include "chitri/verify.hpp"

#include "chitri/overlap.hpp"

#include <map>
#include <numeric>
#include <set>
#include <utility>

namespace chitri {

namespace {

class disjoint_sets {
public:
    explicit disjoint_sets(int n) : parent_(n) { std::iota(parent_.begin(), parent_.end(), 0); }

    int find(int v)
    {
        while (parent_[v] != v) {
            parent_[v] = parent_[parent_[v]];
            v = parent_[v];
        }
        return v;
    }

    // the smaller root wins, so roots do not depend on call order
    void unite(int a, int b)
    {
        a = find(a);
        b = find(b);
        if (a == b) return;
        if (b < a) std::swap(a, b);
        parent_[b] = a;
    }

private:
    std::vector<int> parent_;
};

bool is_pad_kind(node_kind k) { return k == node_kind::led_pad || k == node_kind::battery_pad; }

bool valid_node(const routing_graph& g, int v) { return v >= 0 && v < static_cast<int>(g.nodes.size()); }

// A cable runs straight and bends only where it is locked, so a run into a hole goes through it
// and a run to a pogo pin crosses on it.
// Pads sit on top, so each is reached on the top side. A cable splits only at its net's pads, each
// holding at most its cable limit. Returns the problem count.
int check_cables(const routing_graph& g, const std::vector<terminal_set>& terminals,
                 const std::vector<net_route>& routes, const params& p, std::vector<std::string>& messages)
{
    const std::vector<int> through = through_edges(g);
    int problems = 0;
    for (const net_route& r : routes) {
        std::map<int, int> degree;
        for (const int i : r.edges)
            if (i >= 0 && i < static_cast<int>(g.edges.size())) {
                ++degree[g.edges[i].a];
                ++degree[g.edges[i].b];
            }
        std::set<int> pads;
        for (const terminal_set& t : terminals)
            if (t.net == r.net) pads.insert(t.nodes.begin(), t.nodes.end());
        for (const auto [v, d] : degree) {
            if (!valid_node(g, v)) continue;
            const int limit = pads.count(v) ? cable_limit(g.nodes[v], p) : 2;
            if (limit >= 0 && d > limit) {
                messages.push_back(r.net + ": " + std::to_string(d) + " cables meet at node " + std::to_string(v) +
                                   (pads.count(v) ? ", over the pad's limit" : ", away from a pad"));
                ++problems;
            }
        }
        std::vector<char> uses(g.edges.size(), 0);
        for (const int i : r.edges)
            if (i >= 0 && i < static_cast<int>(g.edges.size())) uses[i] = 1;
        for (const int i : r.edges) {
            if (i < 0 || i >= static_cast<int>(g.edges.size())) continue;
            const edge& e = g.edges[i];
            if (e.kind == edge_kind::through || e.kind == edge_kind::pogo) continue;
            // a pad or pin tail is reached on the side the board put it
            layer_side pad_side = layer_side::top;
            for (const int v : {e.a, e.b})
                if (valid_node(g, v) && (is_pad_kind(g.nodes[v].kind) || g.nodes[v].kind == node_kind::pogo_end) &&
                    g.nodes[v].side != layer_side::none)
                    pad_side = g.nodes[v].side;
            if (e.kind == edge_kind::pad && e.side != pad_side) {
                messages.push_back(r.net + ": pad link " + std::to_string(i) + " does not reach its pad on " +
                                   (pad_side == layer_side::top ? "top" : "the underside"));
                ++problems;
            }
            for (const int v : {e.a, e.b})
                if (valid_node(g, v) && through[v] >= 0 && !uses[through[v]]) {
                    messages.push_back(r.net + ": cable at node " + std::to_string(v) + " does not go through its hole or pin");
                    ++problems;
                }
        }
    }
    return problems;
}

// Connectors in use link faces as a tree: a face takes every net from one parent.
int check_connector_tree(const routing_graph& g, const std::vector<net_route>& routes, std::vector<std::string>& messages)
{
    std::set<std::pair<int, std::pair<int, int>>> links;  // connector, then its two faces
    int faces = 0;
    for (const net_route& r : routes)
        for (const int i : r.edges) {
            if (i < 0 || i >= static_cast<int>(g.edges.size()) || g.edges[i].kind != edge_kind::pogo) continue;
            const auto [a, b] = std::minmax(g.nodes[g.edges[i].a].face, g.nodes[g.edges[i].b].face);
            if (a == b) continue;
            links.insert({g.edges[i].group, {a, b}});
            faces = std::max(faces, b + 1);
        }
    disjoint_sets sets(faces);
    int problems = 0;
    for (const auto& [connector, ends] : links) {
        if (sets.find(ends.first) == sets.find(ends.second)) {
            messages.push_back("connector " + std::to_string(connector) + " closes a loop between faces " +
                               std::to_string(ends.first) + " and " + std::to_string(ends.second));
            ++problems;
        }
        sets.unite(ends.first, ends.second);
    }
    return problems;
}

bool on_face(const edge& e) { return e.kind == edge_kind::run || e.kind == edge_kind::pad; }

// Cables on one side of a face neither cross nor touch, whatever their nets.
int check_room(const routing_graph& g, const std::vector<net_route>& routes, double cable, std::vector<std::string>& messages)
{
    struct run {
        const net_route* route;
        int edge;
    };
    std::vector<run> runs;
    for (const net_route& r : routes)
        for (const int i : r.edges)
            if (i >= 0 && i < static_cast<int>(g.edges.size()) && on_face(g.edges[i]) &&
                g.nodes[g.edges[i].a].pos != g.nodes[g.edges[i].b].pos)
                runs.push_back({&r, i});
    int problems = 0;
    for (std::size_t x = 0; x < runs.size(); ++x)
        for (std::size_t y = x + 1; y < runs.size(); ++y) {
            const edge& e = g.edges[runs[x].edge];
            const edge& f = g.edges[runs[y].edge];
            if (e.side != f.side || g.nodes[e.a].face != g.nodes[f.a].face) continue;
            if (!cables_clash(g.nodes[e.a].pos, g.nodes[e.b].pos, g.nodes[f.a].pos, g.nodes[f.b].pos, cable)) continue;
            messages.push_back(runs[x].route->net + " edge " + std::to_string(runs[x].edge) + " and " +
                               runs[y].route->net + " edge " + std::to_string(runs[y].edge) + " lie in the same place");
            ++problems;
        }
    return problems;
}

}  // namespace

verification verify(const routing_graph& g, const std::vector<terminal_set>& terminals,
                    const std::vector<net_route>& routes, double close_tol, const params& p)
{
    verification out;
    const int n = static_cast<int>(g.nodes.size());
    disjoint_sets sets(n);
    std::vector<char> used(n, 0);

    for (const terminal_set& t : terminals)
        for (const int v : t.nodes)
            if (valid_node(g, v)) used[v] = 1;
            else out.messages.push_back(t.net + ": terminal node " + std::to_string(v) + " does not exist");

    if (routes.size() != terminals.size())
        out.messages.push_back(std::to_string(routes.size()) + " routes for " +
                               std::to_string(terminals.size()) + " nets");

    for (const net_route& r : routes)
        for (const int i : r.edges) {
            if (i < 0 || i >= static_cast<int>(g.edges.size()) || !valid_node(g, g.edges[i].a) ||
                !valid_node(g, g.edges[i].b)) {
                out.messages.push_back(r.net + ": edge " + std::to_string(i) + " does not exist");
                continue;
            }
            const edge& e = g.edges[i];
            used[e.a] = 1;
            used[e.b] = 1;
            if (e.kind == edge_kind::pogo) {
                const double gap = (g.nodes[e.a].folded - g.nodes[e.b].folded).norm();
                if (gap > close_tol) {
                    out.messages.push_back(r.net + ": pogo edge " + std::to_string(i) + " open, ends " +
                                           std::to_string(gap) + " mm apart when folded");
                    continue;
                }
            }
            sets.unite(e.a, e.b);
        }

    // nodes of one resource touch, whichever net uses them
    std::map<int, int> first_of_resource;
    for (int v = 0; v < n; ++v) {
        if (!used[v]) continue;
        const auto [it, inserted] = first_of_resource.try_emplace(g.nodes[v].resource, v);
        if (!inserted) sets.unite(it->second, v);
    }

    std::map<int, std::vector<int>> nets_at_root;  // net indices with a terminal in each component
    std::map<int, int> example_node;
    for (int i = 0; i < static_cast<int>(terminals.size()); ++i) {
        const terminal_set& t = terminals[i];
        net_check check;
        check.net = t.net;
        check.terminals = static_cast<int>(t.nodes.size());
        const int root = !t.nodes.empty() && valid_node(g, t.nodes.front()) ? sets.find(t.nodes.front()) : -1;
        for (const int v : t.nodes) {
            if (!valid_node(g, v)) continue;
            const int rv = sets.find(v);
            if (rv == root) ++check.reached;
            else out.messages.push_back(t.net + ": terminal node " + std::to_string(v) + " not reached");
            auto& nets = nets_at_root[rv];
            if (nets.empty() || nets.back() != i) nets.push_back(i);
            example_node.try_emplace(rv, v);
        }
        check.connected = check.reached == check.terminals;
        out.nets.push_back(check);
    }

    std::set<std::pair<int, int>> reported;
    for (const auto& [root, nets] : nets_at_root)
        for (std::size_t a = 0; a < nets.size(); ++a)
            for (std::size_t b = a + 1; b < nets.size(); ++b) {
                if (!reported.insert({nets[a], nets[b]}).second) continue;
                const int v = example_node[root];
                out.shorts.push_back(terminals[nets[a]].net + "-" + terminals[nets[b]].net +
                                     " short at node " + std::to_string(v) + " (resource " +
                                     std::to_string(g.nodes[v].resource) + ")");
            }

    const int cable_problems = check_cables(g, terminals, routes, p, out.messages) +
                               check_room(g, routes, p.cableDiameter, out.messages) +
                               check_connector_tree(g, routes, out.messages);
    out.ok = out.shorts.empty() && cable_problems == 0;
    for (const net_check& c : out.nets) out.ok = out.ok && c.connected;
    return out;
}

}  // namespace chitri
