#include "chitri/verify.hpp"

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

bool valid_node(const routing_graph& g, int v) { return v >= 0 && v < static_cast<int>(g.nodes.size()); }

// Running stitch: a wire reaching a hole along a run or pad link passes through it, and pads
// are reached on the top side. Returns how many problems were reported.
int check_stitches(const routing_graph& g, const std::vector<net_route>& routes, std::vector<std::string>& messages)
{
    const std::vector<int> through = through_edges(g);
    int problems = 0;
    for (const net_route& r : routes) {
        std::vector<char> uses(g.edges.size(), 0);
        for (const int i : r.edges)
            if (i >= 0 && i < static_cast<int>(g.edges.size())) uses[i] = 1;
        for (const int i : r.edges) {
            if (i < 0 || i >= static_cast<int>(g.edges.size())) continue;
            const edge& e = g.edges[i];
            if (e.kind == edge_kind::through) continue;
            if (e.kind == edge_kind::pad && e.side != layer_side::top) {
                messages.push_back(r.net + ": pad link " + std::to_string(i) + " does not reach its pad on top");
                ++problems;
            }
            for (const int v : {e.a, e.b})
                if (valid_node(g, v) && through[v] >= 0 && !uses[through[v]]) {
                    messages.push_back(r.net + ": wire at node " + std::to_string(v) +
                                       " does not pass through its hole");
                    ++problems;
                }
        }
    }
    return problems;
}

}  // namespace

verification verify(const routing_graph& g, const std::vector<terminal_set>& terminals,
                    const std::vector<net_route>& routes, double close_tol)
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

    const int stitch_problems = check_stitches(g, routes, out.messages);
    out.ok = out.shorts.empty() && stitch_problems == 0;
    for (const net_check& c : out.nets) out.ok = out.ok && c.connected;
    return out;
}

}  // namespace chitri
