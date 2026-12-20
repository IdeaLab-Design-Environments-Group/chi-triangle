#include "chitri/router.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace chitri {

namespace {

struct arc {
    int to{};
    int edge{};
};

using adjacency = std::vector<std::vector<arc>>;

void check_graph(const routing_graph& g, const std::vector<terminal_set>& terminals)
{
    const int n = static_cast<int>(g.nodes.size());
    for (const node& v : g.nodes)
        if (v.resource < 0 || v.resource >= g.resource_count)
            throw std::invalid_argument{"node resource out of range"};
    for (const edge& e : g.edges)
        if (e.a < 0 || e.a >= n || e.b < 0 || e.b >= n)
            throw std::invalid_argument{"edge endpoint out of range"};
    for (const terminal_set& t : terminals)
        for (const int v : t.nodes)
            if (v < 0 || v >= n) throw std::invalid_argument{"terminal out of range in net " + t.net};
}

adjacency build_adjacency(const routing_graph& g)
{
    adjacency adj(g.nodes.size());
    for (int i = 0; i < static_cast<int>(g.edges.size()); ++i) {
        const edge& e = g.edges[i];
        adj[e.a].push_back({e.b, i});
        if (e.b != e.a) adj[e.b].push_back({e.a, i});
    }
    return adj;
}

struct congestion {
    std::vector<int> occupancy;  // nets using each resource
    std::vector<double> history;
    double present_factor{};
};

// One net's tree: Dijkstra from the whole tree to the nearest unreached terminal, repeated.
std::vector<int> route_tree(const routing_graph& g, const adjacency& adj, const std::vector<double>& base,
                            const congestion& c, const std::vector<int>& terminals)
{
    const int n = static_cast<int>(g.nodes.size());
    std::vector<int> edges;
    if (terminals.empty()) return edges;

    std::vector<char> in_tree(n, 0);
    std::vector<char> is_terminal(n, 0);
    for (const int t : terminals) is_terminal[t] = 1;
    in_tree[terminals.front()] = 1;
    int unreached = 0;
    for (int v = 0; v < n; ++v)
        if (is_terminal[v] && !in_tree[v]) ++unreached;

    constexpr double inf = std::numeric_limits<double>::infinity();
    using item = std::pair<double, int>;
    while (unreached > 0) {
        std::vector<double> dist(n, inf);
        std::vector<int> via(n, -1);
        std::priority_queue<item, std::vector<item>, std::greater<>> queue;
        for (int v = 0; v < n; ++v)
            if (in_tree[v]) {
                dist[v] = 0;
                queue.push({0, v});
            }

        int found = -1;
        while (!queue.empty()) {
            const auto [d, v] = queue.top();
            queue.pop();
            if (d > dist[v]) continue;
            if (is_terminal[v] && !in_tree[v]) {
                found = v;
                break;
            }
            for (const arc& a : adj[v]) {
                const int r = g.nodes[a.to].resource;
                const double cost = (base[a.edge] + c.history[r]) *
                                    (1 + c.present_factor * c.occupancy[r]);
                if (d + cost < dist[a.to]) {
                    dist[a.to] = d + cost;
                    via[a.to] = a.edge;
                    queue.push({dist[a.to], a.to});
                }
            }
        }
        // the rest are unreachable from this tree
        if (found < 0) break;

        for (int v = found; !in_tree[v];) {
            in_tree[v] = 1;
            const edge& e = g.edges[via[v]];
            edges.push_back(via[v]);
            v = e.a == v ? e.b : e.a;
        }
        unreached = 0;
        for (int v = 0; v < n; ++v)
            if (is_terminal[v] && !in_tree[v]) ++unreached;
    }
    return edges;
}

std::vector<int> resources_used(const routing_graph& g, const std::vector<int>& edges,
                                const std::vector<int>& terminals)
{
    std::vector<int> out;
    for (const int t : terminals) out.push_back(g.nodes[t].resource);
    for (const int i : edges) {
        out.push_back(g.nodes[g.edges[i].a].resource);
        out.push_back(g.nodes[g.edges[i].b].resource);
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

}  // namespace

route_result route_nets(const routing_graph& g, const std::vector<terminal_set>& terminals,
                        const params& p)
{
    check_graph(g, terminals);
    const adjacency adj = build_adjacency(g);
    std::vector<double> base(g.edges.size());
    for (std::size_t i = 0; i < g.edges.size(); ++i) base[i] = edge_cost(g.edges[i], p);

    route_result result;
    for (const terminal_set& t : terminals) result.nets.push_back({t.net, {}});

    congestion c;
    c.occupancy.assign(g.resource_count, 0);
    c.history.assign(g.resource_count, 0.0);
    c.present_factor = p.presentFactorStart;
    std::vector<std::vector<int>> used(terminals.size());

    for (int it = 1; it <= std::max(1, p.maxIterations); ++it) {
        result.iterations = it;
        for (std::size_t i = 0; i < terminals.size(); ++i) {
            for (const int r : used[i]) --c.occupancy[r];
            result.nets[i].edges = route_tree(g, adj, base, c, terminals[i].nodes);
            used[i] = resources_used(g, result.nets[i].edges, terminals[i].nodes);
            for (const int r : used[i]) ++c.occupancy[r];
        }

        bool shared = false;
        for (int r = 0; r < g.resource_count; ++r)
            if (c.occupancy[r] > 1) {
                shared = true;
                c.history[r] += p.historyIncrement;
            }
        if (!shared) {
            result.converged = true;
            break;
        }
        c.present_factor *= p.presentFactorGrowth;
    }
    return result;
}

}  // namespace chitri
