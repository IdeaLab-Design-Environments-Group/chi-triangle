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
    std::vector<int> group_users;  // nets using each connector housing
};

struct edge_costs {
    std::vector<double> base;
    std::vector<char> disabled;
    double open_group{};  // extra cost of a pogo edge in a housing nobody uses yet
};

// One net's tree: Dijkstra from the whole tree to the nearest unreached terminal, repeated.
std::vector<int> route_tree(const routing_graph& g, const adjacency& adj, const edge_costs& costs,
                            const congestion& c, const std::vector<int>& terminals)
{
    std::vector<char> tree_groups(c.group_users.size(), 0);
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
        std::vector<int> via_edge(n, -1);
        std::vector<int> via_node(n, -1);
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
                if (costs.disabled[a.edge]) continue;
                const int r = g.nodes[a.to].resource;
                const int grp = g.edges[a.edge].group;
                const bool opens = grp >= 0 && c.group_users[grp] == 0 && !tree_groups[grp];
                const double base = costs.base[a.edge] + (opens ? costs.open_group : 0);
                const double cost = (base + c.history[r]) * (1 + c.present_factor * c.occupancy[r]);
                if (d + cost < dist[a.to]) {
                    dist[a.to] = d + cost;
                    via_edge[a.to] = a.edge;
                    via_node[a.to] = v;
                    queue.push({dist[a.to], a.to});
                }
            }
        }
        // the rest are unreachable from this tree
        if (found < 0) break;

        for (int v = found; via_edge[v] >= 0; v = via_node[v]) {
            in_tree[v] = 1;
            edges.push_back(via_edge[v]);
            if (const int grp = g.edges[via_edge[v]].group; grp >= 0) tree_groups[grp] = 1;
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

std::vector<int> groups_used(const routing_graph& g, const std::vector<int>& edges)
{
    std::vector<int> out;
    for (const int i : edges)
        if (g.edges[i].group >= 0) out.push_back(g.edges[i].group);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

route_result route_nets(const routing_graph& g, const std::vector<terminal_set>& terminals,
                        const params& p, const std::vector<char>& disabled)
{
    check_graph(g, terminals);
    const adjacency adj = build_adjacency(g);
    edge_costs costs;
    costs.base.resize(g.edges.size());
    for (std::size_t i = 0; i < g.edges.size(); ++i) costs.base[i] = edge_cost(g.edges[i], p);
    costs.disabled = disabled;
    costs.disabled.resize(g.edges.size(), 0);
    costs.open_group = p.wConnector;
    int group_count = 0;
    for (const edge& e : g.edges) group_count = std::max(group_count, e.group + 1);

    route_result result;
    for (const terminal_set& t : terminals) result.nets.push_back({t.net, {}});

    congestion c;
    c.occupancy.assign(g.resource_count, 0);
    c.history.assign(g.resource_count, 0.0);
    c.present_factor = p.presentFactorStart;
    c.group_users.assign(group_count, 0);
    std::vector<std::vector<int>> used(terminals.size());
    std::vector<std::vector<int>> groups(terminals.size());

    for (int it = 1; it <= std::max(1, p.maxIterations); ++it) {
        result.iterations = it;
        for (std::size_t i = 0; i < terminals.size(); ++i) {
            for (const int r : used[i]) --c.occupancy[r];
            for (const int grp : groups[i]) --c.group_users[grp];
            result.nets[i].edges = route_tree(g, adj, costs, c, terminals[i].nodes);
            used[i] = resources_used(g, result.nets[i].edges, terminals[i].nodes);
            groups[i] = groups_used(g, result.nets[i].edges);
            for (const int r : used[i]) ++c.occupancy[r];
            for (const int grp : groups[i]) ++c.group_users[grp];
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
