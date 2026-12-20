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

// Search state per node: how the cable arrived. A straight run can only bend where the cable is
// locked, so one that runs into a hole goes through it, and one that came through does not turn back.
enum class arrival { free, must_pass, passed };

struct state_space {
    const std::vector<int>& through;
    static constexpr int per_node = 3;
    static int id(int v, arrival a) { return per_node * v + static_cast<int>(a); }
    static int node(int state) { return state / per_node; }
    static arrival how(int state) { return static_cast<arrival>(state % per_node); }
    arrival entering(int to, int edge) const
    {
        if (through[to] < 0) return arrival::free;
        return through[to] == edge ? arrival::passed : arrival::must_pass;
    }
    bool allowed(int v, arrival a, int edge) const
    {
        if (a == arrival::must_pass) return edge == through[v];
        if (a == arrival::passed) return edge != through[v];
        return true;
    }
};

// One net's tree: Dijkstra from the whole tree to the nearest unreached terminal, repeated.
// Every hole node already in the tree has its through edge, so new paths may leave it freely.
std::vector<int> route_tree(const routing_graph& g, const adjacency& adj, const edge_costs& costs,
                            const std::vector<int>& through, const congestion& c, const std::vector<int>& terminals)
{
    std::vector<char> tree_groups(c.group_users.size(), 0);
    const int n = static_cast<int>(g.nodes.size());
    std::vector<int> edges;
    if (terminals.empty()) return edges;
    const state_space states{through};
    constexpr int k = state_space::per_node;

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
        std::vector<double> dist(k * n, inf);
        std::vector<int> via_edge(k * n, -1);
        std::vector<int> via_state(k * n, -1);
        std::priority_queue<item, std::vector<item>, std::greater<>> queue;
        for (int v = 0; v < n; ++v)
            if (in_tree[v]) {
                dist[state_space::id(v, arrival::free)] = 0;
                queue.push({0, state_space::id(v, arrival::free)});
            }

        int found = -1;
        while (!queue.empty()) {
            const auto [d, sv] = queue.top();
            queue.pop();
            if (d > dist[sv]) continue;
            const int v = state_space::node(sv);
            const arrival how = state_space::how(sv);
            if (is_terminal[v] && !in_tree[v] && how != arrival::must_pass) {
                found = sv;
                break;
            }
            for (const arc& a : adj[v]) {
                if (!states.allowed(v, how, a.edge) || costs.disabled[a.edge]) continue;
                const int r = g.nodes[a.to].resource;
                const int grp = g.edges[a.edge].group;
                const bool opens = grp >= 0 && c.group_users[grp] == 0 && !tree_groups[grp];
                const double base = costs.base[a.edge] + (opens ? costs.open_group : 0);
                const double cost = (base + c.history[r]) * (1 + c.present_factor * c.occupancy[r]);
                const int st = state_space::id(a.to, states.entering(a.to, a.edge));
                if (d + cost < dist[st]) {
                    dist[st] = d + cost;
                    via_edge[st] = a.edge;
                    via_state[st] = sv;
                    queue.push({dist[st], st});
                }
            }
        }
        // the rest are unreachable from this tree
        if (found < 0) break;

        for (int st = found; via_edge[st] >= 0; st = via_state[st]) {
            in_tree[state_space::node(st)] = 1;
            if (std::find(edges.begin(), edges.end(), via_edge[st]) == edges.end()) edges.push_back(via_edge[st]);
            if (const int grp = g.edges[via_edge[st]].group; grp >= 0) tree_groups[grp] = 1;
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
    const std::vector<int> through = through_edges(g);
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
            result.nets[i].edges = route_tree(g, adj, costs, through, c, terminals[i].nodes);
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
