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
    std::vector<int> space_users;  // nets whose cables take up each space id
    std::vector<double> space_history;
};

const std::vector<int>& spaces_of(const routing_graph& g, int edge)
{
    static const std::vector<int> none;
    return edge < static_cast<int>(g.edge_space.size()) ? g.edge_space[edge] : none;
}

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

// One net's tree: Dijkstra from the tree's pads to the nearest unreached terminal, repeated.
// A cable splits only where it is soldered, so each new cable starts at a pad with room left and
// never reuses a hole, slot or pin the net already holds.
std::vector<int> route_tree(const routing_graph& g, const adjacency& adj, const edge_costs& costs,
                            const std::vector<int>& through, const congestion& c, const std::vector<int>& terminals,
                            const params& p)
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
    std::vector<char> own_resource(g.resource_count, 0);
    own_resource[g.nodes[terminals.front()].resource] = 1;
    std::vector<int> cables(n, 0);
    const auto has_room = [&](int v) {
        const int limit = cable_limit(g.nodes[v], p);
        return limit < 0 || cables[v] < limit;
    };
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
            if (in_tree[v] && is_terminal[v] && has_room(v)) {
                dist[state_space::id(v, arrival::free)] = 0;
                queue.push({0, state_space::id(v, arrival::free)});
            }

        // a cable passes each hole or pin once; only its lock edge joins a resource's two ends
        const auto on_path = [&](int st, int r) {
            for (; st >= 0; st = via_state[st])
                if (g.nodes[state_space::node(st)].resource == r) return true;
            return false;
        };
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
                if (in_tree[a.to] || own_resource[r]) continue;
                if (on_path(r == g.nodes[v].resource ? via_state[sv] : sv, r)) continue;
                const int grp = g.edges[a.edge].group;
                const bool opens = grp >= 0 && c.group_users[grp] == 0 && !tree_groups[grp];
                const double base = costs.base[a.edge] + (opens ? costs.open_group : 0);
                double space_history = 0;
                int space_users = 0;
                for (const int sp : spaces_of(g, a.edge)) {
                    space_history = std::max(space_history, c.space_history[sp]);
                    space_users = std::max(space_users, c.space_users[sp]);
                }
                const double cost = (base + c.history[r] + space_history) *
                                    (1 + c.present_factor * (c.occupancy[r] + space_users));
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

        int start = found;
        for (int st = found; via_edge[st] >= 0; st = via_state[st]) {
            start = via_state[st];
            in_tree[state_space::node(st)] = 1;
            own_resource[g.nodes[state_space::node(st)].resource] = 1;
            if (std::find(edges.begin(), edges.end(), via_edge[st]) == edges.end()) edges.push_back(via_edge[st]);
            if (const int grp = g.edges[via_edge[st]].group; grp >= 0) tree_groups[grp] = 1;
        }
        ++cables[state_space::node(start)];
        ++cables[state_space::node(found)];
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

std::vector<int> spaces_used(const routing_graph& g, const std::vector<int>& edges)
{
    std::vector<int> out;
    for (const int i : edges) {
        const auto& sp = spaces_of(g, i);
        out.insert(out.end(), sp.begin(), sp.end());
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
    c.space_users.assign(g.space_count, 0);
    c.space_history.assign(g.space_count, 0.0);
    std::vector<std::vector<int>> used(terminals.size());
    std::vector<std::vector<int>> spaces(terminals.size());
    std::vector<std::vector<int>> groups(terminals.size());

    for (int it = 1; it <= std::max(1, p.maxIterations); ++it) {
        result.iterations = it;
        for (std::size_t i = 0; i < terminals.size(); ++i) {
            for (const int r : used[i]) --c.occupancy[r];
            for (const int grp : groups[i]) --c.group_users[grp];
            for (const int sp : spaces[i]) --c.space_users[sp];
            result.nets[i].edges = route_tree(g, adj, costs, through, c, terminals[i].nodes, p);
            used[i] = resources_used(g, result.nets[i].edges, terminals[i].nodes);
            groups[i] = groups_used(g, result.nets[i].edges);
            for (const int r : used[i]) ++c.occupancy[r];
            for (const int grp : groups[i]) ++c.group_users[grp];
            spaces[i] = spaces_used(g, result.nets[i].edges);
            for (const int sp : spaces[i]) ++c.space_users[sp];
        }

        bool shared = false;
        for (int r = 0; r < g.resource_count; ++r)
            if (c.occupancy[r] > 1) {
                shared = true;
                c.history[r] += p.historyIncrement;
            }
        for (int sp = 0; sp < g.space_count; ++sp)
            if (c.space_users[sp] > 1) {
                shared = true;
                c.space_history[sp] += p.historyIncrement;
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
