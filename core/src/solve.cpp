#include "chitri/solve.hpp"

#include <algorithm>
#include <map>

namespace chitri {

namespace {

struct attempt {
    route_result routes;
    verification check;
};

attempt route_and_verify(const board& b, const params& p, const std::vector<char>& disabled)
{
    attempt a;
    a.routes = route_nets(b.graph, b.terminals, p, disabled);
    a.check = verify(b.graph, b.terminals, a.routes.nets, pogo_close_tol, p);
    return a;
}

// Pins used per connector housing.
std::map<int, int> pins_used(const routing_graph& g, const route_result& r)
{
    std::map<int, int> out;
    for (const auto& n : r.nets)
        for (const int e : n.edges)
            if (g.edges[e].group >= 0) ++out[g.edges[e].group];
    return out;
}

std::vector<int> seams_crossed(const board& b, const std::map<int, int>& load)
{
    std::vector<int> out;
    for (const auto& [grp, n] : load) out.push_back(b.connectors[grp].seam);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

}  // namespace

solution solve(const params& p)
{
    solution s;
    s.b = build_board(p);
    std::vector<char> disabled(s.b.graph.edges.size(), 0);
    attempt best = route_and_verify(s.b, p, disabled);

    // greedy: try to drop the least-loaded connector; keep the drop if it still verifies, crosses
    // the same seams and needs fewer housings
    std::vector<int> tried;
    while (best.check.ok) {
        const auto load = pins_used(s.b.graph, best.routes);
        int pick = -1;
        for (const auto& [grp, n] : load)
            if (std::find(tried.begin(), tried.end(), grp) == tried.end() && (pick < 0 || n < load.at(pick)))
                pick = grp;
        if (pick < 0) break;
        tried.push_back(pick);
        std::vector<char> trial = disabled;
        for (std::size_t i = 0; i < s.b.graph.edges.size(); ++i)
            if (s.b.graph.edges[i].group == pick) trial[i] = 1;
        attempt a = route_and_verify(s.b, p, trial);
        const auto after = pins_used(s.b.graph, a.routes);
        if (a.check.ok && after.size() < load.size() &&
            seams_crossed(s.b, after) == seams_crossed(s.b, load)) {
            disabled = std::move(trial);
            best = std::move(a);
        }
    }
    s.routes = std::move(best.routes);
    s.check = std::move(best.check);
    return s;
}

std::vector<int> connectors_used(const solution& s)
{
    std::vector<int> out;
    for (const auto& [grp, n] : pins_used(s.b.graph, s.routes)) out.push_back(grp);
    return out;
}

int count_edges(const solution& s, int net, edge_kind kind)
{
    int n = 0;
    for (const int e : s.routes.nets.at(net).edges) n += s.b.graph.edges[e].kind == kind ? 1 : 0;
    return n;
}

}  // namespace chitri
