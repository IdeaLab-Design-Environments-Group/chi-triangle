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

}  // namespace

solution solve(const params& p)
{
    solution s;
    s.b = build_board(p);
    std::vector<char> disabled(s.b.graph.edges.size(), 0);
    attempt best = route_and_verify(s.b, p, disabled);

    const auto load_of = [&](const attempt& a) { return pins_used(s.b.graph, a.routes); };
    // Route with these housings switched off too; keep it if it verifies on fewer housings.
    const auto try_without = [&](const std::vector<int>& groups, bool allow_same) {
        std::vector<char> trial = disabled;
        for (std::size_t i = 0; i < s.b.graph.edges.size(); ++i)
            if (std::find(groups.begin(), groups.end(), s.b.graph.edges[i].group) != groups.end()) trial[i] = 1;
        attempt a = route_and_verify(s.b, p, trial);
        const std::size_t before = load_of(best).size();
        const std::size_t after = load_of(a).size();
        if (!a.check.ok || after > before || (after == before && !allow_same)) return false;
        disabled = std::move(trial);
        best = std::move(a);
        return true;
    };
    const auto housings_at = [&](int joint) {
        std::vector<int> out;
        for (int c = 0; c < static_cast<int>(s.b.connectors.size()); ++c)
            if (s.b.connectors[c].seam == joint) out.push_back(c);
        return out;
    };
    const int joints = static_cast<int>(net_joints(s.b.net).size());

    // one housing per joint: keep the most-loaded one and route again without the rest
    for (int j = 0; j < joints && best.check.ok; ++j) {
        const auto load = load_of(best);
        int keep = -1;
        for (const int c : housings_at(j))
            if (load.count(c) && (keep < 0 || load.at(c) > load.at(keep))) keep = c;
        std::vector<int> rest;
        for (const int c : housings_at(j))
            if (c != keep) rest.push_back(c);
        if (keep >= 0 && !rest.empty()) try_without(rest, true);
    }

    // then drop the least-loaded housings while it still verifies on fewer
    std::vector<int> tried;
    while (best.check.ok) {
        const auto load = load_of(best);
        int pick = -1;
        for (const auto& [grp, n] : load)
            if (std::find(tried.begin(), tried.end(), grp) == tried.end() && (pick < 0 || n < load.at(pick)))
                pick = grp;
        if (pick < 0) break;
        tried.push_back(pick);
        try_without({pick}, false);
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
