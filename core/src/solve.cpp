#include "chitri/solve.hpp"

#include "chitri/select.hpp"

#include <algorithm>
#include <map>
#include <utility>

namespace chitri {

namespace {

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

solution solve(const params& p) { return solve(p, make_tet_net(p.L)); }

solution solve(const params& p, net n)
{
    solution s;
    s.b = build_board(p, std::move(n));
    const selection sel = select_cables(s.b, s.b.params);
    s.routes.nets = apply_selection(s.b, sel);
    s.routes.converged = sel.status == milp_status::optimal || sel.status == milp_status::feasible;
    s.routes.iterations = 1;
    s.check = verify(s.b.graph, s.b.terminals, s.routes.nets, pogo_close_tol, s.b.params);
    if (!s.routes.converged) s.check.messages.push_back("cable selection found no solution");
    std::vector<std::string> placement = pogo_threading_errors(s.b, s.routes.nets);
    const std::vector<std::string> on_pads = pad_hole_errors(s.b, s.routes.nets);
    placement.insert(placement.end(), on_pads.begin(), on_pads.end());
    s.check.messages.insert(s.check.messages.end(), placement.begin(), placement.end());
    s.check.ok = s.check.ok && s.routes.converged && placement.empty();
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
