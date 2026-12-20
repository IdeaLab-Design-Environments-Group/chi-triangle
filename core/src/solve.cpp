#include "chitri/solve.hpp"

namespace chitri {

solution solve(const params& p)
{
    solution s;
    s.b = build_board(p);
    s.routes = route_nets(s.b.graph, s.b.terminals, p);
    s.check = verify(s.b.graph, s.b.terminals, s.routes.nets, pogo_close_tol);
    return s;
}

int count_edges(const solution& s, int net, edge_kind kind)
{
    int n = 0;
    for (const int e : s.routes.nets.at(net).edges) n += s.b.graph.edges[e].kind == kind ? 1 : 0;
    return n;
}

}  // namespace chitri
