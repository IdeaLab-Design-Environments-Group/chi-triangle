#include "chitri/graph.hpp"

#include <cmath>

namespace chitri {

double edge_cost(const edge& e, const params& p)
{
    const double s = e.kind == edge_kind::inside ? 0 : std::sin(2 * e.field_angle);
    double cost = e.length * (1 + p.wField * s * s);
    if (e.kind == edge_kind::hinge) cost += p.wHinge;
    if (e.kind == edge_kind::pogo) cost += p.wPogo;
    if (e.kind == edge_kind::through) cost += p.wThrough;
    if (e.kind == edge_kind::inside) cost += p.wInside;
    return cost;
}

int cable_limit(const node& n, const params& p)
{
    if (n.kind == node_kind::led_pad) return p.ledPadCables;
    // one cable fits through the tile to a pad soldered from underneath
    if (n.kind == node_kind::battery_pad) return n.side == layer_side::bottom ? 1 : p.batteryPadCables;
    return -1;
}

std::vector<int> through_edges(const routing_graph& g)
{
    std::vector<int> out(g.nodes.size(), -1);
    for (int i = 0; i < static_cast<int>(g.edges.size()); ++i)
        if (g.edges[i].kind == edge_kind::through) {
            out[g.edges[i].a] = i;
            out[g.edges[i].b] = i;
        } else if (g.edges[i].kind == edge_kind::pogo) {
            for (const int v : {g.edges[i].a, g.edges[i].b})
                if (g.nodes[v].kind == node_kind::pogo_end) out[v] = i;
        }
    return out;
}

}  // namespace chitri
