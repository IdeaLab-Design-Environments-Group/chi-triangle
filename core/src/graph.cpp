#include "chitri/graph.hpp"

#include <cmath>

namespace chitri {

double edge_cost(const edge& e, const params& p)
{
    const double s = std::sin(2 * e.field_angle);
    double cost = e.length * (1 + p.wField * s * s);
    if (e.kind == edge_kind::hinge) cost += p.wHinge;
    if (e.kind == edge_kind::pogo) cost += p.wPogo;
    if (e.kind == edge_kind::through) cost += p.wThrough;
    return cost;
}

}  // namespace chitri
