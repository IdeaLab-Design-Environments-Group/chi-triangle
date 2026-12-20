#ifndef CHITRI_ROUTER_HPP
#define CHITRI_ROUTER_HPP

#include <string>
#include <vector>

#include "chitri/graph.hpp"
#include "chitri/params.hpp"

// Negotiated congestion (PathFinder) over all nets at once.
namespace chitri {

struct net_route {
    std::string net;
    std::vector<int> edges;  // indices into routing_graph::edges, a tree spanning the net's terminals
};

struct route_result {
    std::vector<net_route> nets;  // same order as the terminal sets
    int iterations{};
    bool converged{};  // no resource used by two nets
};

// Each net grows as a tree, terminal by terminal. Node cost is (base + history) * present sharing;
// rip up and reroute until no resource is shared or params::maxIterations is hit. A pogo edge in a
// housing no net uses yet also pays params::wConnector. Edges marked in disabled are never used.
route_result route_nets(const routing_graph& g, const std::vector<terminal_set>& terminals,
                        const params& p, const std::vector<char>& disabled = {});

}  // namespace chitri

#endif  // CHITRI_ROUTER_HPP
