#ifndef CHITRI_VERIFY_HPP
#define CHITRI_VERIFY_HPP

#include <string>
#include <vector>

#include "chitri/graph.hpp"
#include "chitri/router.hpp"

// Connectivity check in the folded pose against the schematic.
namespace chitri {

struct net_check {
    std::string net;
    int terminals{};
    int reached{};  // terminals in the same component as the net's first terminal
    bool connected{};
};

struct verification {
    bool ok{};
    std::vector<net_check> nets;
    std::vector<std::string> shorts;  // one line per pair of nets that touch
    std::vector<std::string> messages;
};

// Union-find over used edges. A pogo edge conducts only if its ends meet within close_tol (mm)
// when folded. Nodes of one resource touch physically, so sharing one across nets is a short.
// A cable splits only at a terminal pad, and each pad takes at most its cable limit.
verification verify(const routing_graph& g, const std::vector<terminal_set>& terminals,
                    const std::vector<net_route>& routes, double close_tol, const params& p = params{});

}  // namespace chitri

#endif  // CHITRI_VERIFY_HPP
