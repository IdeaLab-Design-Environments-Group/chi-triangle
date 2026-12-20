#ifndef CHITRI_THREADING_HPP
#define CHITRI_THREADING_HPP

#include <string>
#include <vector>

#include "chitri/graph.hpp"
#include "chitri/router.hpp"

// Hand-threading instructions for a routed net, on any routing graph.
namespace chitri {

enum class thread_action {
    solder,  // fix the cable end at a pad
    lay,     // lay the cable along a face to the next node
    pass,    // pull the cable through a hole to the other side
    end      // cable stops at a node that is not a pad
};

struct thread_step {
    thread_action action{thread_action::lay};
    int node{-1};                       // the node the step reaches
    int edge{-1};                       // the edge it follows, -1 for solder and end
    layer_side side{layer_side::none};  // lay steps: the side the cable lies on
    double length{};
};

// A cable runs between solder points: pads, and the two ends of each pogo contact. Pogo pins join
// cables electrically; no cable passes through one.
struct cable_plan {
    std::vector<thread_step> steps;  // begins with solder, ends with solder or end
    double length{};
};

struct net_plan {
    std::string net;
    std::vector<cable_plan> cables;  // in threading order
};

// Splits the routed tree into cables between solder points (the net's terminals), in the order a
// person threads them: the first starts at the net's first terminal, and each later one starts at
// a pad an earlier cable already reached.
net_plan plan_threading(const routing_graph& g, const terminal_set& terminals, const net_route& route);

const char* action_name(thread_action a);

}  // namespace chitri

#endif  // CHITRI_THREADING_HPP
