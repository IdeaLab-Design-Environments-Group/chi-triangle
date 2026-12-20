#ifndef CHITRI_GRAPH_HPP
#define CHITRI_GRAPH_HPP

#include <string>
#include <vector>

#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Routing graph over holes, pads and pogo ends.
namespace chitri {

enum class node_kind { hole, led_pad, battery_pad, pogo_end };
enum class layer_side { none, top, bottom };

struct node {
    node_kind kind{node_kind::hole};
    int face{};
    layer_side side{layer_side::none};
    vec2 pos{vec2::Zero()};     // flat coordinates on its face
    vec3 folded{vec3::Zero()};  // the same point in the folded pose
    int resource{};             // capacity group: at most one net may use any node of a resource
    int source_id{-1};          // index into the exported holes or pogoPairs, else -1
};

enum class edge_kind { run, through, pogo, pad };

struct edge {
    int a{};
    int b{};
    edge_kind kind{edge_kind::run};
    layer_side side{layer_side::none};  // runs and pad links only
    double length{};                     // cable length, 0 for throughs and pogo edges
    int group{-1};                       // pogo edges: the connector housing they belong to
};

struct routing_graph {
    std::vector<node> nodes;
    std::vector<edge> edges;
    int resource_count{};
};

struct terminal_set {
    std::string net;
    std::vector<int> nodes;
};

struct net_route {
    std::string net;
    std::vector<int> edges;  // indices into routing_graph::edges, a tree spanning the net's terminals
};

struct route_result {
    std::vector<net_route> nets;  // same order as the terminal sets
    int iterations{};
    bool converged{};  // cable selection found a solution
};

// Cables a terminal pad can take, or -1 for no limit (not a pad).
int cable_limit(const node& n, const params& p);

// Per node, the edge that locks a cable there, or -1: a hole's through edge, a pogo end's pogo
// edge. A cable reaching such a node along any other edge must take that edge.
std::vector<int> through_edges(const routing_graph& g);

}  // namespace chitri

#endif  // CHITRI_GRAPH_HPP
