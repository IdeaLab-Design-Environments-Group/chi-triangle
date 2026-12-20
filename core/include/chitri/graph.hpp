#ifndef CHITRI_GRAPH_HPP
#define CHITRI_GRAPH_HPP

#include <string>
#include <vector>

#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Routing graph over holes, hinge slots, pads and pogo ends.
namespace chitri {

enum class node_kind { hole, hinge_slot, led_pad, battery_pad, pogo_end };
enum class layer_side { none, top, bottom };

struct node {
    node_kind kind{node_kind::hole};
    int face{};
    layer_side side{layer_side::none};
    vec2 pos{vec2::Zero()};     // flat coordinates on its face
    vec3 folded{vec3::Zero()};  // the same point in the folded pose
    int resource{};             // capacity group: at most one net may use any node of a resource
    int source_id{-1};          // index into the exported holes, hingeSlots or pogoPairs, else -1
};

enum class edge_kind { run, through, hinge, pogo, pad, inside };

struct edge {
    int a{};
    int b{};
    edge_kind kind{edge_kind::run};
    layer_side side{layer_side::none};  // runs and pad links only
    double length{};                     // cable length, 0 for throughs and hinge crossings
    double field_angle{};                // angle to the nearest field direction, runs only
    int group{-1};                       // pogo edges: the connector housing they belong to
};

struct routing_graph {
    std::vector<node> nodes;
    std::vector<edge> edges;
    int resource_count{};
    std::vector<std::vector<int>> edge_space;  // per edge, the space ids its cable takes up; may be empty
    int space_count{};
};

struct terminal_set {
    std::string net;
    std::vector<int> nodes;
};

// length * (1 + wField sin^2(2 theta)) on a face, length alone across the inside, plus wHinge per hinge crossing, wPogo per pogo edge and
// wThrough per pass through a hole. The router adds wConnector on opening a housing.
double edge_cost(const edge& e, const params& p);

// Cables a terminal pad can take, or -1 for no limit (not a pad).
int cable_limit(const node& n, const params& p);

// Per node, the edge that locks a cable there, or -1: a hole's through edge, a pogo end's pogo
// edge. A cable reaching such a node along any other edge must take that edge.
std::vector<int> through_edges(const routing_graph& g);

}  // namespace chitri

#endif  // CHITRI_GRAPH_HPP
