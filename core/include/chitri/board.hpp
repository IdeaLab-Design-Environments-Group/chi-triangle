#ifndef CHITRI_BOARD_HPP
#define CHITRI_BOARD_HPP

#include <string>
#include <vector>

#include "chitri/field.hpp"
#include "chitri/footprint.hpp"
#include "chitri/graph.hpp"
#include "chitri/lanes.hpp"
#include "chitri/net.hpp"
#include "chitri/params.hpp"
#include "chitri/pogo.hpp"

// Everything between the params and the router: net, field, lanes, parts and the routing graph.
namespace chitri {

inline const std::string pwr_net{"PWR"};
inline const std::string gnd_net{"GND"};

struct part_pad {
    std::string net;
    vec2 pos{vec2::Zero()};
    vec2 size{vec2::Zero()};  // along the part axis, across it
    bool round{};
};

enum class part_kind { led, battery };

struct part {
    std::string id;
    part_kind kind{part_kind::led};
    int face{};
    vec2 pos{vec2::Zero()};
    std::string footprint;
    vec2 axis{vec2::UnitX()};   // footprint x direction on the face
    vec2 body{vec2::Zero()};    // courtyard size along and across the axis
    std::vector<part_pad> pads;
    std::vector<int> pad_nodes;  // graph node per pad
};

struct hole_site {
    int face{};
    vec2 pos{vec2::Zero()};
    int top_node{};
    int bottom_node{};
};

// A wire crosses a hinge on one side of the tulle; both sides share the slot.
struct hinge_slot {
    int flap{};
    vec2 pos{vec2::Zero()};
    int centre_top{};
    int flap_top{};
    int centre_bottom{};
    int flap_bottom{};
};

struct board {
    chitri::params params;  // as given, with pogoPitch taken from the pin header footprint
    tet_net net;
    std::vector<face_field> fields;
    std::vector<face_lanes> lanes;
    std::vector<pogo_connector> connectors;
    std::vector<pogo_pair> pogos;
    std::vector<int> pogo_pin_nodes;
    std::vector<int> pogo_pad_nodes;
    std::vector<part> parts;
    std::vector<hole_site> holes;
    std::vector<hinge_slot> slots;
    routing_graph graph;
    std::vector<terminal_set> terminals;  // PWR then GND, battery pad first in each
};

// Three LEDs per face at params::ledInset towards each corner, battery at the centre face's centroid,
// each sized and padded from its footprint.
std::vector<part> place_parts(const tet_net& net, const std::vector<face_field>& fields, const params& p,
                              const parts_library& lib);

// Steps 1 to 5: net, pogo candidates, field, lanes and holes, routing graph.
board build_board(const params& p);

}  // namespace chitri

#endif  // CHITRI_BOARD_HPP
