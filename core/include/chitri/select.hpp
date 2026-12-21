#ifndef CHITRI_SELECT_HPP
#define CHITRI_SELECT_HPP

#include <string>
#include <utility>
#include <vector>

#include "chitri/board.hpp"
#include "chitri/cables.hpp"
#include "chitri/milp.hpp"

// One MILP picks every net's cables and the pogo connectors together.
namespace chitri {

struct selection {
    std::vector<cable_candidate> cables;  // chosen
    std::vector<int> cable_net;           // net index per chosen cable
    std::vector<int> connectors;          // chosen housings
    std::vector<std::pair<int, int>> pogo_use;  // (pogo pair, net) contacts in use
    milp_status status{milp_status::error};
    double objective{};
    int candidates{};  // cable candidates offered to the MILP
};

// Per face and net, candidate cables between each solder point and its params::cableNeighbours
// nearest; then binaries for cables, housings and pin contacts, a single-commodity flow per net from its
// first terminal through cables and closed pogo contacts, pad and pin cable limits, and conflicts:
// two nets' cables sharing a strip or holes too close, any two cables sharing a hole, and a cable
// crossing a housing it does not end at. Cost wLen per mm, wHole per hole, wCross per crossing of two
// nets on one side, wConnector per housing, wPogo per contact.
selection select_cables(const board& b, const params& p);

// Rebuilds b's graph from the chosen cables (pads, pogo ends, holes with through edges, one edge per
// straight piece) and returns each net's route over it.
std::vector<net_route> apply_selection(board& b, const selection& s);

// A cable cannot be threaded through a pogo housing: per housing in use, holes under it and cable pieces
// passing within a cable radius of a pin or pad they do not end at.
std::vector<std::string> pogo_threading_errors(const board& b, const std::vector<net_route>& routes);

// A pad or leg is soldered, not drilled: holes a cable passes through that cut into one.
std::vector<std::string> pad_hole_errors(const board& b, const std::vector<net_route>& routes);

}  // namespace chitri

#endif  // CHITRI_SELECT_HPP
