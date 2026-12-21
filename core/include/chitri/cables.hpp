#ifndef CHITRI_CABLES_HPP
#define CHITRI_CABLES_HPP

#include <vector>

#include "chitri/board.hpp"
#include "chitri/freespace.hpp"
#include "chitri/graph.hpp"

// Candidate cables on one face: straight one-side segments joined at holes.
namespace chitri {

struct face_sides {
    int face{};
    polygon tile;
    region top;     // tile and part bodies grown by the cable margin
    region bottom;  // tile only; candidate housings are handled as conflicts
    triangulation top_tri;
    std::vector<corner> top_corners;
    std::vector<polygon> pads;  // part pads and legs: soldered, never drilled
};

// Margin a cable's centre keeps off tile edges and part bodies.
double cable_margin(const params& p);

// Part bodies on a face as polygons, in face coordinates.
std::vector<polygon> part_obstacles(const board& b, int face);

// The same face with every candidate housing (pogo.hpp) cut from the underside, for cables that must
// pass no housing whichever are chosen.
face_sides clear_of_housings(const board& b, face_sides fs);

// Part pad outlines on a face, in face coordinates.
std::vector<polygon> pad_outlines(const board& b, int face);

// Whether q lies outside every pad on the face by at least clearance.
bool clear_of_pads(const board& b, int face, const vec2& q, double clearance);

face_sides face_free_space(const board& b, int face);

// A cable end: a pad or pogo end, reached on its side.
struct solder_point {
    int node{};  // board graph node
    vec2 pos{vec2::Zero()};
    layer_side side{layer_side::top};
};

struct cable_segment {
    vec2 a{vec2::Zero()};
    vec2 b{vec2::Zero()};
    layer_side side{layer_side::top};
};

struct cable_candidate {
    int face{};
    int from{};  // board graph nodes of its two solder points
    int to{};
    std::vector<vec2> holes;              // in order from `from`
    std::vector<cable_segment> segments;  // holes.size() + 1 of them
    double length{};
};

// Hole slots on the bisector of each top corner the taut paths between these points bend at
// (corridors and funnel over the top triangulation), slot k at hole radius + holeWeb + k wire pitches,
// k < holeSlots, kept only where a hole fits: inside both sides' free space and holeEdgeClearance off the tile edge.
std::vector<vec2> hole_slots(const face_sides& fs, const std::vector<solder_point>& points, const params& p);

// Directed graph of straight one-side cable pieces between solder points and hole slots. A cable
// enters a slot on one side and leaves on the other; a solder point only starts or ends a cable.
// Straight pieces may carry one or two pass-through holes where the side must change without a bend.
struct cable_graph {
    struct arc {
        int to{};
        double length{};
        std::vector<vec2> pass_holes;  // pass-through holes along the piece, in order
        layer_side side{layer_side::top};  // side the piece starts on
    };
    std::vector<vec2> pos;          // per node
    std::vector<layer_side> side;   // side a cable is on when it leaves this node (out) or arrives (in)
    std::vector<char> is_hole;      // slot nodes (a bend there is a hole)
    std::vector<std::vector<arc>> out;
    std::vector<int> start_of;      // per solder point: node a cable starts from
    std::vector<int> end_of;        // per solder point: node a cable ends at
    std::vector<int> solder_node;   // per solder point: board graph node
};

// One hole slot per pogo end on the face, just outside its housing towards the face centre (every other
// pin a wire pitch further), so a cable reaches the pin's tail from underneath past no other pin.
std::vector<vec2> pin_approach_slots(const face_sides& fs, const board& b, const params& p);

cable_graph build_cable_graph(const face_sides& fs, const std::vector<vec2>& slots,
                              const std::vector<solder_point>& points, const params& p);

// Up to params::cableCandidates cheapest cables from solder point a to b (indices into the points
// the graph was built from), cost wLen per mm plus wHole per hole, at most params::maxCableHoles holes.
std::vector<cable_candidate> cable_candidates(const cable_graph& g, int face, int a, int b, const params& p);

}  // namespace chitri

#endif  // CHITRI_CABLES_HPP
