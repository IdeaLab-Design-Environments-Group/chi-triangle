#ifndef CHITRI_POGO_HPP
#define CHITRI_POGO_HPP

#include <vector>

#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Magnetic pogo connectors across seams: a male housing of pins on one flap, a female housing
// of pads on the other, closing only in the folded pose.
namespace chitri {

struct pogo_pair {
    int seam{};
    int connector{};
    int index{};              // pin position in its connector, along male_dir
    int pin_face{};
    vec2 pin{vec2::Zero()};   // flat, on pin_face
    int pad_face{};
    vec2 pad{vec2::Zero()};   // flat, on pad_face, where the pin axis meets that face when folded
    vec3 meet{vec3::Zero()};  // pin tip on pad, folded
    double axis_angle{};      // closing motion off the pin axis
};

struct pogo_connector {
    int seam{};
    int pins{};
    int pin_face{};  // male housing
    int pad_face{};  // female housing
    vec2 male_centre{vec2::Zero()};
    vec2 male_dir{vec2::UnitX()};  // unit, along the pin row
    vec2 female_centre{vec2::Zero()};
    vec2 female_dir{vec2::UnitX()};
    double length{};
    std::vector<int> pairs;  // into pogo_set::pairs, in pin order
};

struct pogo_set {
    std::vector<pogo_connector> connectors;
    std::vector<pogo_pair> pairs;
};

double pogo_housing_length(int pins, const params& p);

// Seams are tiled with housings of params::pogoPins pins. Fold order: flap ids fold in
// increasing order, so a seam closes when its later flap swings onto the earlier one. Both
// orientations are tried; a connector is dropped if any pin is off-axis by more than
// params::pogoMaxAxisAngle or misses the other tile, since the housing is rigid, or if either
// housing comes within params::pogoConnectorGap of one already placed.
pogo_set pogo_candidates(const tet_net& net, const params& p);

// Whether q, on the given face, lies within margin of either housing of c.
bool pogo_covers(const pogo_connector& c, int face, const vec2& q, double margin, const params& p);

// Whether any housing of a overlaps a housing of b on the same face.
bool pogo_overlap(const pogo_connector& a, const pogo_connector& b, const params& p);

// Whether any housing of a overlaps a housing of b on the same face.
bool pogo_overlap(const pogo_connector& a, const pogo_connector& b, const params& p);

// Unit normal of the face's top side in the folded pose.
vec3 folded_normal(const face& f);

}  // namespace chitri

#endif  // CHITRI_POGO_HPP
