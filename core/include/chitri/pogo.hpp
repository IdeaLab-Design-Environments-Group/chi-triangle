#ifndef CHITRI_POGO_HPP
#define CHITRI_POGO_HPP

#include <vector>

#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Pogo pin/pad pairs that close across seams in the folded pose.
namespace chitri {

struct pogo_pair {
    int seam{};
    int pin_face{};
    vec2 pin{vec2::Zero()};  // flat, on pin_face, set back from the seam by params::pogoPinSetback
    int pad_face{};
    vec2 pad{vec2::Zero()};  // flat, on pad_face, where the pin axis meets that face when folded
    vec3 meet{vec3::Zero()};  // pin tip on pad, folded
    double axis_angle{};      // closing motion off the pin axis
};

// Fold order: flap ids fold in increasing order, so a seam closes when its later flap swings
// onto the earlier one. Both pin orientations are tried; ones off-axis by more than
// params::pogoMaxAxisAngle, or whose pad misses the tile, are dropped.
std::vector<pogo_pair> pogo_candidates(const tet_net& net, const params& p);

// Unit normal of the face's top side in the folded pose.
vec3 folded_normal(const face& f);

}  // namespace chitri

#endif  // CHITRI_POGO_HPP
