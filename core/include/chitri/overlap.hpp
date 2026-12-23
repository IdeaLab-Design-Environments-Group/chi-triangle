#ifndef CHITRI_OVERLAP_HPP
#define CHITRI_OVERLAP_HPP

#include "chitri/net.hpp"

// The one rule for when two cables are in each other's way, shared by the router and the verifier.
namespace chitri {

// Cables whose centrelines come closer than this many widths lie on one another.
inline constexpr double strip_touch_fraction = 0.8;

// Length of a, its first and last cable width left out, lying within strip_touch_fraction cable
// widths of b while running within 30 deg of it. 0 for cables that cross.
double strip_overlap(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable);

// Two straight cables on one side of a face share a strip: they overlap for more than one cable width.
bool same_strip(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable);

// Two straight cables on one side of a face touch: their centrelines come closer than one cable
// diameter. Cables that share an end, a pad, may meet there but not share a strip.
bool cables_clash(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable);

}  // namespace chitri

#endif  // CHITRI_OVERLAP_HPP
