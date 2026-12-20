#ifndef CHITRI_SPACE_HPP
#define CHITRI_SPACE_HPP

#include <array>
#include <vector>

#include "chitri/graph.hpp"
#include "chitri/net.hpp"

// Room a cable takes up. Cables of two nets may cross, one over the other, but may not lie along
// the same strip of a face, and cuts across the inside may not touch.
namespace chitri {

using space_key = std::array<int, 6>;

// Cables whose centrelines come closer than this many widths lie on one another.
inline constexpr double touch_fraction = 0.8;

// Pin pitches next to a pogo pin where cables of two nets may run close: they converge there on
// neighbouring pins of one housing.
inline constexpr double pin_fan_pitches = 1.0;

// Strips of one cable width a straight cable on a face lies along, each with its direction. The
// first free_a and last free_b mm are left out (one cable width unless given): cables fan out of
// neighbouring pads and holes there, and converge on neighbouring connector pins.
std::vector<space_key> face_space(int face, layer_side side, const vec2& a, const vec2& b, double cable,
                                  double free_a = -1, double free_b = -1);

// Cells of one cable width a cut across the inside passes, ends left out the same way.
std::vector<space_key> inside_space(const vec3& a, const vec3& b, double cable);

// Length of a, ends left out, lying within most of a cable width of b while running within 30 deg
// of it. 0 for cables that cross.
double parallel_overlap(const vec2& a0, const vec2& a1, const vec2& b0, const vec2& b1, double cable);

// Smallest distance between two cuts' centrelines, each end's first cable width left out.
double inside_gap(const vec3& a0, const vec3& a1, const vec3& b0, const vec3& b1, double cable);

}  // namespace chitri

#endif  // CHITRI_SPACE_HPP
