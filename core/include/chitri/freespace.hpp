#ifndef CHITRI_FREESPACE_HPP
#define CHITRI_FREESPACE_HPP

#include <array>
#include <vector>

#include "chitri/net.hpp"

// Where a cable's centre line may lie on one side of a tile, and its triangulation.
namespace chitri {

using polygon = std::vector<vec2>;  // simple ring, either orientation, not closed

struct region {
    std::vector<polygon> outer;  // CCW rings
    std::vector<polygon> holes;  // CW rings, each inside one outer
};

// The tile inset by margin, minus every obstacle grown by margin (mitered corners).
region free_region(const polygon& tile, const std::vector<polygon>& obstacles, double margin);

double area(const region& r);

// Inside an outer ring and outside every hole; the boundary counts as inside.
bool contains(const region& r, const vec2& p);

// Whether the whole segment lies in r.
bool segment_inside(const region& r, const vec2& a, const vec2& b);

// A reflex corner of the free space: a taut path can bend only here.
struct corner {
    vec2 pos{vec2::Zero()};
    vec2 bisector{vec2::UnitX()};  // unit, pointing into the free space
};

std::vector<corner> free_corners(const region& r);

struct triangulation {
    std::vector<vec2> vertices;
    std::vector<std::array<int, 3>> triangles;   // CCW
    std::vector<std::array<int, 3>> neighbours;  // across edge (i, i+1); -1 on the region boundary
};

triangulation triangulate(const region& r);

// A triangle containing p (boundary included), or -1.
int locate(const triangulation& t, const vec2& p);

}  // namespace chitri

#endif  // CHITRI_FREESPACE_HPP
