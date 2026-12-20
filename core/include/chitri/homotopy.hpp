#ifndef CHITRI_HOMOTOPY_HPP
#define CHITRI_HOMOTOPY_HPP

#include <vector>

#include "chitri/freespace.hpp"

// Homotopy classes of paths through a triangulated region, as triangle corridors.
namespace chitri {

// Up to k distinct simple triangle sequences from locate(a) to locate(b), shortest first. Consecutive
// triangles share an edge. Dual edge weight is the distance between consecutive portal midpoints, with a and b
// at the ends. Empty if either point lies outside the triangulation.
std::vector<std::vector<int>> corridors(const triangulation& t, const vec2& a, const vec2& b, int k);

}  // namespace chitri

#endif  // CHITRI_HOMOTOPY_HPP
