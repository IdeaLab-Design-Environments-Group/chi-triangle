#ifndef CHITRI_FUNNEL_HPP
#define CHITRI_FUNNEL_HPP

#include <vector>

#include "chitri/freespace.hpp"

namespace chitri {

// Shortest path from a to b within the corridor's triangles, endpoints included; interior points are
// triangulation vertices. a must lie in the first triangle and b in the last.
std::vector<vec2> funnel(const triangulation& t, const std::vector<int>& corridor, const vec2& a, const vec2& b);

}  // namespace chitri

#endif  // CHITRI_FUNNEL_HPP
