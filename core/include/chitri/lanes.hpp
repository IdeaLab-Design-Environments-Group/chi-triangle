#ifndef CHITRI_LANES_HPP
#define CHITRI_LANES_HPP

#include <string>
#include <vector>

#include "chitri/field.hpp"
#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Lanes: integer isolines of the integrated cross field, spaced params::wire_pitch().
namespace chitri {

struct lane {
    int face{};
    int family{};  // 0 follows the field's u direction, 1 its v direction
    int value{};
    std::vector<vec2> points;
};

enum class lane_method { integrated, lattice_fallback };

struct face_lanes {
    int face{};
    lane_method method{lane_method::integrated};
    std::vector<lane> lanes;
    std::vector<vec2> holes;            // lane crossings, clear of the tile edge
    std::vector<vec2> hinge_ends;       // where lanes meet a hinge side
    std::vector<int> hinge_end_sides;   // side of the face each hinge end lies on
    std::string note;                   // why the fallback was taken, if it was
};

// Seamless integration of the face's field; falls back to build_lattice if that fails or
// gives far too few crossings.
face_lanes build_lanes(const face& f, const face_field& field, const params& p);

// Square lattice at params::wire_pitch() aligned to the face's mean field direction.
face_lanes build_lattice(const face& f, const face_field& field, const params& p);

// Distance from p to the nearest side of the face.
double distance_to_edge(const face& f, const vec2& p);

}  // namespace chitri

#endif  // CHITRI_LANES_HPP
