#ifndef CHITRI_POGO_HPP
#define CHITRI_POGO_HPP

#include <utility>
#include <vector>

#include "chitri/net.hpp"
#include "chitri/params.hpp"

// Magnetic pogo connectors across every joint between two faces, closing only in the folded pose. The female housing
// lies on one tile next to the seam. The male housing sits on a riser on the other tile, its face
// parallel to the female one when folded, so pins press straight down onto their pads.
namespace chitri {

// Where two faces meet: the seams, then the hinges.
struct joint {
    int face_a{};
    int side_a{};
    int face_b{};
    int side_b{};
    bool hinge{};
};

std::vector<joint> net_joints(const net& net);

// Connector section across one joint. A sharp joint moves the pads in until the male housing clears the pin
// tile; an obtuse one lifts the female housing on a spacer until the male one sits on its own tile.
struct joint_geometry {
    double dihedral{};     // inside angle between the two tiles when folded
    double riser_angle{};  // pin tile to male housing face
    double standoff{};  // pad tile to mating face: MPF height plus any spacer
    double pad_setback{};
    double pin_setback{};
};

joint_geometry pogo_geometry(double dihedral, const params& p);

// Inside angle between the joint's two tiles in the folded pose.
double dihedral_angle(const net& net, const joint& j);

struct pogo_pair {
    int seam{};               // joint index into net_joints
    int connector{};
    int index{};              // pin position in its connector, along male_dir
    int pin_face{};
    vec2 pin{vec2::Zero()};   // flat, on pin_face: foot of the riser under the pin
    int pad_face{};
    vec2 pad{vec2::Zero()};   // flat, on pad_face, the joint's pad_setback from the seam
    vec3 meet{vec3::Zero()};  // pin tip on pad, folded
    vec3 base{vec3::Zero()};  // pin root on the male housing face, folded; standoff above the pad
    double riser{};           // pin root height above pin_face, on its inner side
    double axis_angle{};      // closing motion off the pin axis
};

struct pogo_connector {
    int seam{};  // joint index into net_joints
    int pins{};
    int pin_face{};  // male housing
    int pad_face{};  // female housing
    vec2 male_centre{vec2::Zero()};
    vec2 male_dir{vec2::UnitX()};  // unit, along the pin row
    vec2 female_centre{vec2::Zero()};
    vec2 female_dir{vec2::UnitX()};
    double length{};         // male housing
    double female_length{};
    double standoff{};
    std::vector<int> pairs;  // into pogo_set::pairs, in pin order
};

struct pogo_set {
    std::vector<pogo_connector> connectors;
    std::vector<pogo_pair> pairs;
};

double pogo_housing_length(int pins, const params& p);
double pogo_female_length(int pins, const params& p);

// Up to params::pogoCandidatesPerJoint housings of params::pogoPins pins per joint, every pin inside a
// closing interval, spaced by housing length plus params::pogoConnectorGap. A joint closes in the last fold
// of net::fold_order on the tree path between its faces. Pins run along the pad tile's normal.
pogo_set pogo_candidates(const net& net, const params& p);

// Intervals of t in [0, 1] along joint side_a where a pin closes within params::pogoMaxAxisAngle of its axis.
std::vector<std::pair<double, double>> closing_intervals(const net& net, const joint& j, const params& p);

// Whether q, on the given face, lies within margin of either housing of c.
bool pogo_covers(const pogo_connector& c, int face, const vec2& q, double margin, const params& p);

// Whether any housing of a overlaps a housing of b on the same face.
bool pogo_overlap(const pogo_connector& a, const pogo_connector& b, const params& p);

// Unit normal of the face's top side in the folded pose.
vec3 folded_normal(const face& f);

}  // namespace chitri

#endif  // CHITRI_POGO_HPP
