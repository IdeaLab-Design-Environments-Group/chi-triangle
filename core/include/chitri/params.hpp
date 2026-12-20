#ifndef CHITRI_PARAMS_HPP
#define CHITRI_PARAMS_HPP

#include <array>

#include <nlohmann/json_fwd.hpp>

// Every tunable constant. Lengths in mm, angles in rad.
namespace chitri {

struct params {
    // shape
    double L{60.0};  // tetrahedron edge length

    // routing weights
    double wField{0.5};   // misalignment penalty factor on run length
    double wHinge{30.0};  // mm-equivalent cost per hinge crossing
    double wPogo{20.0};   // mm-equivalent cost per pogo edge
    double wThrough{8.0};  // mm-equivalent cost per pass through a hole
    double wConnector{40.0};  // mm-equivalent cost per connector housing put to use
    double wInside{20.0};     // mm-equivalent cost per cable cut across the inside
    double wHole{8.0};        // mm-equivalent cost per hole a cable goes through
    double wLen{1.0};         // cost per mm of cable
    double wCross{5.0};       // mm-equivalent cost per crossing of two nets' cables on one side

    // homotopy router
    int homotopyK{5};         // corridors per solder pair when seeding hole slots
    int holeSlots{3};         // hole slots along each corner's bisector
    int cableCandidates{3};   // candidate cables per solder pair
    int maxCableHoles{6};
    int cableNeighbours{4};   // pogo ends each solder point is paired with, nearest first
    double milpTimeLimit{60.0};  // s, per solve
    double milpGap{0.05};        // relative optimality gap accepted

    // magnetic pogo connectors; housing sizes are placeholders until a datasheet is chosen
    std::array<int, 6> pogoPins{2, 2, 2, 2, 2, 2};  // pins per connector on each joint (seams, then hinges), 2 to 5
    double pogoPitch{2.54};                // set from the pin header footprint when the board is built
    double pogoHousingEnd{4.0};            // pin row end to housing end, holds the magnet
    double pogoHousingWidth{5.0};
    double pogoMagnetDiameter{3.0};
    double pogoConnectorGap{1.0};          // min space between housings on one seam
    int pogoCandidatesPerJoint{3};         // candidate housings swept along each joint
    double pogoCornerInset{6.0};           // keep housings this far from seam ends
    double pogoMaxAxisAngle{0.261799};     // 15 deg: max closing-motion angle off the pin axis
    double pogoPadSetback{3.0};            // pad row distance from its seam, on the pad tile
    double pogoStandoff{2.5};              // male housing face to pad tile surface

    // field and lanes
    int subdivisions{4};            // midpoint subdivision rounds per face for the field mesh
    double hingeAlignWeight{1.0};   // soft alignment weight for faces touching a hinge
    double maxRun{60.0};            // longest straight cable run between two anchors
    double holeEdgeClearance{1.5};  // min distance from hole centre to tile edge

    // cable: hole size and lane spacing follow from it
    int cableAwg{22};               // only 22 is accepted
    double cableDiameter{1.57};     // UL1007 22 AWG 7/30, Southwire nominal OD
    double holeClearance{0.2};      // hole diameter over cable diameter
    double holeWeb{1.3};            // material left between neighbouring holes

    double hole_diameter() const;
    double wire_pitch() const;      // lane spacing, and the shortest cable run between two holes

    // parts
    double ledInset{0.55};          // LED sits this fraction of the way from centroid to a corner
    int ledPadCables{2};            // cables soldered to one LED pad: in and out
    int batteryPadCables{3};        // cables soldered to one battery holder pad

    // PathFinder
    int maxIterations{60};
    double presentFactorStart{0.5};
    double presentFactorGrowth{1.6};
    double historyIncrement{1.0};
};

void to_json(nlohmann::json& j, const params& p);
void from_json(const nlohmann::json& j, params& p);  // missing keys keep defaults

}  // namespace chitri

#endif  // CHITRI_PARAMS_HPP
