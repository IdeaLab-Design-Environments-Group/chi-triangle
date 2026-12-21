#ifndef CHITRI_PARAMS_HPP
#define CHITRI_PARAMS_HPP

#include <array>

#include <nlohmann/json_fwd.hpp>

// Every tunable constant. Lengths in mm, angles in rad.
namespace chitri {

struct params {
    // shape
    double L{70.0};  // tetrahedron edge length, when no mesh is given; 70 fits 5-pin EDAC housings on every joint

    // routing weights
    double wPogo{20.0};       // mm-equivalent cost per pogo edge
    double wConnector{40.0};  // mm-equivalent cost per connector housing put to use
    double wHole{8.0};        // mm-equivalent cost per hole a cable goes through
    double wLen{1.0};         // cost per mm of cable
    double wCross{5.0};       // mm-equivalent cost per crossing of two nets' cables on one side

    // homotopy router
    int homotopyK{5};         // corridors per solder pair when seeding hole slots
    int holeSlots{3};         // hole slots along each corner's bisector
    int cableCandidates{3};   // candidate cables per solder pair, per graph
    int maxCableHoles{6};
    int cableNeighbours{4};   // pogo ends each solder point is paired with, nearest first
    double milpTimeLimit{120.0};  // s, per solve
    double milpGap{0.05};        // relative optimality gap accepted

    // magnetic pogo connectors: EDAC MPM (male) / MPF (female) VB0 series, from the part drawings
    std::array<int, 6> pogoPins{2, 2, 2, 2, 2, 2};  // pins per connector on each joint (seams, then hinges), 2 to 5; later joints take the last
    double pogoPitch{2.50};
    double pogoHousingEnd{8.2};            // pin row end to flange end: MPM length (pins - 1) * 2.5 + 16.4
    double pogoHousingWidth{7.9};          // MPM flange
    double pogoFemaleEnd{7.7};             // MPF length (pins - 1) * 2.5 + 15.4
    double pogoFemaleWidth{6.9};
    double pogoMagnetDiameter{4.05};
    double pogoMagnetOffset{4.25};         // pin row end to magnet centre
    double pogoMaleHeight{5.2};            // MPM seat to mating face
    double pogoConnectorGap{1.0};          // min space between housings on one seam
    int pogoCandidatesPerJoint{3};         // candidate housings swept along each joint
    double pogoCornerInset{6.0};           // keep housings this far from seam ends
    double pogoMaxAxisAngle{0.261799};     // 15 deg: max closing-motion angle off the pin axis
    double pogoPadSetback{3.0};            // min pad row distance from its seam, on the pad tile
    double pogoStandoff{4.6};              // MPF seat to mating face, where the MPM face rests

    // holes and cable runs
    double maxRun{60.0};            // longest straight cable run between two anchors
    double holeEdgeClearance{1.5};  // min distance from hole centre to tile edge

    // cable: hole size and wire pitch follow from it
    int cableAwg{22};               // only 22 is accepted
    double cableDiameter{1.57};     // UL1007 22 AWG 7/30, Southwire nominal OD
    double holeClearance{0.2};      // hole diameter over cable diameter
    double holeWeb{1.3};            // material left between neighbouring holes

    double hole_diameter() const;
    double wire_pitch() const;      // the shortest cable run between two holes

    // parts
    double ledInset{0.55};          // LED sits this fraction of the way from centroid to a corner
    int ledPadCables{2};            // cables soldered to one LED pad: in and out
    int batteryPadCables{3};        // cables soldered to one battery holder pad
};

void to_json(nlohmann::json& j, const params& p);
void from_json(const nlohmann::json& j, params& p);  // missing keys keep defaults

}  // namespace chitri

#endif  // CHITRI_PARAMS_HPP
