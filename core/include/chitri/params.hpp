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
    double wField{2.0};   // misalignment penalty factor on run length
    double wHinge{5.0};   // mm-equivalent cost per hinge crossing
    double wPogo{20.0};   // mm-equivalent cost per pogo edge
    double wThrough{8.0};  // mm-equivalent cost per pass through a hole
    double wConnector{10.0};  // mm-equivalent cost per connector housing put to use

    // magnetic pogo connectors; housing sizes are placeholders until a datasheet is chosen
    std::array<int, 3> pogoPins{2, 2, 2};  // pins per connector on each seam, 2 to 5
    double pogoPitch{2.54};
    double pogoHousingEnd{4.0};            // pin row end to housing end, holds the magnet
    double pogoHousingWidth{5.0};
    double pogoMagnetDiameter{3.0};
    double pogoConnectorGap{1.0};          // min space between housings on one seam
    double pogoCornerInset{6.0};           // keep housings this far from seam ends
    double pogoMaxAxisAngle{0.261799};     // 15 deg: max closing-motion angle off the pin axis
    double pogoPadSetback{3.0};            // pad row distance from its seam, on the pad tile
    double pogoStandoff{2.5};              // male housing face to pad tile surface
    double pogoReach{5.0};                 // max distance from a pogo end to a hole it links to

    // field and lanes
    int subdivisions{4};            // midpoint subdivision rounds per face for the field mesh
    double hingeAlignWeight{1.0};   // soft alignment weight for faces touching a hinge
    double wirePitch{2.5};          // lane spacing, and the shortest cable run between two holes
    double maxStitch{9.0};          // longest straight cable run between two holes
    double holeDiameter{1.0};
    double holeEdgeClearance{1.5};  // min distance from hole centre to tile edge

    // parts
    double ledPadPitch{2.5};        // anode to cathode
    double batteryPadPitch{10.0};
    double ledInset{0.5};           // LED sits this fraction of the way from centroid to a corner
    double padReach{3.0};           // max distance from a component pad to a hole it links to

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
