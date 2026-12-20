#include "chitri/params.hpp"

#include <stdexcept>

#include <nlohmann/json.hpp>

namespace chitri {

namespace {

constexpr int cable_awg = 22;

template <typename Json, typename Params, typename Visit>
void each_field(Json& j, Params& p, Visit visit)
{
    visit(j, "L", p.L);
    visit(j, "wField", p.wField);
    visit(j, "wHinge", p.wHinge);
    visit(j, "wPogo", p.wPogo);
    visit(j, "wThrough", p.wThrough);
    visit(j, "wConnector", p.wConnector);
    visit(j, "wInside", p.wInside);
    visit(j, "wHole", p.wHole);
    visit(j, "wLen", p.wLen);
    visit(j, "wCross", p.wCross);
    visit(j, "homotopyK", p.homotopyK);
    visit(j, "holeSlots", p.holeSlots);
    visit(j, "cableCandidates", p.cableCandidates);
    visit(j, "maxCableHoles", p.maxCableHoles);
    visit(j, "cableNeighbours", p.cableNeighbours);
    visit(j, "milpTimeLimit", p.milpTimeLimit);
    visit(j, "milpGap", p.milpGap);
    visit(j, "pogoPins", p.pogoPins);
    visit(j, "pogoPitch", p.pogoPitch);
    visit(j, "pogoHousingEnd", p.pogoHousingEnd);
    visit(j, "pogoHousingWidth", p.pogoHousingWidth);
    visit(j, "pogoMagnetDiameter", p.pogoMagnetDiameter);
    visit(j, "pogoConnectorGap", p.pogoConnectorGap);
    visit(j, "pogoCandidatesPerJoint", p.pogoCandidatesPerJoint);
    visit(j, "pogoCornerInset", p.pogoCornerInset);
    visit(j, "pogoMaxAxisAngle", p.pogoMaxAxisAngle);
    visit(j, "pogoPadSetback", p.pogoPadSetback);
    visit(j, "pogoStandoff", p.pogoStandoff);
    visit(j, "subdivisions", p.subdivisions);
    visit(j, "hingeAlignWeight", p.hingeAlignWeight);
    visit(j, "maxRun", p.maxRun);
    visit(j, "cableAwg", p.cableAwg);
    visit(j, "cableDiameter", p.cableDiameter);
    visit(j, "holeClearance", p.holeClearance);
    visit(j, "holeWeb", p.holeWeb);
    visit(j, "holeEdgeClearance", p.holeEdgeClearance);
    visit(j, "ledInset", p.ledInset);
    visit(j, "ledPadCables", p.ledPadCables);
    visit(j, "batteryPadCables", p.batteryPadCables);
    visit(j, "maxIterations", p.maxIterations);
    visit(j, "presentFactorStart", p.presentFactorStart);
    visit(j, "presentFactorGrowth", p.presentFactorGrowth);
    visit(j, "historyIncrement", p.historyIncrement);
}

}  // namespace

void to_json(nlohmann::json& j, const params& p)
{
    j = nlohmann::json::object();
    each_field(j, p, [](nlohmann::json& out, const char* key, const auto& v) { out[key] = v; });
    // derived, written for the viewer; never read back
    j["holeDiameter"] = p.hole_diameter();
    j["wirePitch"] = p.wire_pitch();
}

void from_json(const nlohmann::json& j, params& p)
{
    each_field(j, p, [](const nlohmann::json& in, const char* key, auto& v) {
        if (in.contains(key)) in.at(key).get_to(v);
    });
    for (const int n : p.pogoPins)
        if (n < 2 || n > 5) throw std::invalid_argument("pogoPins must be 2 to 5 per joint");
    if (p.cableAwg != cable_awg) throw std::invalid_argument("cableAwg must be 22");
}

double params::hole_diameter() const { return cableDiameter + holeClearance; }
double params::wire_pitch() const { return hole_diameter() + holeWeb; }

}  // namespace chitri
