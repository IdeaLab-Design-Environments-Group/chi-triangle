#include "chitri/params.hpp"

#include <stdexcept>

#include <nlohmann/json.hpp>

namespace chitri {

namespace {

template <typename Json, typename Params, typename Visit>
void each_field(Json& j, Params& p, Visit visit)
{
    visit(j, "L", p.L);
    visit(j, "wField", p.wField);
    visit(j, "wHinge", p.wHinge);
    visit(j, "wPogo", p.wPogo);
    visit(j, "wThrough", p.wThrough);
    visit(j, "wConnector", p.wConnector);
    visit(j, "pogoPins", p.pogoPins);
    visit(j, "pogoPitch", p.pogoPitch);
    visit(j, "pogoHousingEnd", p.pogoHousingEnd);
    visit(j, "pogoHousingWidth", p.pogoHousingWidth);
    visit(j, "pogoMagnetDiameter", p.pogoMagnetDiameter);
    visit(j, "pogoConnectorGap", p.pogoConnectorGap);
    visit(j, "pogoCornerInset", p.pogoCornerInset);
    visit(j, "pogoMaxAxisAngle", p.pogoMaxAxisAngle);
    visit(j, "pogoPadSetback", p.pogoPadSetback);
    visit(j, "pogoStandoff", p.pogoStandoff);
    visit(j, "pogoReach", p.pogoReach);
    visit(j, "subdivisions", p.subdivisions);
    visit(j, "hingeAlignWeight", p.hingeAlignWeight);
    visit(j, "wirePitch", p.wirePitch);
    visit(j, "maxStitch", p.maxStitch);
    visit(j, "holeDiameter", p.holeDiameter);
    visit(j, "holeEdgeClearance", p.holeEdgeClearance);
    visit(j, "ledPadPitch", p.ledPadPitch);
    visit(j, "batteryPadPitch", p.batteryPadPitch);
    visit(j, "ledInset", p.ledInset);
    visit(j, "padReach", p.padReach);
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
}

void from_json(const nlohmann::json& j, params& p)
{
    each_field(j, p, [](const nlohmann::json& in, const char* key, auto& v) {
        if (in.contains(key)) in.at(key).get_to(v);
    });
    for (const int n : p.pogoPins)
        if (n < 2 || n > 5) throw std::invalid_argument("pogoPins must be 2 to 5 per seam");
}

}  // namespace chitri
