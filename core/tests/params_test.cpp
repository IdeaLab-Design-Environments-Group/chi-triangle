#include <gtest/gtest.h>

#include <stdexcept>

#include <nlohmann/json.hpp>

#include "chitri/params.hpp"

namespace {

// UL1007 22 AWG 7/30 hookup wire, Southwire nominal OD 1.57 mm.
TEST(Cable, Is22AwgHookupWire)
{
    const chitri::params p;
    EXPECT_EQ(p.cableAwg, 22);
    EXPECT_NEAR(p.cableDiameter, 1.57, 1e-12);
}

TEST(Cable, HoleAndWireSpacingFollowTheCable)
{
    chitri::params p;
    EXPECT_NEAR(p.hole_diameter(), p.cableDiameter + p.holeClearance, 1e-12);
    EXPECT_NEAR(p.wire_pitch(), p.hole_diameter() + p.holeWeb, 1e-12);
    const double pitch = p.wire_pitch();
    p.cableDiameter = 1.0;
    EXPECT_LT(p.wire_pitch(), pitch);
}

TEST(Cable, ExportCarriesDerivedSizes)
{
    const chitri::params p;
    const nlohmann::json j = p;
    EXPECT_EQ(j.at("cableAwg"), 22);
    EXPECT_NEAR(j.at("cableDiameter").get<double>(), 1.57, 1e-12);
    EXPECT_NEAR(j.at("holeDiameter").get<double>(), p.hole_diameter(), 1e-12);
    EXPECT_NEAR(j.at("wirePitch").get<double>(), p.wire_pitch(), 1e-12);
}

TEST(Cable, OtherGaugesAreRejected)
{
    EXPECT_NO_THROW((nlohmann::json{{"cableAwg", 22}}.get<chitri::params>()));
    for (const int awg : {20, 24, 26})
        EXPECT_THROW((nlohmann::json{{"cableAwg", awg}}.get<chitri::params>()), std::invalid_argument) << awg;
}

// Older params files still load: keys no longer read are ignored.
TEST(Params, UnknownKeysAreIgnored)
{
    const auto p = nlohmann::json{{"L", 70.0}, {"wField", 2.0}, {"maxIterations", 5}}.get<chitri::params>();
    EXPECT_NEAR(p.L, 70.0, 1e-12);
    const nlohmann::json j = p;
    EXPECT_FALSE(j.contains("wField"));
    EXPECT_FALSE(j.contains("maxIterations"));
}

}  // namespace
