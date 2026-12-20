#include <gtest/gtest.h>

#include <stdexcept>

#include "chitri/footprint.hpp"

namespace {

const std::string dir = chitri::default_footprint_dir();

TEST(Footprint, Led1206PadsAndCourtyard)
{
    const auto fp = chitri::load_footprint(dir, "LED_1206");
    ASSERT_EQ(fp.pads.size(), 2u);
    EXPECT_NEAR((fp.pad("1").pos - fp.pad("2").pos).norm(), 3.4, 1e-9);
    EXPECT_NEAR(fp.pad("1").size.x(), 1.4, 1e-9);
    EXPECT_NEAR(fp.pad("1").size.y(), 1.7, 1e-9);
    EXPECT_NEAR(fp.courtyard.x(), 5.2, 1e-9);
    EXPECT_NEAR(fp.courtyard.y(), 2.2, 1e-9);
}

TEST(Footprint, CoinCellHolderHasTabsAndCentrePad)
{
    const auto fp = chitri::load_footprint(dir, "Battery-Holder_Coin-Cell_CR2032_Linx_BAT-HLD-001");
    EXPECT_NEAR(fp.pad("1").pos.norm(), 11.45, 1e-9);  // + tab
    EXPECT_NEAR(fp.pad("2").pos.norm(), 0, 1e-9);      // - pad under the cell
    EXPECT_NEAR(fp.pad("2").size.x(), 17.8, 1e-9);
    EXPECT_TRUE(fp.pad("2").round);
    EXPECT_FALSE(fp.pad("1").round);
    EXPECT_GT(fp.courtyard.x(), 2 * 11.45);
}

TEST(Footprint, PinHeadersShareTheirPitch)
{
    const auto lib = chitri::load_parts_library(dir);
    EXPECT_NEAR(lib.connector_pitch, 2.54, 1e-9);
    for (int pins = 2; pins <= 5; ++pins) EXPECT_EQ(lib.connector(pins).pads.size(), static_cast<std::size_t>(pins));
    EXPECT_THROW((void)lib.connector(6), std::out_of_range);
}

TEST(Footprint, MissingFileOrPadThrows)
{
    EXPECT_THROW((void)chitri::load_footprint(dir, "No_Such_Part"), std::runtime_error);
    const auto fp = chitri::load_footprint(dir, "LED_1206");
    EXPECT_THROW((void)fp.pad("7"), std::out_of_range);
}

}  // namespace
