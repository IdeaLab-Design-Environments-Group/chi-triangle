#include <gtest/gtest.h>

#include "chitri/overlap.hpp"

namespace {

using chitri::vec2;
constexpr double cable = 1.57;

TEST(SameStrip, CloseParallelCablesShareAStrip)
{
    EXPECT_TRUE(chitri::same_strip({0, 0}, {10, 0}, {0, 0.6}, {10, 0.6}, cable));
}

TEST(SameStrip, IsSymmetric)
{
    const vec2 a0{0, 0}, a1{10, 0}, b0{3, 0.5}, b1{12, 0.9};
    EXPECT_EQ(chitri::same_strip(a0, a1, b0, b1, cable), chitri::same_strip(b0, b1, a0, a1, cable));
}

TEST(SameStrip, ParallelCablesTwoWidthsApartAreFree)
{
    EXPECT_FALSE(chitri::same_strip({0, 0}, {10, 0}, {0, 2 * cable}, {10, 2 * cable}, cable));
}

TEST(SameStrip, CrossingCablesAreFree)
{
    EXPECT_FALSE(chitri::same_strip({0, 0}, {10, 0}, {5, -5}, {5, 5}, cable));
}

TEST(SameStrip, OverlapShorterThanOneWidthIsFree)
{
    // cables leaving one point in near directions only touch at their ends
    EXPECT_FALSE(chitri::same_strip({0, 0}, {10, 0}, {0, 0}, {-10, 0.3}, cable));
}

TEST(SameStrip, ParallelRunShorterThanOneWidthIsFree)
{
    EXPECT_FALSE(chitri::same_strip({0, 0}, {10, 0}, {4, 1.2}, {4.5, 1.2}, cable));
    EXPECT_TRUE(chitri::same_strip({0, 0}, {10, 0}, {3, 0.5}, {6, 0.5}, cable));
}

TEST(CablesClash, CrossingCables)
{
    EXPECT_TRUE(chitri::cables_clash({0, 0}, {10, 0}, {5, -5}, {5, 5}, cable));
}

TEST(CablesClash, CloserThanOneCable)
{
    EXPECT_TRUE(chitri::cables_clash({0, 0}, {10, 0}, {5, 1.4}, {5, 9}, cable));
    EXPECT_FALSE(chitri::cables_clash({0, 0}, {10, 0}, {5, 1.6}, {5, 9}, cable));
}

TEST(CablesClash, MeetingAtOnePadIsFree)
{
    EXPECT_FALSE(chitri::cables_clash({0, 0}, {10, 0}, {10, 0}, {10, 5}, cable));
}

TEST(CablesClash, LeavingOnePadSideBySide)
{
    EXPECT_TRUE(chitri::cables_clash({0, 0}, {10, 0}, {0, 0}, {10, 0.5}, cable));
}

}  // namespace
