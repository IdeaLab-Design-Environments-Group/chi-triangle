#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "chitri/space.hpp"

namespace {

using chitri::layer_side;
using chitri::vec2;
using chitri::vec3;

constexpr double cable = 1.57;

bool share(std::vector<chitri::space_key> a, std::vector<chitri::space_key> b)
{
    std::sort(a.begin(), a.end());
    std::sort(b.begin(), b.end());
    std::vector<chitri::space_key> both;
    std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(both));
    return !both.empty();
}

TEST(Space, ParallelCablesCloserThanAWidthShareSpace)
{
    const auto a = chitri::face_space(0, layer_side::top, {0, 0}, {20, 0}, cable);
    const auto b = chitri::face_space(0, layer_side::top, {3, 0.8}, {23, 1.2}, cable);
    EXPECT_TRUE(share(a, b));
}

TEST(Space, ParallelCablesOnNeighbouringLanesDoNotShare)
{
    const auto a = chitri::face_space(0, layer_side::top, {0, 0}, {20, 0}, cable);
    const auto b = chitri::face_space(0, layer_side::top, {0, 3.07}, {20, 3.07}, cable);
    EXPECT_FALSE(share(a, b));
}

// Whatever the grid alignment: touching cables always share; cables over two cell diagonals apart
// (about 4.1 mm at 22 AWG) never do.
TEST(Space, SharingHoldsAtAnyGridOffset)
{
    for (int i = 0; i < 40; ++i) {
        const vec2 o{0.137 * i, 0.071 * i};
        const double turn = 0.02 * i;
        const vec2 d{20 * std::cos(turn), 20 * std::sin(turn)};
        const vec2 n{-std::sin(turn), std::cos(turn)};
        const auto a = chitri::face_space(0, layer_side::top, o, o + d, cable);
        EXPECT_TRUE(share(a, chitri::face_space(0, layer_side::top, o + 1.2 * n, o + d + 1.2 * n, cable))) << i;
        EXPECT_FALSE(share(a, chitri::face_space(0, layer_side::top, o + 4.2 * n, o + d + 4.2 * n, cable))) << i;
    }
}

TEST(Space, CrossingCablesDoNotShare)
{
    const auto a = chitri::face_space(0, layer_side::top, {0, 0}, {20, 0}, cable);
    const auto b = chitri::face_space(0, layer_side::top, {10, -10}, {10, 10}, cable);
    EXPECT_FALSE(share(a, b));
}

TEST(Space, OtherSideOrFaceIsOtherSpace)
{
    const auto a = chitri::face_space(0, layer_side::top, {0, 0}, {20, 0}, cable);
    EXPECT_FALSE(share(a, chitri::face_space(0, layer_side::bottom, {0, 0}, {20, 0}, cable)));
    EXPECT_FALSE(share(a, chitri::face_space(1, layer_side::top, {0, 0}, {20, 0}, cable)));
}

TEST(Space, CablesLeavingNeighbouringEndsDoNotClaimTheEnds)
{
    // two cables fanning out of neighbouring holes one pitch apart
    const auto a = chitri::face_space(0, layer_side::top, {0, 0}, {0, 20}, cable);
    const auto b = chitri::face_space(0, layer_side::top, {3.07, 0}, {16, 16}, cable);
    EXPECT_FALSE(share(a, b));
}

TEST(Space, InsideCutsThatTouchShare)
{
    const auto a = chitri::inside_space({0, 0, 0}, {20, 0, 0}, cable);
    EXPECT_TRUE(share(a, chitri::inside_space({10, -10, 0.5}, {10, 10, 0.5}, cable)));
    EXPECT_FALSE(share(a, chitri::inside_space({10, -10, 4}, {10, 10, 4}, cable)));
}

TEST(Space, ParallelOverlapMeasuresOnlyNearParallelRuns)
{
    EXPECT_NEAR(chitri::parallel_overlap({0, 0}, {20, 0}, {0, 0.5}, {20, 0.5}, cable), 20 - 2 * cable, 0.5);
    EXPECT_NEAR(chitri::parallel_overlap({0, 0}, {20, 0}, {10, -10}, {10, 10}, cable), 0, 1e-12);
    EXPECT_NEAR(chitri::parallel_overlap({0, 0}, {20, 0}, {0, 3.4}, {20, 3.4}, cable), 0, 1e-12);
}

TEST(Space, InsideClearanceIsTheGapBetweenCuts)
{
    EXPECT_NEAR(chitri::inside_gap({0, 0, 0}, {20, 0, 0}, {10, -10, 3}, {10, 10, 3}, cable), 3, 1e-6);
}

}  // namespace

namespace {

// Cables converge on neighbouring pins of a connector: the stretch next to a pin claims no room.
TEST(Space, FreeEndClaimsNothingNearIt)
{
    const double cable = 1.57;
    const chitri::vec2 a(0, 0);
    const chitri::vec2 b(20, 0);
    const auto full = chitri::face_space(0, chitri::layer_side::bottom, a, b, cable);
    const auto freed = chitri::face_space(0, chitri::layer_side::bottom, a, b, cable, cable, 8.0);
    EXPECT_LT(freed.size(), full.size());
    // nothing claimed within 8 mm of b
    const auto near_b = chitri::face_space(0, chitri::layer_side::bottom, {13, 0}, b, cable);
    for (const auto& k : near_b) {
        if (k[2] * 0.92 * cable < 12.0 + 0.92 * cable) continue;  // cells the last claim and its neighbour may touch
        EXPECT_EQ(std::count(freed.begin(), freed.end(), k), 0) << k[2];
    }
    // a free stretch as long as the cable claims nothing at all
    EXPECT_TRUE(chitri::face_space(0, chitri::layer_side::bottom, a, b, cable, 10.0, 10.0).empty());
}

// A run between neighbouring holes is shorter than its two free ends, yet still lies somewhere.
TEST(FaceSpace, ShortRunAlongALongOneSharesItsRoom)
{
    const double cable = 1.57;
    const auto shared = [](std::vector<chitri::space_key> x, std::vector<chitri::space_key> y) {
        std::vector<chitri::space_key> both;
        std::set_intersection(x.begin(), x.end(), y.begin(), y.end(), std::back_inserter(both));
        return !both.empty();
    };
    const auto shortrun = chitri::face_space(0, chitri::layer_side::bottom, {63.07, 70.15}, {63.07, 67.08}, cable);
    const auto longrun = chitri::face_space(0, chitri::layer_side::bottom, {60.00, 79.36}, {63.07, 64.01}, cable);
    EXPECT_FALSE(shortrun.empty());
    EXPECT_TRUE(shared(shortrun, longrun));
}

}  // namespace
