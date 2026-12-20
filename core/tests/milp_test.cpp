#include <gtest/gtest.h>

#include "chitri/milp.hpp"

namespace {

using chitri::milp_status;

TEST(Milp, KnapsackPicksTheBestItems)
{
    chitri::milp_model m;
    const int a = m.add_var(-10, 0, 1, true);
    const int b = m.add_var(-7, 0, 1, true);
    const int c = m.add_var(-4, 0, 1, true);
    EXPECT_EQ(a, 0);
    EXPECT_EQ(c, 2);
    m.add_row({{a, 5}, {b, 4}, {c, 3}}, -1e30, 8);
    const auto r = chitri::solve_milp(m, 10);
    ASSERT_EQ(r.status, milp_status::optimal);
    EXPECT_NEAR(r.objective, -14, 1e-6);
    ASSERT_EQ(r.values.size(), 3u);
    EXPECT_NEAR(r.values[a], 1, 1e-6);
    EXPECT_NEAR(r.values[b], 0, 1e-6);
    EXPECT_NEAR(r.values[c], 1, 1e-6);
}

TEST(Milp, ContradictoryBoundsAreInfeasible)
{
    chitri::milp_model m;
    const int x = m.add_var(1, 0, 1, false);
    m.add_row({{x, 1}}, 2, 1e30);
    EXPECT_EQ(chitri::solve_milp(m, 10).status, milp_status::infeasible);
}

TEST(Milp, ContinuousLp)
{
    chitri::milp_model m;
    const int x = m.add_var(1, 0, 1e30, false);
    const int y = m.add_var(1, 0, 1e30, false);
    m.add_row({{x, 1}, {y, 1}}, 1, 1e30);
    const auto r = chitri::solve_milp(m, 10);
    ASSERT_EQ(r.status, milp_status::optimal);
    EXPECT_NEAR(r.objective, 1, 1e-6);
    EXPECT_NEAR(r.values[x] + r.values[y], 1, 1e-6);
}

TEST(Milp, IntegralityRoundsUp)
{
    chitri::milp_model m;
    const int x = m.add_var(1, 0, 3, true);
    m.add_row({{x, 2}}, 3, 1e30);
    const auto r = chitri::solve_milp(m, 10);
    ASSERT_EQ(r.status, milp_status::optimal);
    EXPECT_NEAR(r.values[x], 2, 1e-6);
    EXPECT_NEAR(r.objective, 2, 1e-6);
}

}  // namespace
