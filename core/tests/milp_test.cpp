#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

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

TEST(CliqueCover, CoversEveryEdgeWithCliques)
{
    // a 4-clique {0,1,2,3}, a triangle {3,4,5} and a lone edge 6-7
    const std::vector<std::pair<int, int>> edges{{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3},
                                                 {3, 4}, {3, 5}, {4, 5}, {6, 7}};
    const auto cliques = chitri::clique_cover(8, edges);
    std::set<std::pair<int, int>> edge_set(edges.begin(), edges.end());
    std::set<std::pair<int, int>> covered;
    for (const auto& c : cliques) {
        ASSERT_GE(c.size(), 2u);
        for (std::size_t i = 0; i < c.size(); ++i)
            for (std::size_t j = i + 1; j < c.size(); ++j) {
                const std::pair<int, int> e{std::min(c[i], c[j]), std::max(c[i], c[j])};
                EXPECT_TRUE(edge_set.count(e)) << e.first << "-" << e.second << " is not an edge";
                covered.insert(e);
            }
    }
    EXPECT_EQ(covered, edge_set);
    EXPECT_EQ(cliques.size(), 3u);
}

TEST(CliqueCover, NoEdgesNoCliques)
{
    EXPECT_TRUE(chitri::clique_cover(3, {}).empty());
}

}  // namespace
