#ifndef CHITRI_SOLVE_HPP
#define CHITRI_SOLVE_HPP

#include "chitri/board.hpp"
#include "chitri/router.hpp"
#include "chitri/verify.hpp"

#include <vector>

// Steps 1 to 7 in one call.
namespace chitri {

// Pogo ends must meet this close in the folded pose to conduct.
constexpr double pogo_close_tol = 1e-6;

struct solution {
    board b;
    route_result routes;
    verification check;
};

// Routes, then drops connectors one at a time (fewest pins used first) and re-routes, keeping
// each drop that still verifies and crosses the same seams.
solution solve(const params& p);

// Edges of a kind used by a net's route.
int count_edges(const solution& s, int net, edge_kind kind);

// Connector housings used by any net, ascending.
std::vector<int> connectors_used(const solution& s);

}  // namespace chitri

#endif  // CHITRI_SOLVE_HPP
