#ifndef CHITRI_SOLVE_HPP
#define CHITRI_SOLVE_HPP

#include "chitri/board.hpp"
#include "chitri/router.hpp"
#include "chitri/verify.hpp"

// Steps 1 to 7 in one call.
namespace chitri {

// Pogo ends must meet this close in the folded pose to conduct.
constexpr double pogo_close_tol = 1e-6;

struct solution {
    board b;
    route_result routes;
    verification check;
};

solution solve(const params& p);

// Edges of a kind used by a net's route.
int count_edges(const solution& s, int net, edge_kind kind);

}  // namespace chitri

#endif  // CHITRI_SOLVE_HPP
