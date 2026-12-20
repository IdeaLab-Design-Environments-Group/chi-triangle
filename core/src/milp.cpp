#include "chitri/milp.hpp"

namespace chitri {

int milp_model::add_var(double, double, double, bool) { return -1; }
void milp_model::add_row(std::vector<std::pair<int, double>>, double, double) {}
milp_result solve_milp(const milp_model&, double) { return {}; }

}  // namespace chitri
