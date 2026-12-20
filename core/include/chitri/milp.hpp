#ifndef CHITRI_MILP_HPP
#define CHITRI_MILP_HPP

#include <utility>
#include <vector>

// Minimising mixed-integer linear program, solved by HiGHS.
namespace chitri {

struct milp_row {
    std::vector<std::pair<int, double>> terms;  // variable, coefficient
    double lower{};
    double upper{};
};

struct milp_model {
    std::vector<double> cost;
    std::vector<double> lower;
    std::vector<double> upper;
    std::vector<char> integer;
    std::vector<milp_row> rows;

    int add_var(double c, double lo, double hi, bool is_integer);
    void add_row(std::vector<std::pair<int, double>> terms, double lo, double hi);
};

enum class milp_status { optimal, feasible, infeasible, error };  // feasible: time limit hit with an incumbent

struct milp_result {
    milp_status status{milp_status::error};
    std::vector<double> values;
    double objective{};
};

// Stops once the incumbent is within rel_gap of the bound.
milp_result solve_milp(const milp_model& m, double time_limit_s, double rel_gap = 1e-4);

}  // namespace chitri

#endif  // CHITRI_MILP_HPP
