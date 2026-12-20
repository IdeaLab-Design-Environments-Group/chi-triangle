#include "chitri/milp.hpp"

#include <Highs.h>

namespace chitri {

namespace {

bool load(Highs& h, const milp_model& m)
{
    const auto n = static_cast<HighsInt>(m.cost.size());
    if (n > 0) {
        std::vector<HighsVarType> kinds;
        kinds.reserve(m.integer.size());
        for (const char is_int : m.integer) kinds.push_back(is_int ? HighsVarType::kInteger : HighsVarType::kContinuous);
        if (h.addVars(n, m.lower.data(), m.upper.data()) == HighsStatus::kError) return false;
        if (h.changeColsCost(0, n - 1, m.cost.data()) == HighsStatus::kError) return false;
        if (h.changeColsIntegrality(0, n - 1, kinds.data()) == HighsStatus::kError) return false;
    }
    std::vector<double> lo;
    std::vector<double> hi;
    std::vector<HighsInt> starts;
    std::vector<HighsInt> index;
    std::vector<double> value;
    for (const milp_row& r : m.rows) {
        lo.push_back(r.lower);
        hi.push_back(r.upper);
        starts.push_back(static_cast<HighsInt>(index.size()));
        for (const auto& [var, coef] : r.terms) {
            index.push_back(var);
            value.push_back(coef);
        }
    }
    if (m.rows.empty()) return true;
    return h.addRows(static_cast<HighsInt>(m.rows.size()), lo.data(), hi.data(), static_cast<HighsInt>(index.size()),
                     starts.data(), index.data(), value.data()) != HighsStatus::kError;
}

milp_status status_of(const Highs& h)
{
    switch (h.getModelStatus()) {
    case HighsModelStatus::kOptimal: return milp_status::optimal;
    case HighsModelStatus::kInfeasible: return milp_status::infeasible;
    case HighsModelStatus::kTimeLimit:
        return h.getInfo().primal_solution_status == kSolutionStatusFeasible ? milp_status::feasible
                                                                             : milp_status::error;
    default: return milp_status::error;
    }
}

}  // namespace

int milp_model::add_var(double c, double lo, double hi, bool is_integer)
{
    cost.push_back(c);
    lower.push_back(lo);
    upper.push_back(hi);
    integer.push_back(is_integer ? 1 : 0);
    return static_cast<int>(cost.size()) - 1;
}

void milp_model::add_row(std::vector<std::pair<int, double>> terms, double lo, double hi)
{
    rows.push_back({std::move(terms), lo, hi});
}

milp_result solve_milp(const milp_model& m, double time_limit_s, double rel_gap)
{
    Highs h;
    h.setOptionValue("output_flag", false);
    h.setOptionValue("log_to_console", false);
    h.setOptionValue("time_limit", time_limit_s);
    h.setOptionValue("mip_heuristic_effort", 0.3);
    h.setOptionValue("mip_rel_gap", rel_gap);
    milp_result out;
    if (!load(h, m) || h.run() == HighsStatus::kError) return out;
    out.status = status_of(h);
    if (out.status == milp_status::optimal || out.status == milp_status::feasible) {
        out.values = h.getSolution().col_value;
        out.objective = h.getInfo().objective_function_value;
    }
    return out;
}

}  // namespace chitri
