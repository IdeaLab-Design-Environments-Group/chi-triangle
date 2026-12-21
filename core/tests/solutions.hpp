#ifndef CHITRI_TESTS_SOLUTIONS_HPP
#define CHITRI_TESTS_SOLUTIONS_HPP

#include "chitri/solve.hpp"

namespace chitri::testing {

// Full solves shared by the suite, run in parallel on first use: solving is the slow part.
const solution& default_solution();
const solution& five_pin_solution();  // 5-pin connectors on every joint

}  // namespace chitri::testing

#endif  // CHITRI_TESTS_SOLUTIONS_HPP
