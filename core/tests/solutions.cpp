#include "solutions.hpp"

#include <future>
#include <utility>

namespace chitri::testing {
namespace {

struct shared {
    solution defaults;
    solution five_pin;
};

const shared& solutions()
{
    static const shared s = [] {
        auto five = std::async(std::launch::async, [] {
            params p;
            p.pogoPins = {5, 5, 5, 5, 5, 5};
            return solve(p);
        });
        solution defaults = solve(params{});
        return shared{std::move(defaults), five.get()};
    }();
    return s;
}

}  // namespace

const solution& default_solution() { return solutions().defaults; }
const solution& five_pin_solution() { return solutions().five_pin; }

}  // namespace chitri::testing
