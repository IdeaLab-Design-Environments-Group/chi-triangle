#include "chitri/threading.hpp"

#include <deque>
#include <map>
#include <set>

namespace chitri {

net_plan plan_threading(const routing_graph& g, const terminal_set& terminals, const net_route& route)
{
    net_plan plan{route.net, {}};
    if (route.edges.empty() || terminals.nodes.empty()) return plan;
    std::map<int, std::vector<int>> incident;
    for (const int i : route.edges) {
        incident[g.edges[i].a].push_back(i);
        incident[g.edges[i].b].push_back(i);
    }
    const std::set<int> pads(terminals.nodes.begin(), terminals.nodes.end());
    const auto stops = [&](int v) { return pads.count(v) > 0 || incident[v].size() != 2; };

    std::set<int> walked;
    std::set<int> reached{terminals.nodes.front()};
    std::deque<int> queue{terminals.nodes.front()};
    while (!queue.empty()) {
        const int start = queue.front();
        queue.pop_front();
        for (const int first : incident[start]) {
            if (walked.count(first)) continue;
            cable_plan cable;
            cable.steps.push_back({thread_action::solder, start, -1, g.nodes[start].side, 0});
            int v = start;
            int e = first;
            while (true) {
                walked.insert(e);
                const edge& ed = g.edges[e];
                v = ed.a == v ? ed.b : ed.a;
                const thread_action act = ed.kind == edge_kind::through ? thread_action::pass
                                          : ed.kind == edge_kind::pogo  ? thread_action::pogo
                                                                        : thread_action::lay;
                cable.steps.push_back({act, v, e, act == thread_action::lay ? ed.side : layer_side::none, ed.length});
                cable.length += ed.length;
                if (stops(v)) break;
                const auto& next = incident[v];
                e = next[0] == e ? next[1] : next[0];
            }
            const bool pad = pads.count(v) > 0;
            cable.steps.push_back({pad ? thread_action::solder : thread_action::end, v, -1, g.nodes[v].side, 0});
            if (reached.insert(v).second) queue.push_back(v);
            plan.cables.push_back(std::move(cable));
        }
    }
    return plan;
}

const char* action_name(thread_action a)
{
    switch (a) {
    case thread_action::solder: return "solder";
    case thread_action::lay: return "lay";
    case thread_action::pass: return "pass";
    case thread_action::pogo: return "pogo";
    case thread_action::end: return "end";
    }
    return "lay";
}

}  // namespace chitri
