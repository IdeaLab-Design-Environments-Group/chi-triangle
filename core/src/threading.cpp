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
    // a cable is soldered at a pad and at either end of a pogo contact, never threaded through it
    std::set<int> pads(terminals.nodes.begin(), terminals.nodes.end());
    for (const int i : route.edges)
        if (g.edges[i].kind == edge_kind::pogo) pads.insert({g.edges[i].a, g.edges[i].b});
    const auto stops = [&](int v) { return pads.count(v) > 0 || incident[v].size() != 2; };

    std::set<int> walked;
    std::set<int> reached{terminals.nodes.front()};
    std::deque<int> queue{terminals.nodes.front()};
    while (!queue.empty()) {
        const int start = queue.front();
        queue.pop_front();
        for (const int first : incident[start]) {
            if (walked.count(first)) continue;
            if (g.edges[first].kind == edge_kind::pogo) {
                // the pin presses on its pad: carry on from the other side
                walked.insert(first);
                const int other = g.edges[first].a == start ? g.edges[first].b : g.edges[first].a;
                if (reached.insert(other).second) queue.push_back(other);
                continue;
            }
            cable_plan cable;
            cable.steps.push_back({thread_action::solder, start, -1, g.nodes[start].side, 0});
            int v = start;
            int e = first;
            while (true) {
                walked.insert(e);
                const edge& ed = g.edges[e];
                v = ed.a == v ? ed.b : ed.a;
                const thread_action act = ed.kind == edge_kind::through ? thread_action::pass : thread_action::lay;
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
    case thread_action::end: return "end";
    }
    return "lay";
}

}  // namespace chitri
