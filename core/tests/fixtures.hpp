#ifndef CHITRI_TESTS_FIXTURES_HPP
#define CHITRI_TESTS_FIXTURES_HPP

#include <string>
#include <vector>

#include "chitri/graph.hpp"

namespace chitri::fixtures {

struct problem {
    routing_graph g;
    std::vector<terminal_set> terminals;
};

// resource < 0 gives the node a resource of its own
inline int add_node(routing_graph& g, int resource = -1, const vec3& folded = vec3::Zero())
{
    node n;
    n.resource = resource < 0 ? g.resource_count : resource;
    n.folded = folded;
    if (n.resource >= g.resource_count) g.resource_count = n.resource + 1;
    g.nodes.push_back(n);
    return static_cast<int>(g.nodes.size()) - 1;
}

inline int add_edge(routing_graph& g, int a, int b, edge_kind kind, double length,
                    double field_angle = 0)
{
    g.edges.push_back(edge{a, b, kind, layer_side::none, length, field_angle});
    return static_cast<int>(g.edges.size()) - 1;
}

// s-a-t costs 2, s-b-t costs 4, the direct s-t run is misaligned and costs 4.5
struct diamond_ids {
    int s, a, b, t;
    int sa, at, sb, bt, st;
};

inline problem diamond(diamond_ids& id)
{
    problem pr;
    auto& g = pr.g;
    id.s = add_node(g);
    id.a = add_node(g);
    id.b = add_node(g);
    id.t = add_node(g);
    id.sa = add_edge(g, id.s, id.a, edge_kind::run, 1);
    id.at = add_edge(g, id.a, id.t, edge_kind::run, 1);
    id.sb = add_edge(g, id.s, id.b, edge_kind::run, 2);
    id.bt = add_edge(g, id.b, id.t, edge_kind::run, 2);
    id.st = add_edge(g, id.s, id.t, edge_kind::run, 1.5, 0.785398163397448);
    pr.terminals = {{"SIG", {id.s, id.t}}};
    return pr;
}

// Both nets want the middle node m; only net B has a detour through d.
struct crossing_ids {
    int a1, b1, a2, b2, m, d;
    int a1m, mb1, a2m, mb2, a2d, db2;
};

inline problem crossing(crossing_ids& id)
{
    problem pr;
    auto& g = pr.g;
    id.a1 = add_node(g);
    id.b1 = add_node(g);
    id.a2 = add_node(g);
    id.b2 = add_node(g);
    id.m = add_node(g);
    id.d = add_node(g);
    id.a1m = add_edge(g, id.a1, id.m, edge_kind::run, 1);
    id.mb1 = add_edge(g, id.m, id.b1, edge_kind::run, 1);
    id.a2m = add_edge(g, id.a2, id.m, edge_kind::run, 1);
    id.mb2 = add_edge(g, id.m, id.b2, edge_kind::run, 1);
    id.a2d = add_edge(g, id.a2, id.d, edge_kind::run, 3);
    id.db2 = add_edge(g, id.d, id.b2, edge_kind::run, 3);
    pr.terminals = {{"PWR", {id.a1, id.b1}}, {"GND", {id.a2, id.b2}}};
    return pr;
}

// Like crossing, but with no detour: both nets must pass through m.
inline problem bottleneck()
{
    problem pr;
    auto& g = pr.g;
    const int a1 = add_node(g);
    const int b1 = add_node(g);
    const int a2 = add_node(g);
    const int b2 = add_node(g);
    const int m = add_node(g);
    add_edge(g, a1, m, edge_kind::run, 1);
    add_edge(g, m, b1, edge_kind::run, 1);
    add_edge(g, a2, m, edge_kind::run, 1);
    add_edge(g, m, b2, edge_kind::run, 1);
    pr.terminals = {{"PWR", {a1, b1}}, {"GND", {a2, b2}}};
    return pr;
}

// Centre c joins three terminals; a spare leaf x hangs off c.
struct star_ids {
    int c, t0, t1, t2, x;
};

inline problem star(star_ids& id)
{
    problem pr;
    auto& g = pr.g;
    id.c = add_node(g);
    id.t0 = add_node(g);
    id.t1 = add_node(g);
    id.t2 = add_node(g);
    id.x = add_node(g);
    add_edge(g, id.c, id.t0, edge_kind::run, 1);
    add_edge(g, id.c, id.t1, edge_kind::run, 2);
    add_edge(g, id.c, id.t2, edge_kind::run, 3);
    add_edge(g, id.c, id.x, edge_kind::run, 1);
    add_edge(g, id.t0, id.t1, edge_kind::run, 10);
    pr.terminals = {{"SIG", {id.t0, id.t1, id.t2}}};
    return pr;
}

// p0-p1 by one pogo edge, or p0-x by a hinge and x-p1 by a 1 mm run.
struct pogo_ids {
    int p0, p1, x;
    int pogo, hinge, run;
};

inline problem pogo_or_hinge(pogo_ids& id)
{
    problem pr;
    auto& g = pr.g;
    id.p0 = add_node(g);
    id.p1 = add_node(g);
    id.x = add_node(g);
    id.pogo = add_edge(g, id.p0, id.p1, edge_kind::pogo, 0);
    id.hinge = add_edge(g, id.p0, id.x, edge_kind::hinge, 0);
    id.run = add_edge(g, id.x, id.p1, edge_kind::run, 1);
    pr.terminals = {{"SIG", {id.p0, id.p1}}};
    return pr;
}

// Net A runs through the top node of a hole, net B through its bottom node: one shared resource.
inline problem shared_hole()
{
    problem pr;
    auto& g = pr.g;
    const int hole = g.resource_count;
    g.resource_count += 1;
    const int a0 = add_node(g);
    const int a1 = add_node(g);
    const int top = add_node(g, hole);
    const int b0 = add_node(g);
    const int b1 = add_node(g);
    const int bottom = add_node(g, hole);
    add_edge(g, a0, top, edge_kind::run, 1);
    add_edge(g, top, a1, edge_kind::run, 1);
    add_edge(g, b0, bottom, edge_kind::run, 1);
    add_edge(g, bottom, b1, edge_kind::run, 1);
    pr.terminals = {{"PWR", {a0, a1}}, {"GND", {b0, b1}}};
    return pr;
}

// Two pogo ends whose folded positions are gap mm apart.
inline problem pogo_pair(double gap)
{
    problem pr;
    auto& g = pr.g;
    const int p0 = add_node(g, -1, vec3{0, 0, 0});
    const int p1 = add_node(g, -1, vec3{gap, 0, 0});
    add_edge(g, p0, p1, edge_kind::pogo, 0);
    pr.terminals = {{"SIG", {p0, p1}}};
    return pr;
}

// Pad a to pad b: straight on top, or over two holes. A cable running into h1 is locked there,
// so the cheap top run h1-h2 is out; it goes down at h1, along the bottom and up at h2.
struct stitch_ids {
    int pa, pb, h1t, h1b, h2t, h2b;
    int pad_a, through1, top_run, bottom_run, through2, pad_b, direct;
};

inline problem stitch(stitch_ids& id)
{
    problem pr;
    auto& g = pr.g;
    const int h1 = g.resource_count++;
    const int h2 = g.resource_count++;
    id.pa = add_node(g);
    id.pb = add_node(g);
    id.h1t = add_node(g, h1);
    id.h1b = add_node(g, h1);
    id.h2t = add_node(g, h2);
    id.h2b = add_node(g, h2);
    const auto add = [&](int a, int b, edge_kind kind, layer_side side, double len) {
        g.edges.push_back(edge{a, b, kind, side, len, 0});
        return static_cast<int>(g.edges.size()) - 1;
    };
    id.pad_a = add(id.pa, id.h1t, edge_kind::pad, layer_side::top, 1);
    id.through1 = add(id.h1t, id.h1b, edge_kind::through, layer_side::none, 0);
    id.top_run = add(id.h1t, id.h2t, edge_kind::run, layer_side::top, 1);
    id.bottom_run = add(id.h1b, id.h2b, edge_kind::run, layer_side::bottom, 3);
    id.through2 = add(id.h2b, id.h2t, edge_kind::through, layer_side::none, 0);
    id.pad_b = add(id.h2t, id.pb, edge_kind::pad, layer_side::top, 1);
    id.direct = add(id.pa, id.pb, edge_kind::pad, layer_side::top, 4);
    pr.terminals = {{"SIG", {id.pa, id.pb}}};
    return pr;
}

// PWR can only cross on connector 0. GND crosses more cheaply on connector 1, or on a spare pin
// of connector 0 plus a 3 mm run.
struct connector_ids {
    int pwr_pin, gnd_pin0, gnd_pin1;
};

inline problem two_connectors(connector_ids& id)
{
    problem pr;
    auto& g = pr.g;
    const int a1 = add_node(g);
    const int b1 = add_node(g);
    const int a2 = add_node(g);
    const int b2 = add_node(g);
    const int x = add_node(g);
    const auto pogo = [&](int a, int b, int group) {
        g.edges.push_back(edge{a, b, edge_kind::pogo, layer_side::none, 0, 0, group});
        return static_cast<int>(g.edges.size()) - 1;
    };
    id.pwr_pin = pogo(a1, b1, 0);
    id.gnd_pin0 = pogo(a2, x, 0);
    add_edge(g, x, b2, edge_kind::run, 3);
    id.gnd_pin1 = pogo(a2, b2, 1);
    pr.terminals = {{"PWR", {a1, b1}}, {"GND", {a2, b2}}};
    return pr;
}

}  // namespace chitri::fixtures

#endif  // CHITRI_TESTS_FIXTURES_HPP
