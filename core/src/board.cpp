#include "chitri/board.hpp"
#include "chitri/space.hpp"

#include <map>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace chitri {

namespace {

constexpr double slot_gap_pitches = 0.8;    // min spacing of hinge slots along a hinge
constexpr double slot_end_margin = 2.0;     // mm kept free at each end of a hinge

bool is_pad(node_kind k) { return k == node_kind::led_pad || k == node_kind::battery_pad; }

constexpr double coin_cell_radius = 10.0;  // CR2032: 20 mm across

double to_segment(const vec2& p, const vec2& a, const vec2& b)
{
    const vec2 d = b - a;
    const double t = d.squaredNorm() > 0 ? std::clamp((p - a).dot(d) / d.squaredNorm(), 0.0, 1.0) : 0.0;
    return (p - (a + t * d)).norm();
}

struct box {
    vec2 lo;
    vec2 hi;
};

// Part body a cable on top must keep clear of, in the part frame (x along the axis).
// LED: the package between its pads. Holder: from the + tab's inner edge to the far end.
box part_body(const part& pt)
{
    if (pt.kind == part_kind::battery) {
        double tab_inner = -pt.body.x() / 2;
        for (const part_pad& pad : pt.pads)
            if (!pad.round) tab_inner = (pad.pos - pt.pos).dot(pt.axis) + pad.size.x() / 2;
        return {{tab_inner, -pt.body.y() / 2}, {pt.body.x() / 2, pt.body.y() / 2}};
    }
    double inner = std::numeric_limits<double>::infinity();
    double half_height = 0;
    for (const part_pad& pad : pt.pads) {
        inner = std::min(inner, std::abs((pad.pos - pt.pos).dot(pt.axis)) - pad.size.x() / 2);
        half_height = std::max(half_height, pad.size.y() / 2);
    }
    return {{-inner, -half_height}, {inner, half_height}};
}

// Segment a-b against the open box lo < p < hi (Liang-Barsky).
bool crosses_box(const vec2& a, const vec2& b, const box& bx)
{
    double t0 = 0;
    double t1 = 1;
    const vec2 d = b - a;
    for (int k = 0; k < 2; ++k) {
        const double lo = bx.lo[k] - a[k];
        const double hi = bx.hi[k] - a[k];
        if (std::abs(d[k]) < 1e-12) {
            if (lo >= 0 || hi <= 0) return false;
            continue;
        }
        const double ta = lo / d[k];
        const double tb = hi / d[k];
        t0 = std::max(t0, std::min(ta, tb));
        t1 = std::min(t1, std::max(ta, tb));
    }
    return t0 < t1;
}

// A cable on top keeps a cable radius off the coin cell, the holder and LED packages.
// An LED's pads sit right at its package, so there it keeps the radius only to the sides.
bool over_part(const part& pt, const vec2& a, const vec2& b, double radius)
{
    const bool battery = pt.kind == part_kind::battery;
    if (battery && to_segment(pt.pos, a, b) < coin_cell_radius + radius) return true;
    box bx = part_body(pt);
    const vec2 grow(battery ? radius : 0.0, radius);
    bx.lo -= grow;
    bx.hi += grow;
    const vec2 across(-pt.axis.y(), pt.axis.x());
    const auto local = [&](const vec2& p) { return vec2((p - pt.pos).dot(pt.axis), (p - pt.pos).dot(across)); };
    return crosses_box(local(a), local(b), bx);
}

vec2 centroid(const face& f) { return (f.flat[0] + f.flat[1] + f.flat[2]) / 3; }

vec2 field_u(const face_field& field, const vec2& p)
{
    return field.dirs.row(locate(field.mesh, p)).segment<2>(0);
}

class graph_builder {
public:
    graph_builder(board& b, const params& p) : b_{b}, p_{p} {}

    int add_node(node_kind kind, int face, layer_side side, const vec2& pos, int resource, int source = -1)
    {
        node n;
        n.kind = kind;
        n.face = face;
        n.side = side;
        n.pos = pos;
        n.folded = b_.net.faces[face].to_folded(pos);
        n.resource = resource;
        n.source_id = source;
        b_.graph.nodes.push_back(n);
        return static_cast<int>(b_.graph.nodes.size()) - 1;
    }

    int new_resource() { return b_.graph.resource_count++; }

    void add_edge(int a, int b, edge_kind kind, layer_side side, double length, double angle)
    {
        b_.graph.edges.push_back({a, b, kind, side, length, angle});
    }

    // Every candidate housing keeps its footprint free, populated or not.
    bool under_connector(int face, const vec2& pos) const
    {
        return std::any_of(b_.connectors.begin(), b_.connectors.end(), [&](const pogo_connector& c) {
            return pogo_covers(c, face, pos, p_.hole_diameter() / 2, p_);
        });
    }

    // A hole under a part's courtyard would sit beneath the part.
    bool under_part(int face, const vec2& pos) const
    {
        const double margin = p_.hole_diameter() / 2;
        return std::any_of(b_.parts.begin(), b_.parts.end(), [&](const part& pt) {
            if (pt.face != face) return false;
            const vec2 d = pos - pt.pos;
            const vec2 across(-pt.axis.y(), pt.axis.x());
            return std::abs(d.dot(pt.axis)) < pt.body.x() / 2 + margin &&
                   std::abs(d.dot(across)) < pt.body.y() / 2 + margin;
        });
    }

    void add_holes()
    {
        for (const face_lanes& fl : b_.lanes)
            for (const vec2& pos : fl.holes) {
                if (under_connector(fl.face, pos) || under_part(fl.face, pos)) continue;
                const int id = static_cast<int>(b_.holes.size());
                const int r = new_resource();
                hole_site h;
                h.face = fl.face;
                h.pos = pos;
                h.top_node = add_node(node_kind::hole, fl.face, layer_side::top, pos, r, id);
                h.bottom_node = add_node(node_kind::hole, fl.face, layer_side::bottom, pos, r, id);
                add_edge(h.top_node, h.bottom_node, edge_kind::through, layer_side::none, 0, 0);
                b_.holes.push_back(h);
            }
    }

    void add_slots()
    {
        for (const face& flap : b_.net.faces) {
            if (flap.role != face_role::flap) continue;
            const int s = *flap.hinge_side;
            const vec2 a = flap.flat[s];
            const vec2 dir = flap.flat[(s + 1) % 3] - a;
            const double len = dir.norm();
            const int centre_side = flap.sides[s].partner_side;

            // lane ends from both faces of the hinge, as distance along the flap's hinge side
            std::vector<double> ts;
            for (const face_lanes& fl : b_.lanes)
                for (std::size_t i = 0; i < fl.hinge_ends.size(); ++i) {
                    const bool on_flap = fl.face == flap.id && fl.hinge_end_sides[i] == s;
                    const bool on_centre = fl.face == 0 && fl.hinge_end_sides[i] == centre_side;
                    if (on_flap || on_centre) ts.push_back((fl.hinge_ends[i] - a).dot(dir) / len);
                }
            std::sort(ts.begin(), ts.end());
            double last = -1e300;
            for (const double t : ts) {
                if (t < slot_end_margin || t > len - slot_end_margin) continue;
                if (t - last < slot_gap_pitches * p_.wire_pitch()) continue;
                last = t;
                const vec2 pos = a + dir * (t / len);
                const int id = static_cast<int>(b_.slots.size());
                const int r = new_resource();
                hinge_slot slot;
                slot.flap = flap.id;
                slot.pos = pos;
                for (const layer_side side : {layer_side::top, layer_side::bottom}) {
                    const int c = add_node(node_kind::hinge_slot, 0, side, pos, r, id);
                    const int f = add_node(node_kind::hinge_slot, flap.id, side, pos, r, id);
                    add_edge(c, f, edge_kind::hinge, side, 0, 0);
                    (side == layer_side::top ? slot.centre_top : slot.centre_bottom) = c;
                    (side == layer_side::top ? slot.flap_top : slot.flap_bottom) = f;
                }
                b_.slots.push_back(slot);
            }
        }
    }

    // Pins and pads sit on the inner side, so cables reach them from underneath.
    void add_pogos()
    {
        for (int i = 0; i < static_cast<int>(b_.pogos.size()); ++i) {
            const pogo_pair& q = b_.pogos[i];
            const int r = new_resource();
            const int pin = add_node(node_kind::pogo_end, q.pin_face, layer_side::bottom, q.pin, r, i);
            const int pad = add_node(node_kind::pogo_end, q.pad_face, layer_side::bottom, q.pad, r, i);
            // both ends meet at the pin tip when folded
            b_.graph.nodes[pin].folded = q.meet;
            b_.graph.nodes[pad].folded = q.meet;
            add_edge(pin, pad, edge_kind::pogo, layer_side::none, 0, 0);
            b_.graph.edges.back().group = q.connector;
            b_.pogo_pin_nodes.push_back(pin);
            b_.pogo_pad_nodes.push_back(pad);
        }
    }

    void add_parts()
    {
        terminal_set pwr{pwr_net, {}};
        terminal_set gnd{gnd_net, {}};
        // battery first so each net's tree grows out of it
        std::stable_sort(b_.parts.begin(), b_.parts.end(), [](const part& x, const part& y) {
            return x.kind == part_kind::battery && y.kind != part_kind::battery;
        });
        for (part& pt : b_.parts)
            for (const part_pad& pad : pt.pads) {
                const bool battery = pt.kind == part_kind::battery;
                const node_kind kind = battery ? node_kind::battery_pad : node_kind::led_pad;
                // a pad under the cell is soldered from underneath, through the tile
                const bool under_cell = battery && (pad.pos - pt.pos).norm() < coin_cell_radius;
                const int v = add_node(kind, pt.face, under_cell ? layer_side::bottom : layer_side::top, pad.pos,
                                       new_resource());
                pt.pad_nodes.push_back(v);
                (pad.net == pwr_net ? pwr : gnd).nodes.push_back(v);
            }
        b_.terminals = {pwr, gnd};
    }

    // A cable runs straight between any two anchors on one face and side: pads, holes, hinge
    // slots and pogo ends. It bends only at an anchor, so no run needs to pass over another.
    void add_runs()
    {
        const int n = static_cast<int>(b_.graph.nodes.size());
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
                const node& a = b_.graph.nodes[i];
                const node& c = b_.graph.nodes[j];
                if (a.face != c.face || a.side != c.side || a.side == layer_side::none) continue;
                if (a.resource == c.resource) continue;  // the two ends of one hole or slot
                const vec2 d = c.pos - a.pos;
                const double len = d.norm();
                if (a.side == layer_side::top &&
                    std::any_of(b_.parts.begin(), b_.parts.end(),
                                [&](const part& pt) {
                                    return pt.face == a.face && over_part(pt, a.pos, c.pos, p_.cableDiameter / 2);
                                }))
                    continue;
                if (len <= 0 || len > p_.maxRun) continue;
                const bool pad = is_pad(a.kind) || is_pad(c.kind);
                add_edge(i, j, pad ? edge_kind::pad : edge_kind::run, a.side, len,
                         field_angle(b_.fields[a.face], (a.pos + c.pos) / 2, d));
            }
    }

    // Holes on two faces joined straight across the inside. Both ends are threaded once folded.
    void add_inside()
    {
        for (std::size_t i = 0; i < b_.holes.size(); ++i)
            for (std::size_t j = i + 1; j < b_.holes.size(); ++j) {
                const hole_site& a = b_.holes[i];
                const hole_site& c = b_.holes[j];
                if (a.face == c.face) continue;
                const double len = (b_.graph.nodes[a.bottom_node].folded - b_.graph.nodes[c.bottom_node].folded).norm();
                if (len <= p_.maxRun) add_edge(a.bottom_node, c.bottom_node, edge_kind::inside, layer_side::none, len, 0);
            }
    }

    // The room each cable piece takes up, numbered for the router.
    void add_space()
    {
        routing_graph& g = b_.graph;
        std::map<space_key, int> ids;
        g.edge_space.assign(g.edges.size(), {});
        for (std::size_t i = 0; i < g.edges.size(); ++i) {
            const edge& e = g.edges[i];
            const node& a = g.nodes[e.a];
            const node& c = g.nodes[e.b];
            std::vector<space_key> keys;
            // cables converge on neighbouring pins of a housing; leave the last stretch free
            const auto free_end = [&](const node& n) {
                return n.kind == node_kind::pogo_end ? pin_fan_pitches * p_.pogoPitch : -1.0;
            };
            if (e.kind == edge_kind::run || e.kind == edge_kind::pad)
                keys = face_space(a.face, e.side, a.pos, c.pos, p_.cableDiameter, free_end(a), free_end(c));
            else if (e.kind == edge_kind::inside)
                keys = inside_space(a.folded, c.folded, p_.cableDiameter);
            for (const space_key& k : keys)
                g.edge_space[i].push_back(ids.try_emplace(k, static_cast<int>(ids.size())).first->second);
        }
        g.space_count = static_cast<int>(ids.size());
    }

private:
    board& b_;
    const params& p_;
};

// Footprint pads mapped onto the face, footprint x along `axis`. LEDs: 1 cathode, 2 anode.
// Coin-cell holder: 1 the + tab, 2 the - pad under the cell.
part make_part(std::string id, part_kind kind, int face, const vec2& pos, const vec2& axis, const footprint_info& fp)
{
    part pt;
    pt.id = std::move(id);
    pt.kind = kind;
    pt.face = face;
    pt.pos = pos;
    pt.footprint = fp.name;
    pt.axis = axis.normalized();
    pt.body = fp.courtyard;
    const vec2 across(-pt.axis.y(), pt.axis.x());
    const auto place = [&](const std::string& net, const char* name) {
        const footprint_pad& pad = fp.pad(name);
        pt.pads.push_back({net, pos + pt.axis * pad.pos.x() + across * pad.pos.y(), pad.size, pad.round});
    };
    if (kind == part_kind::led) {
        place(pwr_net, "2");
        place(gnd_net, "1");
    } else {
        place(pwr_net, "1");
        place(gnd_net, "2");
    }
    return pt;
}

}  // namespace

std::vector<part> place_parts(const tet_net& net, const std::vector<face_field>& fields, const params& p,
                              const parts_library& lib)
{
    std::vector<part> parts;
    for (const face& f : net.faces) {
        const vec2 c = centroid(f);
        for (int k = 0; k < 3; ++k) {
            const vec2 pos = c + p.ledInset * (f.flat[k] - c);
            // across the line to the corner, so neither pad faces into the corner
            const vec2 radial = (f.flat[k] - c).normalized();
            parts.push_back(make_part("D" + std::to_string(f.id) + std::to_string(k), part_kind::led, f.id, pos,
                                      vec2(-radial.y(), radial.x()), lib.led));
        }
    }
    const face& centre = net.faces[0];
    parts.push_back(make_part("BT1", part_kind::battery, 0, centroid(centre),
                              field_u(fields[0], centroid(centre)), lib.battery));
    return parts;
}

board build_board(const params& p)
{
    board b;
    const parts_library lib = load_parts_library(default_footprint_dir());
    b.params = p;
    b.params.pogoPitch = lib.connector_pitch;
    b.net = make_tet_net(p.L);
    pogo_set pogo = pogo_candidates(b.net, b.params);
    b.connectors = std::move(pogo.connectors);
    b.pogos = std::move(pogo.pairs);
    for (const face& f : b.net.faces) {
        b.fields.push_back(compute_field(f, p));
        b.lanes.push_back(build_lanes(f, b.fields.back(), p));
    }
    b.parts = place_parts(b.net, b.fields, b.params, lib);

    graph_builder g{b, b.params};
    g.add_holes();
    g.add_pogos();
    g.add_parts();
    g.add_runs();
    g.add_space();
    return b;
}

}  // namespace chitri
