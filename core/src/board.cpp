#include "chitri/board.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace chitri {

namespace {

constexpr double run_reach_pitches = 1.5;   // slot to hole links reach this many pitches
constexpr double slot_gap_pitches = 0.8;    // min spacing of hinge slots along a hinge
constexpr double slot_end_margin = 2.0;     // mm kept free at each end of a hinge
constexpr int min_pad_links = 2;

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

    // Run or pad link from node v to hole h on the hole's given side.
    void link_to_hole(int v, const hole_site& h, layer_side side, edge_kind kind)
    {
        const vec2 from = b_.graph.nodes[v].pos;
        const vec2 d = h.pos - from;
        const double angle = kind == edge_kind::run ? field_angle(b_.fields[h.face], (from + h.pos) / 2, d) : 0.0;
        add_edge(v, side == layer_side::top ? h.top_node : h.bottom_node, kind, side, d.norm(), angle);
    }

    // Holes of a face within reach of pos, nearest first, at least `at_least` of them.
    std::vector<int> holes_near(int face, const vec2& pos, double reach, int at_least) const
    {
        std::vector<std::pair<double, int>> all;
        for (int i = 0; i < static_cast<int>(b_.holes.size()); ++i)
            if (b_.holes[i].face == face) all.push_back({(b_.holes[i].pos - pos).norm(), i});
        std::sort(all.begin(), all.end());
        std::vector<int> out;
        for (const auto& [d, i] : all)
            if (d <= reach || static_cast<int>(out.size()) < at_least) out.push_back(i);
        return out;
    }

    // Every candidate housing keeps its footprint free, populated or not.
    bool under_connector(int face, const vec2& pos) const
    {
        return std::any_of(b_.connectors.begin(), b_.connectors.end(), [&](const pogo_connector& c) {
            return pogo_covers(c, face, pos, p_.holeDiameter / 2, p_);
        });
    }

    void add_holes()
    {
        for (const face_lanes& fl : b_.lanes)
            for (const vec2& pos : fl.holes) {
                if (under_connector(fl.face, pos)) continue;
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
        const double shortest = p_.wirePitch - stitch_tolerance;
        for (std::size_t i = 0; i < b_.holes.size(); ++i)
            for (std::size_t j = i + 1; j < b_.holes.size(); ++j) {
                const hole_site& a = b_.holes[i];
                const hole_site& c = b_.holes[j];
                const double d = (a.pos - c.pos).norm();
                if (a.face != c.face || d < shortest || d > p_.maxStitch) continue;
                link_to_hole(a.top_node, c, layer_side::top, edge_kind::run);
                link_to_hole(a.bottom_node, c, layer_side::bottom, edge_kind::run);
            }
    }

    void add_slots()
    {
        const double reach = run_reach_pitches * p_.wirePitch;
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
                if (t - last < slot_gap_pitches * p_.wirePitch) continue;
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
                    for (const int v : {c, f})
                        for (const int h : holes_near(b_.graph.nodes[v].face, pos, reach, 1))
                            link_to_hole(v, b_.holes[h], side, edge_kind::run);
                    (side == layer_side::top ? slot.centre_top : slot.centre_bottom) = c;
                    (side == layer_side::top ? slot.flap_top : slot.flap_bottom) = f;
                }
                b_.slots.push_back(slot);
            }
        }
    }

    void add_pogos()
    {
        for (int i = 0; i < static_cast<int>(b_.pogos.size()); ++i) {
            const pogo_pair& q = b_.pogos[i];
            const int r = new_resource();
            const int pin = add_node(node_kind::pogo_end, q.pin_face, layer_side::none, q.pin, r, i);
            const int pad = add_node(node_kind::pogo_end, q.pad_face, layer_side::none, q.pad, r, i);
            // both ends meet at the pin tip when folded
            b_.graph.nodes[pin].folded = q.meet;
            b_.graph.nodes[pad].folded = q.meet;
            add_edge(pin, pad, edge_kind::pogo, layer_side::none, 0, 0);
            b_.graph.edges.back().group = q.connector;
            // pins and pads sit on the inner side, so cables reach them from underneath
            for (const int v : {pin, pad})
                for (const int h : holes_near(b_.graph.nodes[v].face, b_.graph.nodes[v].pos, p_.pogoReach, 1))
                    link_to_hole(v, b_.holes[h], layer_side::bottom, edge_kind::run);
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
                const node_kind kind = pt.kind == part_kind::battery ? node_kind::battery_pad : node_kind::led_pad;
                const int v = add_node(kind, pt.face, layer_side::top, pad.pos, new_resource());
                pt.pad_nodes.push_back(v);
                for (const int h : holes_near(pt.face, pad.pos, p_.padReach, min_pad_links))
                    link_to_hole(v, b_.holes[h], layer_side::top, edge_kind::pad);
                (pad.net == pwr_net ? pwr : gnd).nodes.push_back(v);
            }
        b_.terminals = {pwr, gnd};
    }

private:
    board& b_;
    const params& p_;
};

part make_part(std::string id, part_kind kind, int face, const vec2& pos, const vec2& axis, double pitch)
{
    part pt;
    pt.id = std::move(id);
    pt.kind = kind;
    pt.face = face;
    pt.pos = pos;
    pt.pads = {{pwr_net, pos + axis * (pitch / 2)}, {gnd_net, pos - axis * (pitch / 2)}};
    return pt;
}

}  // namespace

std::vector<part> place_parts(const tet_net& net, const std::vector<face_field>& fields, const params& p)
{
    std::vector<part> parts;
    for (const face& f : net.faces) {
        const vec2 c = centroid(f);
        for (int k = 0; k < 3; ++k) {
            const vec2 pos = c + p.ledInset * (f.flat[k] - c);
            parts.push_back(make_part("D" + std::to_string(f.id) + std::to_string(k), part_kind::led, f.id, pos,
                                      field_u(fields[f.id], pos), p.ledPadPitch));
        }
    }
    const face& centre = net.faces[0];
    parts.push_back(make_part("BT1", part_kind::battery, 0, centroid(centre),
                              field_u(fields[0], centroid(centre)), p.batteryPadPitch));
    return parts;
}

board build_board(const params& p)
{
    board b;
    b.net = make_tet_net(p.L);
    pogo_set pogo = pogo_candidates(b.net, p);
    b.connectors = std::move(pogo.connectors);
    b.pogos = std::move(pogo.pairs);
    for (const face& f : b.net.faces) {
        b.fields.push_back(compute_field(f, p));
        b.lanes.push_back(build_lanes(f, b.fields.back(), p));
    }
    b.parts = place_parts(b.net, b.fields, p);

    graph_builder g{b, p};
    g.add_holes();
    g.add_slots();
    g.add_pogos();
    g.add_parts();
    return b;
}

}  // namespace chitri
