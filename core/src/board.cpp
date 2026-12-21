#include "chitri/board.hpp"

#include <algorithm>
#include <utility>

namespace chitri {

namespace {

constexpr double coin_cell_radius = 10.0;  // CR2032: 20 mm across

class graph_builder {
public:
    explicit graph_builder(board& b) : b_{b} {}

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

    void add_edge(int a, int b, edge_kind kind, layer_side side, double length)
    {
        b_.graph.edges.push_back({a, b, kind, side, length});
    }

    // Each pin and pad has a tail through the tile; its cable is soldered to the tail on top.
    void add_pogos()
    {
        for (int i = 0; i < static_cast<int>(b_.pogos.size()); ++i) {
            const pogo_pair& q = b_.pogos[i];
            const int r = new_resource();
            const int pin = add_node(node_kind::pogo_end, q.pin_face, layer_side::top, q.pin, r, i);
            const int pad = add_node(node_kind::pogo_end, q.pad_face, layer_side::top, q.pad, r, i);
            // both ends meet at the pin tip when folded
            b_.graph.nodes[pin].folded = q.meet;
            b_.graph.nodes[pad].folded = q.meet;
            add_edge(pin, pad, edge_kind::pogo, layer_side::none, 0);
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

private:
    board& b_;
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

std::vector<part> place_parts(const net& net, const params& p, const parts_library& lib)
{
    std::vector<part> parts;
    for (const face& f : net.faces) {
        const vec2 c = f.centroid();
        for (int k = 0; k < f.corners(); ++k) {
            const vec2 pos = c + p.ledInset * (f.flat[k] - c);
            // pointing at the corner, PWR inward: PWR rings the inside of the face, GND the outside
            const vec2 radial = (f.flat[k] - c).normalized();
            parts.push_back(make_part("D" + std::to_string(f.id) + std::to_string(k), part_kind::led, f.id, pos,
                                      -radial, lib.led));
        }
    }
    const face& root = net.faces[0];
    // towards corner 0; on the tetrahedron that is square to the hinge opposite it
    const vec2 axis = (root.flat[0] - root.centroid()).normalized();
    parts.push_back(make_part("BT1", part_kind::battery, root.id, root.centroid(), axis, lib.battery));
    return parts;
}

board build_board(const params& p) { return build_board(p, make_tet_net(p.L)); }

board build_board(const params& p, chitri::net net)
{
    board b;
    const parts_library lib = load_parts_library(default_footprint_dir());
    b.params = p;
    b.params.pogoPitch = lib.connector_pitch;
    b.net = std::move(net);
    pogo_set pogo = pogo_candidates(b.net, b.params);
    b.connectors = std::move(pogo.connectors);
    b.pogos = std::move(pogo.pairs);
    b.parts = place_parts(b.net, b.params, lib);

    graph_builder g{b};
    g.add_pogos();
    g.add_parts();
    return b;
}

}  // namespace chitri
