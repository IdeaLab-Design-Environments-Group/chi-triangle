#include <algorithm>
#include <set>
#include <map>
#include "chitri/export.hpp"
#include "chitri/threading.hpp"

#include <string>

namespace chitri {

namespace {

using nlohmann::json;

json pt(const vec2& p) { return json::array({p.x(), p.y()}); }
json pt(const vec3& p) { return json::array({p.x(), p.y(), p.z()}); }
json anchor(int face, const vec2& pos) { return {{"face", face}, {"pos", pt(pos)}}; }
json net_or_null(int net, const std::vector<terminal_set>& t) { return net < 0 ? json(nullptr) : json(t[net].net); }

const char* side_name(layer_side s)
{
    return s == layer_side::top ? "top" : "bottom";
}

const char* kind_name(edge_kind k)
{
    switch (k) {
    case edge_kind::run: return "run";
    case edge_kind::through: return "through";
    case edge_kind::hinge: return "hinge";
    case edge_kind::pogo: return "pogo";
    case edge_kind::pad: return "pad";
    case edge_kind::inside: return "inside";
    }
    return "run";
}

json face_json(const face& f)
{
    json rot = json::array();
    for (int r = 0; r < 3; ++r) rot.push_back({f.rotation(r, 0), f.rotation(r, 1), f.rotation(r, 2)});
    json sides = json::array();
    for (const face_side& s : f.sides)
        sides.push_back({{"kind", s.kind == side_kind::hinge ? "hinge" : "seam"},
                         {"partnerFace", s.partner_face},
                         {"partnerSide", s.partner_side}});
    json hinge = nullptr;
    if (f.hinge_side) {
        const int s = *f.hinge_side;
        hinge = {{"side", s}, {"a", pt(f.flat[s])}, {"b", pt(f.flat[(s + 1) % 3])}, {"foldAngle", f.fold_angle}};
    }
    return {{"id", f.id},
            {"role", f.role == face_role::centre ? "centre" : "flap"},
            {"flat", {pt(f.flat[0]), pt(f.flat[1]), pt(f.flat[2])}},
            {"folded", {pt(f.folded[0]), pt(f.folded[1]), pt(f.folded[2])}},
            {"rotation", rot},
            {"offset", pt(f.offset)},
            {"sides", sides},
            {"hinge", hinge}};
}

json field_json(const board& b)
{
    json out = json::array();
    for (const face_field& ff : b.fields)
        for (int t = 0; t < ff.mesh.F.rows(); ++t) {
            const vec2 c = (ff.mesh.V.row(ff.mesh.F(t, 0)) + ff.mesh.V.row(ff.mesh.F(t, 1)) +
                            ff.mesh.V.row(ff.mesh.F(t, 2)))
                               .head<2>() /
                           3;
            out.push_back({{"face", ff.mesh.face},
                           {"pos", pt(c)},
                           {"dirs", {pt(vec2{ff.dirs.row(t).segment<2>(0)}), pt(vec2{ff.dirs.row(t).segment<2>(2)})}}});
        }
    return out;
}

json lanes_json(const board& b)
{
    json out = json::array();
    for (const face_lanes& fl : b.lanes)
        for (const lane& l : fl.lanes) {
            json pts = json::array();
            for (const vec2& p : l.points) pts.push_back(pt(p));
            out.push_back({{"face", l.face}, {"family", l.family}, {"value", l.value}, {"points", pts}});
        }
    return out;
}

// Which net uses each node: -1 if none.
std::vector<int> node_nets(const solution& s)
{
    std::vector<int> out(s.b.graph.nodes.size(), -1);
    for (int n = 0; n < static_cast<int>(s.routes.nets.size()); ++n)
        for (const int e : s.routes.nets[n].edges) out[s.b.graph.edges[e].a] = out[s.b.graph.edges[e].b] = n;
    return out;
}

// The net's tree split into chains between pads, branch points and leaves; each chain lists its
// holes in the order the cable passes them.
json hole_paths(const routing_graph& g, const std::vector<int>& edges)
{
    std::map<int, std::vector<int>> incident;  // node -> used edges
    for (const int i : edges) {
        incident[g.edges[i].a].push_back(i);
        incident[g.edges[i].b].push_back(i);
    }
    const auto is_stop = [&](int v) {
        return incident[v].size() != 2 || g.nodes[v].kind == node_kind::led_pad ||
               g.nodes[v].kind == node_kind::battery_pad;
    };
    std::set<int> walked;
    json out = json::array();
    for (const auto& [start, around] : incident) {
        if (!is_stop(start)) continue;
        for (const int first : around) {
            if (walked.count(first)) continue;
            json path = json::array();
            if (g.nodes[start].kind == node_kind::hole) path.push_back(g.nodes[start].source_id);
            int v = start;
            int e = first;
            while (true) {
                walked.insert(e);
                v = g.edges[e].a == v ? g.edges[e].b : g.edges[e].a;
                const node& n = g.nodes[v];
                if (n.kind == node_kind::hole && (path.empty() || path.back() != n.source_id)) path.push_back(n.source_id);
                if (is_stop(v)) break;
                const auto& next = incident[v];
                e = next[0] == e ? next[1] : next[0];
            }
            if (!path.empty()) out.push_back(path);
        }
    }
    return out;
}

json nets_json(const solution& s)
{
    const routing_graph& g = s.b.graph;
    json out = json::array();
    for (const net_route& r : s.routes.nets) {
        json segs = json::array();
        double length = 0;
        for (const int i : r.edges) {
            const edge& e = g.edges[i];
            const node& a = g.nodes[e.a];
            const node& b = g.nodes[e.b];
            const bool sided = e.side != layer_side::none;
            length += e.length;
            segs.push_back({{"kind", kind_name(e.kind)},
                            {"side", sided ? json(side_name(e.side)) : json(nullptr)},
                            {"a", anchor(a.face, a.pos)},
                            {"b", anchor(b.face, b.pos)}});
        }
        out.push_back({{"name", r.net}, {"length", length}, {"holePaths", hole_paths(g, r.edges)}, {"segments", segs}});
    }
    return out;
}

// Names a node the way a person threading the board finds it.
std::string node_label(const board& b, int v)
{
    const node& n = b.graph.nodes[v];
    switch (n.kind) {
    case node_kind::led_pad:
    case node_kind::battery_pad:
        for (const part& pt : b.parts)
            for (std::size_t i = 0; i < pt.pad_nodes.size(); ++i)
                if (pt.pad_nodes[i] == v) return pt.id + " " + pt.pads[i].net + " pad";
        break;
    case node_kind::hole: return "hole " + std::to_string(n.source_id) + (n.side == layer_side::top ? " (top)" : " (underside)");
    case node_kind::pogo_end: {
        const pogo_pair& q = b.pogos[n.source_id];
        const std::vector<joint> joints = net_joints(b.net);
        int number = 1;  // joints are numbered within their kind
        for (int j = 0; j < q.seam; ++j) number += joints[j].hinge == joints[q.seam].hinge ? 1 : 0;
        const std::string joint = (joints[q.seam].hinge ? "hinge " : "seam ") + std::to_string(number);
        return joint + " pin " + std::to_string(q.index + 1) + (n.face == q.pin_face ? " (male)" : " (female)");
    }
    case node_kind::hinge_slot: return "hinge slot " + std::to_string(n.source_id);
    }
    return "node " + std::to_string(v);
}

json threading_json(const solution& s)
{
    const routing_graph& g = s.b.graph;
    json out = json::array();
    for (std::size_t n = 0; n < s.routes.nets.size(); ++n) {
        const net_plan plan = plan_threading(g, s.b.terminals[n], s.routes.nets[n]);
        json cables = json::array();
        for (const cable_plan& c : plan.cables) {
            json steps = json::array();
            for (const thread_step& st : c.steps) {
                const node& at = g.nodes[st.node];
                steps.push_back({{"action", action_name(st.action)},
                                 {"label", node_label(s.b, st.node)},
                                 {"at", anchor(at.face, at.pos)},
                                 {"side", st.side == layer_side::none ? json(nullptr) : json(side_name(st.side))},
                                 {"length", st.length}});
            }
            cables.push_back({{"length", c.length}, {"steps", steps}});
        }
        out.push_back({{"net", plan.net}, {"cables", cables}});
    }
    return out;
}

json verification_json(const verification& v)
{
    json nets = json::array();
    for (const net_check& c : v.nets)
        nets.push_back({{"name", c.net}, {"terminals", c.terminals}, {"reached", c.reached}, {"connected", c.connected}});
    return {{"ok", v.ok}, {"nets", nets}, {"shorts", v.shorts}, {"messages", v.messages}};
}

json stats_json(const solution& s)
{
    bool fallback = false;
    json notes = json::array();
    for (const face_lanes& fl : s.b.lanes)
        if (fl.method == lane_method::lattice_fallback) {
            fallback = true;
            notes.push_back("face " + std::to_string(fl.face) + " used the lattice fallback: " + fl.note);
        }
    if (!s.routes.converged)
        notes.push_back("router did not converge in " + std::to_string(s.routes.iterations) + " iterations");
    return {{"iterations", s.routes.iterations},
            {"fieldMethod", fallback ? "lattice-fallback" : "integrated"},
            {"notes", notes}};
}

}  // namespace

nlohmann::json result_json(const solution& s, const params& /*given*/)
{
    const board& b = s.b;
    const params& p = b.params;  // as given, with sizes the footprints decide
    const std::vector<int> used = node_nets(s);

    json faces = json::array();
    for (const face& f : b.net.faces) faces.push_back(face_json(f));

    // a cable may lie over a hole; only the ones it goes through are drilled
    std::vector<char> through_node(b.graph.nodes.size(), 0);
    for (const auto& r : s.routes.nets)
        for (const int e : r.edges)
            if (b.graph.edges[e].kind == edge_kind::through) through_node[b.graph.edges[e].a] = 1;
    json holes = json::array();
    for (std::size_t i = 0; i < b.holes.size(); ++i) {
        const hole_site& h = b.holes[i];
        const int net = std::max(used[h.top_node], used[h.bottom_node]);
        const bool through = through_node[h.top_node] || through_node[h.bottom_node];
        holes.push_back({{"id", i}, {"face", h.face}, {"pos", pt(h.pos)}, {"net", net_or_null(net, b.terminals)},
                         {"through", through}});
    }

    json slots = json::array();
    for (std::size_t i = 0; i < b.slots.size(); ++i) {
        const hinge_slot& sl = b.slots[i];
        const int net = std::max({used[sl.centre_top], used[sl.flap_top], used[sl.centre_bottom], used[sl.flap_bottom]});
        slots.push_back({{"id", i}, {"flap", sl.flap}, {"pos", pt(sl.pos)}, {"net", net_or_null(net, b.terminals)}});
    }

    json pogos = json::array();
    for (std::size_t i = 0; i < b.pogos.size(); ++i) {
        const pogo_pair& q = b.pogos[i];
        const int net = std::max(used[b.pogo_pin_nodes[i]], used[b.pogo_pad_nodes[i]]);
        pogos.push_back({{"id", i},
                         {"seam", q.seam},
                         {"connector", q.connector},
                         {"index", q.index},
                         {"pin", anchor(q.pin_face, q.pin)},
                         {"pad", anchor(q.pad_face, q.pad)},
                         {"pos3d", pt(q.meet)},
                         {"base3d", pt(q.base)},
                         {"riser", q.riser},
                         {"axisAngle", q.axis_angle},
                         {"net", net_or_null(net, b.terminals)}});
    }

    json connectors = json::array();
    for (std::size_t i = 0; i < b.connectors.size(); ++i) {
        const pogo_connector& c = b.connectors[i];
        json net_per_pin = json::array();
        for (const int k : c.pairs)
            net_per_pin.push_back(net_or_null(std::max(used[b.pogo_pin_nodes[k]], used[b.pogo_pad_nodes[k]]), b.terminals));
        const bool populated = std::any_of(net_per_pin.begin(), net_per_pin.end(), [](const json& n) { return !n.is_null(); });
        connectors.push_back({{"id", i},
                              {"seam", c.seam},
                              {"pins", c.pins},
                              {"male", {{"face", c.pin_face}, {"pos", pt(c.male_centre)}, {"dir", pt(c.male_dir)}}},
                              {"female", {{"face", c.pad_face}, {"pos", pt(c.female_centre)}, {"dir", pt(c.female_dir)}}},
                              {"length", c.length},
                              {"width", p.pogoHousingWidth},
                              {"magnetDiameter", p.pogoMagnetDiameter},
                              {"standoff", p.pogoStandoff},
                              {"pairs", c.pairs},
                              {"pinNets", net_per_pin},
                              {"used", populated}});
    }

    json parts = json::array();
    for (const part& pt_ : b.parts) {
        json pads = json::array();
        for (const part_pad& pad : pt_.pads)
            pads.push_back({{"net", pad.net}, {"pos", pt(pad.pos)}, {"size", pt(pad.size)}, {"round", pad.round}});
        parts.push_back({{"id", pt_.id},
                         {"kind", pt_.kind == part_kind::led ? "led" : "battery"},
                         {"face", pt_.face},
                         {"pos", pt(pt_.pos)},
                         {"footprint", pt_.footprint},
                         {"axis", pt(pt_.axis)},
                         {"body", pt(pt_.body)},
                         {"pads", pads}});
    }

    return {{"version", 1},
            {"params", p},
            {"faces", faces},
            {"field", field_json(b)},
            {"lanes", lanes_json(b)},
            {"holes", holes},
            {"hingeSlots", slots},
            {"pogoPairs", pogos},
            {"pogoConnectors", connectors},
            {"components", parts},
            {"nets", nets_json(s)},
            {"threading", threading_json(s)},
            {"verification", verification_json(s.check)},
            {"stats", stats_json(s)}};
}

}  // namespace chitri
