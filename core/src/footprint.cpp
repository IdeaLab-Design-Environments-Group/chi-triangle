#include "chitri/footprint.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>

#include "kicad.hpp"

namespace chitri {

namespace {

constexpr int first_header_pins = 2;

std::string header_name(int pins)
{
    return "PinHeader_01x0" + std::to_string(pins) + "_P2.54mm_Horizontal_SMD";
}

// KiCad's y points down; flip it so footprints read the same way up as the flat net.
vec2 xy(const kicad::sexp_list& args)
{
    if (args.size() < 2) return vec2::Zero();
    return {kicad::num(args[0]), -kicad::num(args[1])};
}

bool on_courtyard(const kicad::sexp_list& item)
{
    const auto layer = kicad::named(item, "layer");
    return !layer.empty() && kicad::text(layer[0]) == "F.CrtYd";
}

struct extent {
    vec2 lo{vec2::Constant(std::numeric_limits<double>::infinity())};
    vec2 hi{vec2::Constant(-std::numeric_limits<double>::infinity())};
    void add(const vec2& p)
    {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
    }
    bool empty() const { return lo.x() > hi.x(); }
};

void add_courtyard_item(const kicad::sexp_list& item, extent& e)
{
    const std::string head = kicad::text(item[0]);
    if (head == "fp_circle") {
        const vec2 c = xy(kicad::named(item, "center"));
        const double r = (xy(kicad::named(item, "end")) - c).norm();
        e.add(c - vec2(r, r));
        e.add(c + vec2(r, r));
        return;
    }
    for (const char* key : {"start", "mid", "end"})
        if (const auto args = kicad::named(item, key); args.size() >= 2) e.add(xy(args));
    if (const auto pts = kicad::child(item, "pts"))
        for (std::size_t i = 1; i < pts->size(); ++i)
            if (const auto* p = std::get_if<kicad::sexp_list>(&(*pts)[i].value); p && kicad::text((*p)[0]) == "xy")
                e.add(xy({p->begin() + 1, p->end()}));
}

}  // namespace

const footprint_pad& footprint_info::pad(std::string_view pad_name) const
{
    for (const footprint_pad& p : pads)
        if (p.name == pad_name) return p;
    throw std::out_of_range(name + " has no pad " + std::string(pad_name));
}

footprint_info load_footprint(const std::string& dir, const std::string& name)
{
    const std::string path = dir + "/" + name + ".kicad_mod";
    if (!std::ifstream(path)) throw std::runtime_error("footprint not found: " + path);
    footprint_info fp;
    fp.name = name;
    extent court;
    for (const kicad::sexp& s : kicad::top_items(kicad::parse(kicad::read_file(path)))) {
        const auto* item = std::get_if<kicad::sexp_list>(&s.value);
        if (item == nullptr || item->empty()) continue;
        const std::string head = kicad::text((*item)[0]);
        if (head == "pad" && item->size() > 1) {
            footprint_pad p;
            p.name = kicad::text((*item)[1]);
            p.pos = xy(kicad::named(*item, "at"));
            p.round = item->size() > 3 && kicad::text((*item)[3]) == "circle";
            const auto size = kicad::named(*item, "size");
            if (size.size() >= 2) p.size = {kicad::num(size[0]), kicad::num(size[1])};
            fp.pads.push_back(p);
        } else if (head.rfind("fp_", 0) == 0 && on_courtyard(*item)) {
            add_courtyard_item(*item, court);
        }
    }
    if (!court.empty()) fp.courtyard = court.hi - court.lo;
    return fp;
}

const footprint_info& parts_library::connector(int pins) const
{
    return connectors.at(static_cast<std::size_t>(pins - first_header_pins));
}

parts_library load_parts_library(const std::string& dir)
{
    parts_library lib;
    lib.led = load_footprint(dir, "LED_1206");
    lib.battery = load_footprint(dir, "Battery-Holder_Coin-Cell_CR2032_Linx_BAT-HLD-001");
    for (std::size_t i = 0; i < lib.connectors.size(); ++i) {
        const int pins = first_header_pins + static_cast<int>(i);
        lib.connectors[i] = load_footprint(dir, header_name(pins));
        const footprint_info& h = lib.connectors[i];
        const double pitch = (h.pad("2").pos - h.pad("1").pos).norm();
        if (i == 0) lib.connector_pitch = pitch;
        else if (std::abs(pitch - lib.connector_pitch) > 1e-9)
            throw std::runtime_error(h.name + " pitch differs from the other pin headers");
    }
    return lib;
}

std::string default_footprint_dir() { return CHITRI_FOOTPRINT_DIR; }

}  // namespace chitri
