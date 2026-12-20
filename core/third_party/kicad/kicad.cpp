#include "kicad.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>

namespace kicad {

namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double mm_per_inch = 25.4;
constexpr double scale = 1.0 / mm_per_inch;

// Max sagitta 5um, well below cutter and screen resolution.
constexpr double chord_tolerance = 0.005 / mm_per_inch;

// A divisor because dividing by 1e6 gives the same double as the decimal literal.
constexpr double coordinate_grid = 1e6;

constexpr int min_quarter_steps = 4;
constexpr int max_float_digits = 17;

class reader {
public:
    explicit reader(std::string_view src) : src_{src} {}

    sexp document()
    {
        sexp e = expr();
        skip_ws();
        return e;
    }

private:
    std::string_view src_;
    std::size_t pos_{0};

    bool at_end() const { return pos_ >= src_.size(); }
    char peek() const { return at_end() ? '\0' : src_[pos_]; }

    static bool is_ws(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

    void skip_ws()
    {
        while (!at_end() && is_ws(peek())) ++pos_;
    }

    sexp expr()
    {
        skip_ws();
        if (at_end()) throw parse_error{"unexpected end of input"};
        if (peek() == '(') return list();
        return peek() == '"' ? quoted_string() : bare_atom();
    }

    sexp list()
    {
        ++pos_;
        sexp_list items;
        for (;;) {
            skip_ws();
            if (at_end()) throw parse_error{"unterminated list"};
            if (peek() == ')') {
                ++pos_;
                return sexp{std::move(items)};
            }
            items.push_back(expr());
        }
    }

    sexp bare_atom()
    {
        std::string out;
        while (!at_end()) {
            const char c = peek();
            if (is_ws(c) || c == '(' || c == ')' || c == '"') break;
            ++pos_;
            if (c == '\\') {
                if (!at_end()) out += src_[pos_++];
            } else {
                out += c;
            }
        }
        return sexp{atom{std::move(out)}};
    }

    static char unescape(char c)
    {
        switch (c) {
        case 'r': return '\r';
        case 'n': return '\n';
        case 't': return '\t';
        case 'f': return '\f';
        case 'b': return '\b';
        default: return c;
        }
    }

    sexp quoted_string()
    {
        ++pos_;
        std::string out;
        for (;;) {
            if (at_end()) throw parse_error{"unterminated string literal"};
            const char c = src_[pos_++];
            if (c == '"') return sexp{quoted{std::move(out)}};
            if (c == '\\') {
                if (!at_end()) out += unescape(src_[pos_++]);
            } else {
                out += c;
            }
        }
    }
};

const sexp_list* as_list(const sexp& s) { return std::get_if<sexp_list>(&s.value); }

// Same as OCaml's int_of_string_opt for the decimal pad names KiCad uses.
std::optional<long long> parse_int(std::string_view s)
{
    std::size_t i = 0;
    bool negative = false;
    if (i < s.size() && (s[i] == '-' || s[i] == '+')) negative = s[i++] == '-';
    if (i >= s.size() || s[i] < '0' || s[i] > '9') return std::nullopt;
    long long value = 0;
    for (; i < s.size(); ++i) {
        const char c = s[i];
        if (c == '_') continue;
        if (c < '0' || c > '9') return std::nullopt;
        const int digit = c - '0';
        if (value > (LLONG_MAX - digit) / 10) return std::nullopt;
        value = value * 10 + digit;
    }
    return negative ? -value : value;
}

shape close_ring(poly pts)
{
    if (!pts.empty()) pts.push_back(pts.front());
    return {std::move(pts)};
}

shape custom_outline(const sexp_list& items)
{
    // The outline lives in the first primitive's polygon point list.
    const auto primitives = child(items, "primitives");
    if (!primitives || primitives->size() < 2) return {};
    const sexp_list* prim = as_list((*primitives)[1]);
    if (prim == nullptr) return {};
    const auto pts = child(*prim, "pts");
    if (!pts || pts->empty()) return {};
    poly out;
    for (std::size_t i = 1; i < pts->size(); ++i) {
        const sexp_list* xy = as_list((*pts)[i]);
        if (xy == nullptr || xy->size() < 3) continue;
        out.emplace_back(num((*xy)[1]) * scale, -(num((*xy)[2]) * scale));
    }
    return {std::move(out)};
}

shape pad_geometry(const std::string& kind, const sexp_list& items)
{
    std::vector<double> size;
    for (const sexp& s : named(items, "size")) size.push_back(num(s) * scale);
    const double w = size.empty() ? 0.0 : size[0];
    const double h = size.size() > 1 ? size[1] : w;

    if (kind == "rect") return rectangle(w, h);
    if (kind == "roundrect") {
        const sexp_list r = named(items, "roundrect_rratio");
        return round_rect(w, h, r.empty() ? 0.0 : num(r[0]));
    }
    if (kind == "trapezoid") {
        const sexp_list d = named(items, "rect_delta");
        const bool has = d.size() >= 2;
        return trapezoid(w, h, has ? num(d[0]) * scale : 0.0, has ? num(d[1]) * scale : 0.0);
    }
    if (kind == "circle") return circle(w / 2.0);
    if (kind == "oval") return round_rect(w, h, 1.0);
    if (kind == "custom") return custom_outline(items);
    std::cerr << "kicad: unhandled pad shape " << kind << '\n';
    return {};
}

struct pad_group {
    std::string name;
    std::vector<pad> pads;
};

void push(std::vector<pad_group>& groups, const std::string& name, pad p)
{
    const auto it = std::find_if(groups.begin(), groups.end(),
                                 [&](const pad_group& g) { return g.name == name; });
    if (it != groups.end())
        it->pads.push_back(std::move(p));
    else
        groups.push_back({name, {std::move(p)}});
}

void read_pad(std::vector<pad_group>& groups, const sexp_list& items)
{
    const std::string kind = text(items[2]);
    const bool hole_only = kind == "np_thru_hole";
    if (kind != "smd" && kind != "thru_hole" && !hole_only) return;

    const std::string name = text(items[1]);
    const sexp_list at_raw = named(items, "at");
    const point at = at_raw.size() >= 2
                         ? point{num(at_raw[0]) * scale, -(num(at_raw[1]) * scale)}
                         : point{0.0, 0.0};
    const double rotate = at_raw.size() >= 3 ? num(at_raw[2]) : 0.0;

    // A mechanical hole carries no copper, which is what marks it as not a terminal.
    std::vector<std::string> layers;
    if (hole_only) {
        layers = {"outline", "Thru.Hole"};
    } else {
        for (const sexp& l : named(items, "layers")) layers.push_back(text(l));
        layers = convert_layers(layers);
    }

    const shape geometry = rotate_shape(pad_geometry(text(items[3]), items), rotate);

    const auto drill_line = child(items, "drill");
    std::optional<drill> hole;
    if (drill_line && drill_line->size() >= 2) {
        const std::string d = text((*drill_line)[1]);
        if (d != "oval" && parse_float(d))
            hole = drill{num((*drill_line)[1]) * scale, "F.Cu", "B.Cu", true};
        // an oval drill is a slot, emitted as its own cut outline
        if (d == "oval" && drill_line->size() >= 4) {
            const shape slot = rotate_shape(
                round_rect(num((*drill_line)[2]) * scale, num((*drill_line)[3]) * scale, 1.0),
                rotate);
            push(groups, name + "_plated_cut",
                 pad{path_d(slot), at, {"outline", "Thru.Hole"}, 0, std::nullopt});
        }
    }
    push(groups, name, pad{path_d(geometry), at, std::move(layers), 0, std::move(hole)});
}

// Numbered pads in pin order, then unnamed ones in declaration order.
bool pin_order(const named_pad& a, const named_pad& b)
{
    const auto x = parse_int(a.first);
    const auto y = parse_int(b.first);
    if (x && y) return *x < *y;
    return x.has_value() && !y.has_value();
}

}  // namespace

sexp parse(std::string_view src) { return reader{src}.document(); }

std::string text(const sexp& s)
{
    if (const auto* a = std::get_if<atom>(&s.value)) return a->text;
    if (const auto* q = std::get_if<quoted>(&s.value)) return q->text;
    return "";
}

std::optional<double> parse_float(std::string_view s)
{
    std::string digits;
    for (const char c : s)
        if (c != '_') digits += c;
    if (digits.empty()) return std::nullopt;
    char* end = nullptr;
    const double v = std::strtod(digits.c_str(), &end);
    if (end != digits.c_str() + digits.size()) return std::nullopt;
    return v;
}

double num(const sexp& s) { return parse_float(text(s)).value_or(0.0); }

std::optional<sexp_list> child(const sexp_list& items, std::string_view name)
{
    for (const sexp& e : items) {
        const sexp_list* l = as_list(e);
        if (l != nullptr && !l->empty() && text(l->front()) == name) return *l;
    }
    return std::nullopt;
}

sexp_list named(const sexp_list& items, std::string_view name)
{
    auto found = child(items, name);
    if (!found) return {};
    found->erase(found->begin());
    return std::move(*found);
}

sexp_list top_items(const sexp& doc)
{
    const sexp_list* l = as_list(doc);
    return l != nullptr ? *l : sexp_list{};
}

shape rectangle(double w, double h)
{
    return {{{-w / 2, h / 2}, {w / 2, h / 2}, {w / 2, -h / 2}, {-w / 2, -h / 2}, {-w / 2, h / 2}}};
}

int arc_steps(int min_steps, double r, double sweep)
{
    if (r <= 0) return min_steps;
    const double ratio = chord_tolerance / r;
    if (ratio >= 2) return min_steps;  // tolerance swallows the whole circle
    const double theta_max = 2 * std::acos(1 - ratio);
    return std::max(min_steps, static_cast<int>(std::ceil(sweep / theta_max)));
}

// Tessellated per quarter, so there is a vertex on each axis and the bounding box is exact.
shape circle(double r)
{
    const int n = 4 * arc_steps(min_quarter_steps, r, pi / 2);
    poly pts;
    for (int i = 0; i < n; ++i) {
        const double theta = pi * 2 / n * i;
        pts.emplace_back(r * std::cos(theta), r * std::sin(theta));
    }
    return close_ring(std::move(pts));
}

// Corners per KiCad's TransformTrapezoidToPolygon; no vendored pad has a delta, so the sign is unverified.
shape trapezoid(double w, double h, double dx, double dy)
{
    const double hw = w / 2;
    const double hh = h / 2;
    const double ddx = dx / 2;
    const double ddy = dy / 2;
    return close_ring({{-hw + ddy, hh + ddx},
                       {hw - ddy, hh - ddx},
                       {hw + ddy, -hh + ddx},
                       {-hw - ddy, -hh - ddx}});
}

// Corner radius is rratio of the shorter side; 1 gives an oval.
shape round_rect(double w, double h, double rratio)
{
    const double radius = std::min(w, h) * rratio / 2;
    const int per_corner = arc_steps(min_quarter_steps, radius, pi / 2) + 1;
    poly pts;
    const auto corner = [&](double cx, double cy, auto f) {
        for (int i = 0; i < per_corner; ++i) {
            const double a = pi / 2 * i / (per_corner - 1);
            pts.push_back(f(cx, cy, a));
        }
    };
    corner(-w / 2 + radius, -h / 2 + radius, [&](double cx, double cy, double a) {
        return point{cx - radius * std::cos(a), cy - radius * std::sin(a)};
    });
    corner(w / 2 - radius, -h / 2 + radius, [&](double cx, double cy, double a) {
        return point{cx + radius * std::sin(a), cy - radius * std::cos(a)};
    });
    corner(w / 2 - radius, h / 2 - radius, [&](double cx, double cy, double a) {
        return point{cx + radius * std::cos(a), cy + radius * std::sin(a)};
    });
    corner(-w / 2 + radius, h / 2 - radius, [&](double cx, double cy, double a) {
        return point{cx - radius * std::sin(a), cy + radius * std::cos(a)};
    });
    return close_ring(std::move(pts));
}

shape rotate_shape(shape s, double deg)
{
    if (deg == 0) return s;
    const double d = deg / 180 * pi;
    for (poly& p : s)
        for (point& pt : p) {
            const auto [x, y] = pt;
            pt = {x * std::cos(d) - y * std::sin(d), y * std::cos(d) + x * std::sin(d)};
        }
    return s;
}

std::string fmt(double v)
{
    v = std::round(v * coordinate_grid) / coordinate_grid;
    if (v == 0) v = 0;
    char buf[64];
    for (int p = 1; p <= max_float_digits; ++p) {
        std::snprintf(buf, sizeof buf, "%.*g", p, v);
        if (std::strtod(buf, nullptr) == v) return buf;
    }
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return buf;
}

std::string path_d(const shape& s)
{
    std::string out;
    for (const poly& p : s)
        for (std::size_t i = 0; i < p.size(); ++i)
            out += (i == 0 ? "M " : "L ") + fmt(p[i].first) + ' ' + fmt(p[i].second) + ' ';
    return out;
}

std::vector<std::string> convert_layers(const std::vector<std::string>& layers)
{
    std::vector<std::string> out;
    for (const std::string& l : layers) {
        const auto dot = l.find('.');
        if (dot != std::string::npos && l.compare(0, dot, "*") == 0) {
            const std::string suffix = l.substr(dot + 1);
            out.push_back("F." + suffix);
            out.push_back("B." + suffix);
        } else {
            out.push_back(l);
        }
    }
    return out;
}

footprint of_string(std::string_view src)
{
    // repeated names (split pads, unnamed holes) keep the first and suffix the rest
    std::vector<pad_group> groups;
    for (const sexp& line : top_items(parse(src))) {
        const sexp_list* items = as_list(line);
        if (items != nullptr && items->size() >= 4 && text(items->front()) == "pad")
            read_pad(groups, *items);
    }

    footprint out;
    for (pad_group& g : groups) {
        if (g.pads.size() == 1) {
            out.emplace_back(g.name, std::move(g.pads.front()));
            continue;
        }
        for (std::size_t i = 0; i < g.pads.size(); ++i)
            out.emplace_back(i == 0 ? g.name : g.name + "_" + std::to_string(i),
                             std::move(g.pads[i]));
    }
    std::stable_sort(out.begin(), out.end(), pin_order);
    for (std::size_t i = 0; i < out.size(); ++i) out[i].second.index = static_cast<int>(i) + 1;
    return out;
}

std::string read_file(const std::string& path)
{
    std::ifstream in{path, std::ios::binary};
    if (!in) throw std::runtime_error{"cannot open " + path};
    std::ostringstream buf;
    buf << in.rdbuf();
    return buf.str();
}

footprint of_file(const std::string& path) { return of_string(read_file(path)); }

}  // namespace kicad
