#ifndef CHITOS_KICAD_HPP
#define CHITOS_KICAD_HPP

#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

// Reads KiCad footprint pads (only pads) into inches with y up, outlines as SVG paths.
// np_thru_hole pads are kept as mechanical holes with no copper layer.
namespace kicad {

struct sexp;
using sexp_list = std::vector<sexp>;

struct atom {
    std::string text;
};
struct quoted {
    std::string text;
};

struct sexp {
    std::variant<atom, quoted, sexp_list> value;
};

class parse_error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

sexp parse(std::string_view src);

// Atom or string contents, empty for a list.
std::string text(const sexp& s);

// The value as a float, 0 if it does not read as one.
double num(const sexp& s);

// The whole text as a float, or nothing.
std::optional<double> parse_float(std::string_view s);

// Args of the direct child headed by name, e.g. (at 1 2) gives [1, 2]. Missing reads as empty.
sexp_list named(const sexp_list& items, std::string_view name);

// The whole direct child headed by name, head included.
std::optional<sexp_list> child(const sexp_list& items, std::string_view name);

// The top-level list's items, empty if the document is not a list.
sexp_list top_items(const sexp& doc);

using point = std::pair<double, double>;
using poly = std::vector<point>;
using shape = std::vector<poly>;

shape rectangle(double w, double h);
shape circle(double r);
shape trapezoid(double w, double h, double dx, double dy);
shape round_rect(double w, double h, double rratio);
shape rotate_shape(shape s, double deg);

// Chords to sweep `sweep` rad at radius r within the chord tolerance, at least min_steps.
int arc_steps(int min_steps, double r, double sweep);

// Shortest text that round-trips the value snapped to a 1e-6 inch grid.
std::string fmt(double v);

std::string path_d(const shape& s);

struct drill {
    double diameter{};
    std::string start_layer;
    std::string end_layer;
    bool plated{};
};

struct pad {
    std::string shape;  // SVG path, inches, about the pad's own origin
    point pos;          // where that origin sits in the footprint, inches, y up
    std::vector<std::string> layers;
    int index{};  // order of first appearance, 1-based
    std::optional<drill> hole;
};

using named_pad = std::pair<std::string, pad>;
using footprint = std::vector<named_pad>;

std::vector<std::string> convert_layers(const std::vector<std::string>& layers);

footprint of_string(std::string_view src);
footprint of_file(const std::string& path);

std::string read_file(const std::string& path);

}  // namespace kicad

#endif  // CHITOS_KICAD_HPP
