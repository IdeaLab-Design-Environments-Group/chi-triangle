#ifndef CHITRI_FOOTPRINT_HPP
#define CHITRI_FOOTPRINT_HPP

#include <array>
#include <string>
#include <string_view>
#include <vector>

#include "chitri/net.hpp"

// Part sizes read from KiCad footprints of the fab library, in mm, y up.
namespace chitri {

struct footprint_pad {
    std::string name;
    vec2 pos{vec2::Zero()};
    vec2 size{vec2::Zero()};  // unrotated pad width, height
    bool round{};             // circle pad, diameter size.x()
};

struct footprint_info {
    std::string name;
    std::vector<footprint_pad> pads;
    vec2 courtyard{vec2::Zero()};  // width, height of the F.CrtYd extent

    // First pad with this name; throws std::out_of_range if there is none.
    const footprint_pad& pad(std::string_view pad_name) const;
};

// Reads <dir>/<name>.kicad_mod; throws std::runtime_error if it is missing or unreadable.
footprint_info load_footprint(const std::string& dir, const std::string& name);

struct parts_library {
    footprint_info led;
    footprint_info battery;
    std::array<footprint_info, 4> connectors;  // pin headers with 2 to 5 pins
    double connector_pitch{};                  // pin spacing shared by every header

    const footprint_info& connector(int pins) const;
};

// LED_1206, the CR2032 holder and 2.54 mm pin headers; throws if the headers disagree on pitch.
parts_library load_parts_library(const std::string& dir);

// The footprints/fab folder of this repository.
std::string default_footprint_dir();

}  // namespace chitri

#endif  // CHITRI_FOOTPRINT_HPP
