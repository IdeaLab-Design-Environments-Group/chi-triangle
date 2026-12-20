#include <exception>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

#include "chitri/export.hpp"

namespace {

constexpr int usage_error = 2;
constexpr int json_indent = 1;

int usage()
{
    std::cerr << "usage: route [--mesh mesh.obj] [--params params.json] --out result.json\n";
    return usage_error;
}

}  // namespace

int main(int argc, char** argv)
{
    std::string mesh_path;
    std::string params_path;
    std::string out_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (i + 1 >= argc) return usage();
        if (arg == "--mesh") mesh_path = argv[++i];
        else if (arg == "--params") params_path = argv[++i];
        else if (arg == "--out") out_path = argv[++i];
        else return usage();
    }
    if (out_path.empty()) return usage();

    try {
        chitri::params p;
        if (!params_path.empty()) {
            std::ifstream in{params_path};
            if (!in) throw std::runtime_error{"cannot read " + params_path};
            nlohmann::json::parse(in).get_to(p);
        }
        chitri::net net = mesh_path.empty() ? chitri::make_tet_net(p.L) : chitri::load_obj_net(mesh_path);
        const chitri::solution s = chitri::solve(p, std::move(net));
        std::ofstream out{out_path};
        if (!out) throw std::runtime_error{"cannot write " + out_path};
        out << chitri::result_json(s, p).dump(json_indent) << '\n';
        std::cerr << "route: " << (s.check.ok ? "verified" : "NOT verified") << ", " << s.routes.iterations
                  << " iterations\n";
        return s.check.ok ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "route: " << e.what() << '\n';
        return 1;
    }
}
