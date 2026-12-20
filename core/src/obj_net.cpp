#include "chitri/net.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <Eigen/Geometry>

namespace chitri {

namespace {

struct mesh {
    std::vector<vec3> vertices;
    std::vector<std::vector<int>> faces;  // vertex indices, CCW seen from outside
};

[[noreturn]] void fail(const std::string& path, int line, const std::string& what)
{
    throw std::runtime_error{path + ":" + std::to_string(line) + ": " + what};
}

// One f token: v, v/vt, v//vn or v/vt/vn, 1-based or negative from the end.
int vertex_index(const std::string& token, int vertex_count, const std::string& path, int line)
{
    const std::string head = token.substr(0, token.find('/'));
    std::size_t used = 0;
    int i = 0;
    try {
        i = std::stoi(head, &used);
    } catch (const std::exception&) {
        fail(path, line, "bad vertex index '" + token + "'");
    }
    if (used != head.size()) fail(path, line, "bad vertex index '" + token + "'");
    const int k = i < 0 ? vertex_count + i : i - 1;
    if (i == 0 || k < 0 || k >= vertex_count) fail(path, line, "vertex index out of range '" + token + "'");
    return k;
}

mesh read_obj(const std::string& path, double scale)
{
    std::ifstream in{path};
    if (!in) throw std::runtime_error{"cannot read " + path};
    mesh m;
    std::string text;
    for (int line = 1; std::getline(in, text); ++line) {
        std::istringstream row{text};
        std::string tag;
        if (!(row >> tag)) continue;
        if (tag == "v") {
            vec3 p;
            if (!(row >> p.x() >> p.y() >> p.z())) fail(path, line, "bad vertex");
            m.vertices.push_back(p * scale);
        } else if (tag == "f") {
            std::vector<int> f;
            for (std::string token; row >> token;)
                f.push_back(vertex_index(token, static_cast<int>(m.vertices.size()), path, line));
            if (f.size() < 3) fail(path, line, "face needs at least three corners");
            m.faces.push_back(std::move(f));
        }
    }
    if (m.faces.empty()) throw std::runtime_error{path + ": no faces"};
    return m;
}

// Newell's normal: length is twice the polygon's area.
vec3 area_normal(const mesh& m, const std::vector<int>& f)
{
    vec3 n = vec3::Zero();
    for (std::size_t k = 0; k < f.size(); ++k) n += m.vertices[f[k]].cross(m.vertices[f[(k + 1) % f.size()]]);
    return n;
}

void check_faces(const mesh& m, double tol, const std::string& path)
{
    for (std::size_t i = 0; i < m.faces.size(); ++i) {
        const std::vector<int>& f = m.faces[i];
        const std::string name = path + ": face " + std::to_string(i + 1);
        const vec3 n = area_normal(m, f);
        if (n.norm() < tol * tol) throw std::runtime_error{name + " has no area"};
        const vec3 u = n.normalized();
        const int count = static_cast<int>(f.size());
        for (int k = 0; k < count; ++k) {
            const vec3& a = m.vertices[f[k]];
            const vec3& b = m.vertices[f[(k + 1) % count]];
            const vec3& c = m.vertices[f[(k + 2) % count]];
            if (std::abs(u.dot(a - m.vertices[f[0]])) > tol) throw std::runtime_error{name + " is not planar"};
            if (u.dot((b - a).cross(c - b)) <= tol * tol) throw std::runtime_error{name + " is not convex"};
        }
    }
}

using edge_map = std::map<std::pair<int, int>, std::pair<int, int>>;  // directed edge -> face, side

edge_map edges_of(const mesh& m, const std::string& path)
{
    edge_map out;
    for (int i = 0; i < static_cast<int>(m.faces.size()); ++i) {
        const std::vector<int>& f = m.faces[i];
        for (int k = 0; k < static_cast<int>(f.size()); ++k) {
            const std::pair<int, int> e{f[k], f[(k + 1) % f.size()]};
            if (!out.emplace(e, std::pair{i, k}).second)
                throw std::runtime_error{path + ": edge used twice the same way; faces must all be CCW seen from outside"};
        }
    }
    for (const auto& entry : out)
        if (!out.count({entry.first.second, entry.first.first})) throw std::runtime_error{path + ": mesh is not closed"};
    return out;
}

double signed_volume(const mesh& m)
{
    double v = 0;
    for (const std::vector<int>& f : m.faces)
        for (std::size_t k = 1; k + 1 < f.size(); ++k)
            v += m.vertices[f[0]].dot(m.vertices[f[k]].cross(m.vertices[f[k + 1]])) / 6;
    return v;
}

// Rotation taking the frame (x along edge, y = normal x edge, normal) to the matching flat frame.
Eigen::Matrix3d frame(const vec3& edge, const vec3& normal)
{
    const vec3 x = edge.normalized();
    const vec3 z = normal.normalized();
    Eigen::Matrix3d out;
    out << x, z.cross(x), z;
    return out;
}

vec3 lift(const vec2& p) { return {p.x(), p.y(), 0}; }

double cross2(const vec2& a, const vec2& b) { return a.x() * b.y() - a.y() * b.x(); }

// Convex tiles overlap unless an edge of one has the other wholly on its outside; touching is allowed.
bool tiles_overlap(const face& a, const face& b, double tol)
{
    const auto separated = [tol](const face& x, const face& y) {
        for (int k = 0; k < x.corners(); ++k) {
            const vec2 e = (x.flat[(k + 1) % x.corners()] - x.flat[k]).normalized();
            if (std::all_of(y.flat.begin(), y.flat.end(), [&](const vec2& q) { return cross2(e, q - x.flat[k]) <= tol; }))
                return true;
        }
        return false;
    };
    return !separated(a, b) && !separated(b, a);
}

// Signed turn about the child's hinge line, flat to folded relative to its parent.
double fold_angle_of(const face& child, const face& parent)
{
    const int s = *child.hinge_side;
    const vec3 u = lift(child.flat[(s + 1) % child.corners()] - child.flat[s]).normalized();
    const vec3 w = vec3::UnitZ().cross(u);
    const vec3 turned = parent.rotation.transpose() * child.rotation * w;
    return std::atan2(turned.z(), turned.dot(w));
}

}  // namespace

net load_obj_net(const std::string& path, double scale)
{
    if (!(scale > 0)) throw std::runtime_error{"scale must be positive"};
    const mesh m = read_obj(path, scale);
    double extent = 0;
    for (const vec3& p : m.vertices) extent = std::max(extent, (p - m.vertices.front()).norm());
    const double tol = 1e-7 * extent;
    check_faces(m, tol, path);
    const edge_map edges = edges_of(m, path);
    if (signed_volume(m) <= 0) throw std::runtime_error{path + ": faces must be CCW seen from outside"};

    const int count = static_cast<int>(m.faces.size());
    int root = 0;
    for (int i = 1; i < count; ++i)
        if (area_normal(m, m.faces[i]).norm() > area_normal(m, m.faces[root]).norm() + tol * tol) root = i;

    // breadth-first tree; faces are renumbered in visiting order so the root is 0
    std::vector<int> order{root};
    std::vector<int> id_of(count, -1);
    std::vector<int> parent_of(count, -1);
    std::vector<int> hinge_of(count, -1);  // side of each face shared with its parent
    std::vector<int> depth(count, 0);
    id_of[root] = 0;
    for (std::size_t head = 0; head < order.size(); ++head) {
        const int f = order[head];
        const std::vector<int>& vs = m.faces[f];
        for (std::size_t k = 0; k < vs.size(); ++k) {
            const auto [g, s] = edges.at({vs[(k + 1) % vs.size()], vs[k]});
            if (id_of[g] >= 0) continue;
            id_of[g] = static_cast<int>(order.size());
            parent_of[g] = f;
            hinge_of[g] = s;
            depth[g] = depth[f] + 1;
            order.push_back(g);
        }
    }
    if (static_cast<int>(order.size()) != count) throw std::runtime_error{path + ": mesh is not connected"};

    // folded frame: the root's corner 0 at the origin, its first side along x, its outside up
    const std::vector<int>& rv = m.faces[root];
    const vec3 origin = m.vertices[rv[0]];
    const Eigen::Matrix3d to_root =
        frame(m.vertices[rv[1]] - origin, area_normal(m, rv)).transpose();
    const auto placed = [&](int v) -> vec3 { return to_root * (m.vertices[v] - origin); };

    net out;
    out.faces.resize(count);
    for (int i = 0; i < count; ++i) {
        const int g = order[i];
        const std::vector<int>& vs = m.faces[g];
        const int n = static_cast<int>(vs.size());
        face& f = out.faces[i];
        f.id = i;
        f.role = i == 0 ? face_role::centre : face_role::flap;
        for (int k = 0; k < n; ++k) {
            const auto [h, s] = edges.at({vs[(k + 1) % n], vs[k]});
            const bool tree = (h == parent_of[g] && k == hinge_of[g]) || (parent_of[h] == g && s == hinge_of[h]);
            f.sides.push_back({tree ? side_kind::hinge : side_kind::seam, id_of[h], s});
            f.folded.push_back(placed(vs[k]));
        }
        if (i == 0) {
            for (const vec3& p : f.folded) f.flat.push_back(p.head<2>());
            continue;
        }
        const face& parent = out.faces[id_of[parent_of[g]]];
        f.parent = parent.id;
        const int hs = hinge_of[g];
        f.hinge_side = hs;
        // the hinge lies where the parent already put it; turn the face about it into the sheet
        const int ps = f.sides[hs].partner_side;
        const vec2 a = parent.flat[(ps + 1) % parent.corners()];
        const vec2 b = parent.flat[ps];
        const vec3& a3 = f.folded[hs];
        const vec3& b3 = f.folded[(hs + 1) % n];
        const Eigen::Matrix3d to_flat = frame(lift(b - a), vec3::UnitZ()) *
                                        frame(b3 - a3, to_root * area_normal(m, vs)).transpose();
        for (const vec3& p : f.folded) f.flat.push_back((to_flat * (p - a3)).head<2>() + a);
        f.flat[hs] = a;
        f.flat[(hs + 1) % n] = b;
        f.rotation = to_flat.transpose();
        f.offset = a3 - f.rotation * lift(a);
        f.fold_angle = fold_angle_of(f, parent);
        out.hinges.push_back({parent.id, ps, f.id, hs});
    }

    for (int i = 0; i < count; ++i)
        for (int j = i + 1; j < count; ++j)
            if (tiles_overlap(out.faces[i], out.faces[j], tol))
                throw std::runtime_error{path + ": faces " + std::to_string(i) + " and " + std::to_string(j) +
                                         " overlap when unfolded"};

    for (const face& f : out.faces)
        for (int k = 0; k < f.corners(); ++k) {
            const face_side& s = f.sides[k];
            if (s.kind == side_kind::seam && std::pair{f.id, k} < std::pair{s.partner_face, s.partner_side})
                out.seams.push_back({f.id, k, s.partner_face, s.partner_side});
        }

    for (int i = 1; i < count; ++i) out.fold_order.push_back(i);
    std::stable_sort(out.fold_order.begin(), out.fold_order.end(),
                     [&](int x, int y) { return depth[order[x]] > depth[order[y]]; });
    return out;
}

}  // namespace chitri
