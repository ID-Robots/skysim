// What stands above the scan's ground, as a light collision mesh: the triangles that rise from the
// ground grid, then edge collapse by quadric error (Garland and Heckbert 1997) with a hard limit
// on how far any source vertex may end up from the result. See scan_cook.h.
#include <algorithm>
#include <limits>
#include <queue>

#include "scan_cook.h"

namespace skysim::cooker {

namespace {

constexpr double kStandsM = 0.5; // a thing at least this high above the ground is solid
constexpr double kFootM = 0.15;  // ... and its steep sides are followed down to here

// The sum of squared distances to a set of weighted planes, about a local origin.
struct Quadric {
    double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0, x = 0, y = 0, z = 0, c = 0;

    void plane(const Vec3 &n, const Vec3 &at, double weight) {
        const double d = -dot(n, at);
        xx += weight * n.x * n.x;
        xy += weight * n.x * n.y;
        xz += weight * n.x * n.z;
        yy += weight * n.y * n.y;
        yz += weight * n.y * n.z;
        zz += weight * n.z * n.z;
        x += weight * n.x * d;
        y += weight * n.y * d;
        z += weight * n.z * d;
        c += weight * d * d;
    }
    void add(const Quadric &o) {
        xx += o.xx;
        xy += o.xy;
        xz += o.xz;
        yy += o.yy;
        yz += o.yz;
        zz += o.zz;
        x += o.x;
        y += o.y;
        z += o.z;
        c += o.c;
    }
    double at(const Vec3 &p) const {
        return p.x * (xx * p.x + 2.0 * (xy * p.y + xz * p.z + x)) + p.y * (yy * p.y + 2.0 * (yz * p.z + y)) +
               p.z * (zz * p.z + 2.0 * z) + c;
    }
    // The point of least error, held to `near` where the planes leave it free (on a flat face
    // anywhere in the face, on an edge anywhere along the edge).
    Vec3 best(const Vec3 &near) const {
        const double hold = 1e-3 * (xx + yy + zz) + 1e-12;
        const double a = xx + hold, d = yy + hold, f = zz + hold;
        const Vec3 rhs{hold * near.x - x, hold * near.y - y, hold * near.z - z};
        const double i = d * f - yz * yz, j = xz * yz - xy * f, k = xy * yz - xz * d;
        const double det = a * i + xy * j + xz * k; // positive: the matrix is positive definite
        return {(i * rhs.x + j * rhs.y + k * rhs.z) / det,
                (j * rhs.x + (a * f - xz * xz) * rhs.y + (xy * xz - a * yz) * rhs.z) / det,
                (k * rhs.x + (xy * xz - a * yz) * rhs.y + (a * d - xy * xy) * rhs.z) / det};
    }
};

// Squared distance from a point to a triangle (Ericson, Real-Time Collision Detection, 5.1.5).
double distance2(const Vec3 &p, const Vec3 &a, const Vec3 &b, const Vec3 &c) {
    const Vec3 ab = b - a, ac = c - a, ap = p - a;
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        return dot(ap, ap);
    }
    const Vec3 bp = p - b;
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        return dot(bp, bp);
    }
    const auto to = [&p](const Vec3 &q) {
        const Vec3 d = p - q;
        return dot(d, d);
    };
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        return to(a + ab * (d1 / (d1 - d3)));
    }
    const Vec3 cp = p - c;
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        return dot(cp, cp);
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        return to(a + ac * (d2 / (d2 - d6)));
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) {
        return to(b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    const double sum = va + vb + vc;
    return sum > 0.0 ? to(a + ab * (vb / sum) + ac * (vc / sum)) : dot(ap, ap);
}

// The mesh being simplified: triangles that die, vertices that take over their neighbours.
class Collapser {
  public:
    Collapser(const Mesh &mesh, double max_error)
        : limit2_(max_error * max_error), source_(mesh.verts), verts_(mesh.verts), tris_(mesh.tris),
          alive_(mesh.tris.size(), 1), around_(mesh.verts.size()), quadric_(mesh.verts.size()),
          version_(mesh.verts.size(), 0), held_(mesh.tris.size()) {
        for (uint32_t t = 0; t < tris_.size(); ++t) {
            for (const uint32_t v : tris_[t]) {
                around_[v].push_back(t);
            }
        }
        for (uint32_t v = 0; v < verts_.size(); ++v) {
            if (!around_[v].empty()) {
                held_[around_[v].front()].push_back(v);
            }
        }
        for (uint32_t t = 0; t < tris_.size(); ++t) {
            const Vec3 n = normal(tris_[t]);
            const double len = length(n);
            facing_.push_back(n);
            if (len <= 0.0) {
                continue;
            }
            Quadric q;
            q.plane(n * (1.0 / len), verts_[tris_[t][0]], len / 6.0); // a third of the area per corner
            for (int k = 0; k < 3; ++k) {
                const uint32_t a = tris_[t][k], b = tris_[t][(k + 1) % 3];
                quadric_[a].add(q);
                if (shared(a, b) == 1) { // an open edge: hold it with a plane upright on the face
                    const Vec3 edge = verts_[b] - verts_[a];
                    const Vec3 out = cross(edge, n);
                    if (length(out) > 0.0) {
                        Quadric rim;
                        rim.plane(out * (1.0 / length(out)), verts_[a], 0.5 * dot(edge, edge));
                        quadric_[a].add(rim);
                        quadric_[b].add(rim);
                    }
                }
            }
        }
    }

    Mesh run() {
        // An edge that could not go may be able to once its surroundings have changed: go round again
        // for as long as that takes away one triangle in a hundred.
        size_t before = 0;
        do {
            before = live();
            offer_all();
            while (!queue_.empty()) {
                const Edge e = queue_.top();
                queue_.pop();
                if (version_[e.a] == e.version_a && version_[e.b] == e.version_b) {
                    collapse(e.a, e.b);
                }
            }
        } while (before - live() > before / 100);
        Mesh out;
        std::vector<uint32_t> number(verts_.size(), UINT32_MAX);
        for (uint32_t t = 0; t < tris_.size(); ++t) {
            if (!alive_[t] || length(normal(tris_[t])) < 2e-6) { // under a square millimetre: a line
                continue;
            }
            Tri tri{};
            for (int k = 0; k < 3; ++k) {
                uint32_t &n = number[tris_[t][k]];
                if (n == UINT32_MAX) {
                    n = static_cast<uint32_t>(out.verts.size());
                    out.verts.push_back(verts_[tris_[t][k]]);
                }
                tri[k] = n;
            }
            out.tris.push_back(tri);
        }
        return out;
    }

  private:
    struct Edge {
        double cost;
        uint32_t a, b, version_a, version_b;
        bool operator<(const Edge &o) const { // the cheapest on top; ties by number, for one answer
            return cost != o.cost ? cost > o.cost : a != o.a ? a > o.a : b > o.b;
        }
    };

    Vec3 normal(const Tri &t) const {
        return cross(verts_[t[1]] - verts_[t[0]], verts_[t[2]] - verts_[t[0]]);
    }

    static bool has(const Tri &t, uint32_t v) { return t[0] == v || t[1] == v || t[2] == v; }

    int shared(uint32_t a, uint32_t b) const {
        int n = 0;
        for (const uint32_t t : around_[a]) {
            n += has(tris_[t], b);
        }
        return n;
    }

    Vec3 target(uint32_t a, uint32_t b, double *cost) const {
        Quadric q = quadric_[a];
        q.add(quadric_[b]);
        const Vec3 p = q.best((verts_[a] + verts_[b]) * 0.5);
        *cost = std::max(q.at(p), 0.0);
        return p;
    }

    size_t live() const { return static_cast<size_t>(std::count(alive_.begin(), alive_.end(), uint8_t{1})); }

    void offer_all() {
        for (uint32_t t = 0; t < tris_.size(); ++t) {
            for (int k = 0; k < 3 && alive_[t]; ++k) {
                const uint32_t a = tris_[t][k], b = tris_[t][(k + 1) % 3];
                if (a < b || shared(a, b) == 1) {
                    offer(a, b);
                }
            }
        }
    }

    void offer(uint32_t a, uint32_t b) {
        if (a > b) {
            std::swap(a, b);
        }
        Edge e{0.0, a, b, version_[a], version_[b]};
        target(a, b, &e.cost);
        queue_.push(e);
    }

    void neighbours(uint32_t v, std::vector<uint32_t> &out) const {
        out.clear();
        for (const uint32_t t : around_[v]) {
            for (const uint32_t w : tris_[t]) {
                if (w != v) {
                    out.push_back(w);
                }
            }
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
    }

    void collapse(uint32_t a, uint32_t b) {
        // Only where the surface stays one sheet: the ends share just the corners opposite the edge.
        const int faces = shared(a, b);
        if (faces < 1 || faces > 2) {
            return;
        }
        neighbours(a, near_a_);
        neighbours(b, near_b_);
        common_.clear();
        std::set_intersection(near_a_.begin(), near_a_.end(), near_b_.begin(), near_b_.end(),
                              std::back_inserter(common_));
        if (static_cast<int>(common_.size()) != faces) {
            return;
        }
        if (faces == 2 && open(a) && open(b)) {
            return; // would pinch two rims together
        }

        double cost = 0.0;
        const Vec3 p = target(a, b, &cost);
        const Vec3 old_a = verts_[a], old_b = verts_[b];
        double rise = std::numeric_limits<double>::infinity(); // how far the new vertex leaves the old faces
        star_.clear();
        points_.clear();
        for (const uint32_t v : {a, b}) {
            for (const uint32_t t : around_[v]) {
                if (v == b && has(tris_[t], a)) {
                    continue;
                }
                rise = std::min(rise,
                                distance2(p, verts_[tris_[t][0]], verts_[tris_[t][1]], verts_[tris_[t][2]]));
                points_.insert(points_.end(), held_[t].begin(), held_[t].end());
                if (!(has(tris_[t], a) && has(tris_[t], b))) {
                    star_.push_back(t);
                }
            }
        }
        if (star_.empty() || rise > limit2_) {
            return;
        }
        before_.clear();
        for (const uint32_t t : star_) {
            before_.push_back(normal(tris_[t]));
        }
        verts_[a] = verts_[b] = p;
        bool fits = true;
        for (size_t k = 0; k < star_.size() && fits; ++k) { // no face turned over or squashed to a line
            const Vec3 n = normal(tris_[star_[k]]);
            const double was = length(before_[k]), is = length(n);
            fits = was < 2e-6 ||
                   (is > 2e-6 && dot(n, before_[k]) > 0.3 * was * is && dot(n, facing_[star_[k]]) > 0.0);
        }
        owner_.clear();
        for (size_t k = 0; k < points_.size() && fits; ++k) { // no source vertex left behind
            double nearest = std::numeric_limits<double>::infinity();
            uint32_t owner = 0;
            for (const uint32_t t : star_) {
                const double d = distance2(source_[points_[k]], verts_[tris_[t][0]], verts_[tris_[t][1]],
                                           verts_[tris_[t][2]]);
                if (d < nearest) {
                    nearest = d;
                    owner = t;
                }
            }
            fits = nearest <= limit2_;
            owner_.push_back(owner);
        }
        if (!fits) {
            verts_[a] = old_a;
            verts_[b] = old_b;
            return;
        }

        // `a` takes over `b`.
        for (const uint32_t t : around_[a]) {
            held_[t].clear();
            if (has(tris_[t], b)) {
                alive_[t] = 0;
            }
        }
        for (const uint32_t t : around_[b]) {
            held_[t].clear();
            for (uint32_t &v : tris_[t]) {
                v = v == b && alive_[t] ? a : v;
            }
        }
        for (const uint32_t v : common_) {
            drop_dead(around_[v]);
        }
        around_[a] = star_;
        around_[b].clear();
        for (size_t k = 0; k < points_.size(); ++k) {
            held_[owner_[k]].push_back(points_[k]);
        }
        quadric_[a].add(quadric_[b]);
        ++version_[a];
        ++version_[b];
        neighbours(a, near_a_);
        for (const uint32_t v : near_a_) {
            offer(a, v);
        }
    }

    bool open(uint32_t v) const {
        for (const uint32_t t : around_[v]) {
            for (const uint32_t w : tris_[t]) {
                if (w != v && shared(v, w) == 1) {
                    return true;
                }
            }
        }
        return false;
    }

    void drop_dead(std::vector<uint32_t> &tris) const {
        tris.erase(std::remove_if(tris.begin(), tris.end(), [this](uint32_t t) { return !alive_[t]; }),
                   tris.end());
    }

    double limit2_;
    const std::vector<Vec3> &source_;
    std::vector<Vec3> verts_;
    std::vector<Tri> tris_;
    std::vector<uint8_t> alive_;
    std::vector<Vec3> facing_; // each triangle's normal in the source: many small turns must not add up
    std::vector<std::vector<uint32_t>> around_; // vertex -> its live triangles
    std::vector<Quadric> quadric_;
    std::vector<uint32_t> version_;
    std::vector<std::vector<uint32_t>> held_; // triangle -> the source vertices it stands in for
    std::priority_queue<Edge> queue_;
    std::vector<uint32_t> near_a_, near_b_, common_, star_, points_, owner_;
    std::vector<Vec3> before_;
};

} // namespace

Mesh simplify(const Mesh &mesh, double max_error) { return Collapser(mesh, max_error).run(); }

Mesh solid_mesh(const Mesh &mesh, const GroundGrid &ground) {
    std::vector<double> above(mesh.verts.size());
    for (size_t v = 0; v < above.size(); ++v) {
        above[v] = mesh.verts[v].z - ground.under(mesh.verts[v].x, mesh.verts[v].y);
    }
    // A thing is a connected set of faces that rise from the ground; it is solid if any of it
    // reaches kStandsM. Its steep sides count from kFootM up, so walls stand on the ground.
    std::vector<uint32_t> rising;
    Sets things(mesh.verts.size());
    for (uint32_t t = 0; t < mesh.tris.size(); ++t) {
        const Tri &f = mesh.tris[t];
        const double top = std::max({above[f[0]], above[f[1]], above[f[2]]});
        const Vec3 n = cross(mesh.verts[f[1]] - mesh.verts[f[0]], mesh.verts[f[2]] - mesh.verts[f[0]]);
        if (top >= kStandsM || (top >= kFootM && std::fabs(n.z) < 0.7 * length(n))) {
            rising.push_back(t);
            things.join(f[0], f[1]);
            things.join(f[0], f[2]);
        }
    }
    std::vector<uint8_t> stands(mesh.verts.size(), 0);
    for (const uint32_t t : rising) {
        for (const uint32_t v : mesh.tris[t]) {
            stands[things.find(v)] |= above[v] >= kStandsM;
        }
    }
    Mesh out;
    std::vector<uint32_t> number(mesh.verts.size(), UINT32_MAX);
    for (const uint32_t t : rising) {
        if (!stands[things.find(mesh.tris[t][0])]) {
            continue;
        }
        Tri tri{};
        for (int k = 0; k < 3; ++k) {
            const uint32_t v = mesh.tris[t][k];
            if (number[v] == UINT32_MAX) {
                number[v] = static_cast<uint32_t>(out.verts.size());
                out.verts.push_back(mesh.verts[v]);
            }
            tri[k] = number[v];
        }
        out.tris.push_back(tri);
    }
    return out;
}

} // namespace skysim::cooker
