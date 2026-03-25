#include "PlatonicGenerator.h"
#include <cmath>
#include <stdexcept>

static constexpr double eps = 1e-9;

std::vector<Quat> cube() {
    double s5 = std::sqrt(0.5);
    return { Quat(s5, s5, 0, 0), Quat(s5, 0, s5, 0) };
}

std::vector<Quat> tetrahedron() {
    return { Quat(0.5, 0.5, 0.5, 0.5), Quat(0.5, 0.5, 0.5, -0.5) };
}

std::vector<Quat> dodecahedron() {
    double d36 = (2 * M_PI) / 10.0;
    double dx = 0.5 + 0.3 * std::sqrt(5.0);
    double dy = 0.5 + 0.1 * std::sqrt(5.0);
    double dd = std::sqrt(dx*dx + dy*dy);
    dx /= dd; dy /= dd;
    return {
        Quat(std::cos(d36), dx*std::sin(d36), dy*std::sin(d36), 0),
        Quat(0.5, 0.5, 0.5, 0.5)
    };
}

std::vector<Quat> icosahedron() {
    double dx = 1.0/6.0 + std::sqrt(5.0)/6.0;
    double dy = 2.0/3.0 + std::sqrt(5.0)/3.0;
    double dd = std::sqrt(dx*dx + dy*dy);
    dx /= dd; dy /= dd;
    double ang = (2 * M_PI) / 6.0;
    return {
        Quat(std::cos(ang),  dx*std::sin(ang), dy*std::sin(ang), 0),
        Quat(std::cos(ang), -dx*std::sin(ang), dy*std::sin(ang), 0)
    };
}

std::vector<Quat> octahedron() {
    double s5 = std::sqrt(0.5);
    return { Quat(0.5, 0.5, 0.5, 0.5), Quat(s5, 0, 0, s5) };
}

std::vector<Quat> closure(const std::vector<Quat>& g) {
    std::vector<Quat> q = { Quat(1, 0, 0, 0) };
    for (int i = 0; i < (int)q.size(); i++) {
        for (const auto& gen : g) {
            Quat ns = gen.mul(q[i]);
            Quat neg = ns.smul(-1);
            bool seen = false;
            for (const auto& e : q) {
                if (ns.dist(e) < eps || neg.dist(e) < eps) { seen = true; break; }
            }
            if (!seen) q.push_back(ns);
        }
    }
    return q;
}

std::vector<Quat> uniqueplanes(const Quat& p, const std::vector<Quat>& g) {
    std::vector<Quat> planes, planerot;
    for (const auto& rot : g) {
        Quat p2 = p.rotateplane(rot);
        bool seen = false;
        for (const auto& pl : planes)
            if (p2.dist(pl) < eps) { seen = true; break; }
        if (!seen) { planes.push_back(p2); planerot.push_back(rot); }
    }
    return planerot;
}

std::vector<Quat> getface(const std::vector<Quat>& planes) {
    std::vector<Quat> face;
    for (int i = 1; i < (int)planes.size(); i++) {
        for (int j = i + 1; j < (int)planes.size(); j++) {
            Quat p;
            if (!solvethreeplanes(0, i, j, planes, p)) continue;
            bool seen = false;
            for (const auto& v : face)
                if (p.dist(v) < eps) { seen = true; break; }
            if (!seen) face.push_back(p);
        }
    }
    // Sort vertices into clockwise order on the face
    for (;;) {
        bool changed = false;
        for (int i = 0; i < (int)face.size(); i++) {
            int j = (i + 1) % (int)face.size();
            if (planes[0].dot(face[i].cross(face[j])) < 0) {
                std::swap(face[i], face[j]);
                changed = true;
            }
        }
        if (!changed) break;
    }
    return face;
}
