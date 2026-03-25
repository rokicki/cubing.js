#include "Quat.h"
#include <cmath>
#include <stdexcept>
#include <sstream>

static constexpr double eps = 1e-9;

std::string Quat::toString() const {
    std::ostringstream os;
    os << "Q[" << a << "," << b << "," << c << "," << d << "]";
    return os.str();
}

double Quat::det3x3(double a00, double a01, double a02,
                    double a10, double a11, double a12,
                    double a20, double a21, double a22) const {
    return a00 * (a11 * a22 - a12 * a21)
         + a01 * (a12 * a20 - a10 * a22)
         + a02 * (a10 * a21 - a11 * a20);
}

Quat Quat::mul(const Quat& q) const {
    return {
        a*q.a - b*q.b - c*q.c - d*q.d,
        a*q.b + b*q.a + c*q.d - d*q.c,
        a*q.c - b*q.d + c*q.a + d*q.b,
        a*q.d + b*q.c - c*q.b + d*q.a
    };
}

Quat Quat::sum(const Quat& q) const { return {a+q.a, b+q.b, c+q.c, d+q.d}; }
Quat Quat::sub(const Quat& q) const { return {a-q.a, b-q.b, c-q.c, d-q.d}; }
Quat Quat::smul(double m) const     { return {a*m, b*m, c*m, d*m}; }

Quat Quat::cross(const Quat& q) const {
    return {0, c*q.d - d*q.c, d*q.b - b*q.d, b*q.c - c*q.b};
}

double Quat::dot(const Quat& q) const { return b*q.b + c*q.c + d*q.d; }

double Quat::dist(const Quat& q) const {
    double da = a-q.a, db = b-q.b, dc = c-q.c, dd = d-q.d;
    return std::sqrt(da*da + db*db + dc*dc + dd*dd);
}

double Quat::len() const {
    return std::sqrt(a*a + b*b + c*c + d*d);
}

Quat Quat::normalize() const {
    double mag = std::sqrt(dot(*this));
    return {a/mag, b/mag, c/mag, d/mag};
}

Quat Quat::makenormal() const {
    return Quat(0, b, c, d).normalize();
}

Quat Quat::normalizeplane() const {
    double mag = std::sqrt(b*b + c*c + d*d);
    return {a/mag, b/mag, c/mag, d/mag};
}

double Quat::angle() const { return 2.0 * std::acos(a); }

Quat Quat::invrot() const { return {a, -b, -c, -d}; }

Quat Quat::orthogonal() const {
    double ab = std::abs(b), ac = std::abs(c), ad = std::abs(d);
    if (ab < ac && ab < ad)
        return cross(Quat(0, 1, 0, 0)).normalize();
    else if (ac < ab && ac < ad)
        return cross(Quat(0, 0, 1, 0)).normalize();
    else
        return cross(Quat(0, 0, 0, 1)).normalize();
}

Quat Quat::pointrotation(const Quat& bv) const {
    Quat av = normalize();
    Quat bvn = bv.normalize();
    if (av.sub(bvn).len() < eps) return Quat(1, 0, 0, 0);
    Quat h = av.sum(bvn);
    if (h.len() < eps)
        h = h.orthogonal();
    else
        h = h.normalize();
    Quat r = av.cross(h);
    r.a = av.dot(h);
    return r;
}

Quat Quat::unproject(const Quat& bv) const {
    return sum(bv.smul(-dot(bv) / (len() * bv.len())));
}

Quat Quat::rotatepoint(const Quat& q) const {
    return q.mul(*this).mul(q.invrot());
}

Quat Quat::rotateplane(const Quat& q) const {
    Quat t = q.mul(Quat(0, b, c, d)).mul(q.invrot());
    t.a = a;
    return t;
}

std::vector<Quat> Quat::rotateface(const std::vector<Quat>& face) const {
    std::vector<Quat> r;
    r.reserve(face.size());
    for (const auto& v : face)
        r.push_back(v.rotatepoint(*this));
    return r;
}

bool Quat::intersect3(const Quat& p2, const Quat& p3, Quat& result) const {
    double det = det3x3(b, c, d, p2.b, p2.c, p2.d, p3.b, p3.c, p3.d);
    if (std::abs(det) < eps) return false;
    result = Quat(
        0,
        det3x3(a, c, d, p2.a, p2.c, p2.d, p3.a, p3.c, p3.d) / det,
        det3x3(b, a, d, p2.b, p2.a, p2.d, p3.b, p3.a, p3.d) / det,
        det3x3(b, c, a, p2.b, p2.c, p2.a, p3.b, p3.c, p3.a) / det
    );
    return true;
}

int Quat::side(double x) const {
    if (x >  eps) return  1;
    if (x < -eps) return -1;
    return 0;
}

bool Quat::cutface(const std::vector<Quat>& face,
                   std::vector<Quat>& left, std::vector<Quat>& right) const {
    double dd = a;
    int seen = 0;
    for (const auto& v : face)
        seen |= 1 << (side(v.dot(*this) - dd) + 1);
    if ((seen & 5) != 5) return false;

    std::vector<int> inout;
    inout.reserve(face.size());
    for (const auto& v : face)
        inout.push_back(side(v.dot(*this) - dd));

    for (int s = -1; s <= 1; s += 2) {
        std::vector<Quat>& nface = (s == -1) ? left : right;
        nface.clear();
        for (int k = 0; k < (int)face.size(); k++) {
            if (inout[k] == s || inout[k] == 0)
                nface.push_back(face[k]);
            int kk = (k + 1) % (int)face.size();
            if (inout[k] + inout[kk] == 0 && inout[k] != 0) {
                double vk  = face[k].dot(*this)  - dd;
                double vkk = face[kk].dot(*this) - dd;
                double r = vk / (vk - vkk);
                nface.push_back(face[k].smul(1 - r).sum(face[kk].smul(r)));
            }
        }
    }
    return true;
}

std::vector<std::vector<Quat>> Quat::cutfaces(const std::vector<std::vector<Quat>>& faces) const {
    std::vector<std::vector<Quat>> nfaces;
    for (const auto& face : faces) {
        std::vector<Quat> left, right;
        if (cutface(face, left, right)) {
            nfaces.push_back(std::move(left));
            nfaces.push_back(std::move(right));
        } else {
            nfaces.push_back(face);
        }
    }
    return nfaces;
}

int Quat::faceside(const std::vector<Quat>& face) const {
    double dd = a;
    for (const auto& v : face) {
        int s = side(v.dot(*this) - dd);
        if (s != 0) return s;
    }
    throw std::runtime_error("Could not determine side of plane in faceside");
}

bool Quat::sameplane(const Quat& p) const {
    Quat an = normalize();
    Quat bn = p.normalize();
    return an.dist(bn) < eps || an.dist(bn.smul(-1)) < eps;
}

Quat Quat::makecut(double r) const { return {r, b, c, d}; }

// ── Free functions ────────────────────────────────────────────────────────────

Quat centermassface(const std::vector<Quat>& face) {
    Quat s(0, 0, 0, 0);
    for (const auto& v : face) s = s.sum(v);
    return s.smul(1.0 / (double)face.size());
}

bool solvethreeplanes(int p1, int p2, int p3,
                      const std::vector<Quat>& planes, Quat& result) {
    if (!planes[p1].intersect3(planes[p2], planes[p3], result))
        return false;
    for (int i = 0; i < (int)planes.size(); i++) {
        if (i == p1 || i == p2 || i == p3) continue;
        double dt = planes[i].b*result.b + planes[i].c*result.c + planes[i].d*result.d;
        if ((planes[i].a > 0 && dt > planes[i].a) ||
            (planes[i].a < 0 && dt < planes[i].a))
            return false;
    }
    return true;
}
