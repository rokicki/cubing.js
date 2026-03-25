#pragma once
#include <vector>
#include <string>
#include <stdexcept>

// Quaternion class used for rotations, planes, and points.
// Convention: a is the real part; b, c, d are the i, j, k components.
// When used as a plane:  a is the distance, (b,c,d) is the normal.
// When used as a point:  a == 0, (b,c,d) is the position.
class Quat {
public:
    double a, b, c, d;

    Quat() : a(0), b(0), c(0), d(0) {}
    Quat(double a, double b, double c, double d) : a(a), b(b), c(c), d(d) {}

    std::string toString() const;

    Quat mul(const Quat& q) const;
    Quat sum(const Quat& q) const;
    Quat sub(const Quat& q) const;
    Quat smul(double m) const;
    Quat cross(const Quat& q) const;
    double dot(const Quat& q) const;
    double dist(const Quat& q) const;
    double len() const;
    Quat normalize() const;
    Quat makenormal() const;
    Quat normalizeplane() const;
    double angle() const;
    Quat invrot() const;
    Quat orthogonal() const;
    Quat pointrotation(const Quat& b) const;
    Quat unproject(const Quat& b) const;
    Quat rotatepoint(const Quat& q) const;
    Quat rotateplane(const Quat& q) const;
    std::vector<Quat> rotateface(const std::vector<Quat>& face) const;
    int side(double x) const;
    bool sameplane(const Quat& p) const;
    Quat makecut(double r) const;

    // intersect3: returns Quat with a==0 on success, or sets a to a sentinel
    // Returns false (via out-param) if no unique intersection
    bool intersect3(const Quat& p2, const Quat& p3, Quat& result) const;

    // cutface: returns null (empty vector) if no cut, else two faces
    // Returns non-empty iff the plane cuts the face
    bool cutface(const std::vector<Quat>& face,
                 std::vector<Quat>& left, std::vector<Quat>& right) const;

    std::vector<std::vector<Quat>> cutfaces(const std::vector<std::vector<Quat>>& faces) const;
    int faceside(const std::vector<Quat>& face) const;

private:
    double det3x3(double a00, double a01, double a02,
                  double a10, double a11, double a12,
                  double a20, double a21, double a22) const;
};

Quat centermassface(const std::vector<Quat>& face);

// Returns false if no interior intersection; returns true and sets result otherwise.
bool solvethreeplanes(int p1, int p2, int p3,
                      const std::vector<Quat>& planes, Quat& result);
