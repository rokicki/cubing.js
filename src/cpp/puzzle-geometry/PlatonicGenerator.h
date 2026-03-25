#pragma once
#include "Quat.h"
#include <vector>

// Generator quaternions for each Platonic solid's rotation group.
std::vector<Quat> cube();
std::vector<Quat> tetrahedron();
std::vector<Quat> dodecahedron();
std::vector<Quat> icosahedron();
std::vector<Quat> octahedron();

// Compute the closure of a set of generators (the full rotation group).
std::vector<Quat> closure(const std::vector<Quat>& g);

// Given a rotation group and a plane, return the subset of rotations that
// produce unique orientations of that plane.
std::vector<Quat> uniqueplanes(const Quat& p, const std::vector<Quat>& g);

// Given a set of bounding planes, compute the face polygon lying in planes[0].
std::vector<Quat> getface(const std::vector<Quat>& planes);
