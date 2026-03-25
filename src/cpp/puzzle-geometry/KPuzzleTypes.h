#pragma once
// KPuzzleTypes.h — plain-data equivalents of cubing/kpuzzle types.

#include <string>
#include <vector>
#include <map>

struct KPuzzleOrbitDefinition {
    std::string orbitName;
    int numPieces = 0;
    int numOrientations = 0;
};

struct KTransformationOrbitData {
    std::vector<int> permutation;
    std::vector<int> orientationDelta;
};

struct KPatternOrbitData {
    std::vector<int> pieces;
    std::vector<int> orientation;
    std::vector<int> orientationMod;
};

// Map from orbit name → per-orbit transformation data
using KTransformationData = std::map<std::string, KTransformationOrbitData>;

// Map from orbit name → per-orbit pattern data
using KPatternData = std::map<std::string, KPatternOrbitData>;

struct KPuzzleDefinition {
    std::string name;
    std::vector<KPuzzleOrbitDefinition> orbits;
    KPatternData defaultPattern;
    std::map<std::string, KTransformationData> moves;
};
