#pragma once
#include "Move.h"
#include <vector>
#include <optional>
#include <map>
#include <array>
#include <string>

using OrientationDirection = std::array<double, 3>;
using FaceBasedOrientationDescription =
    std::array<std::pair<std::string, OrientationDirection>, 2>;
// Map from face count (4/6/8/12/20) → orientation description
using FaceBasedOrientationDescriptionLookup =
    std::map<int, FaceBasedOrientationDescription>;

// Mirrors PuzzleGeometryFullOptions in Options.ts
struct PuzzleGeometryOptions {
    int  verbosity           = 0;
    bool allMoves            = false;
    bool outerBlockMoves     = false;
    bool vertexMoves         = false;
    bool addRotations        = false;
    std::optional<std::vector<Move>> moveList; // nullopt = no restriction

    bool fixedOrientation    = false;
    char fixedPieceType      = 0;  // 0=none, 'e'=edge, 'v'=vertex, 'f'=face
    bool orientCenters       = false;

    bool includeCornerOrbits = true;
    bool includeCenterOrbits = true;
    bool includeEdgeOrbits   = true;
    std::vector<std::string> excludeOrbits;
    bool optimizeOrbits      = false;

    bool grayCorners         = false;
    bool grayCenters         = false;
    bool grayEdges           = false;

    std::optional<FaceBasedOrientationDescription>       puzzleOrientation;
    std::optional<FaceBasedOrientationDescriptionLookup> puzzleOrientations;

    int scrambleAmount       = 0;
};
