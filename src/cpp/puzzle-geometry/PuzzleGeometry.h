#pragma once
#include "FaceNameSwizzler.h"
#include "NotationMapper.h"
#include "NullMapper.h"
#include "Options.h"
#include "PermOriSet.h"
#include "PlatonicGenerator.h"
#include "Quat.h"
#include "SchreierSims.h"
#include "colors.h"
#include "pgPuzzles.h"
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

// ── PuzzleDescription ─────────────────────────────────────────────────────────

struct PuzzleCutDescription {
    char   cutType;   // 'f', 'v', 'e'
    double distance;
};

struct PuzzleDescription {
    char shape;                           // 'c','t','o','d','i'
    std::vector<PuzzleCutDescription> cuts;
};

std::optional<PuzzleDescription> parsePuzzleDescription(const std::string& s);

// ── StickerDat ────────────────────────────────────────────────────────────────

struct StickerDatSticker {
    std::vector<double> coords;
    std::string color;
    std::string orbit;
    int         ord;
    int         ori;
    int         face;
    bool        isDup = false;
};

struct StickerDatFace {
    std::vector<double> coords;
    std::string name;
};

struct StickerDatAxis {
    std::vector<double> coordinates;
    Move                quantumMove;
    int                 order;
};

struct StickerDat {
    std::vector<StickerDatSticker> stickers;
    std::vector<StickerDatFace>    faces;
    std::vector<StickerDatAxis>    axis;
};

// ── Face (internal 3D geometry helper) ───────────────────────────────────────

class Face {
public:
    std::vector<double> coords; // packed xyz: coords[3*i+0..2]
    int length = 0;

    Face() = default;
    explicit Face(const std::vector<Quat>& q);

    Quat get(int off) const;
    Quat centermass() const;
    Face rotate(const Quat& q) const;
    Face rotateforward() const;
};

std::vector<Face> expandfaces(const std::vector<Quat>& rots,
                               const std::vector<Face>& faces);

// ── FaceTree ──────────────────────────────────────────────────────────────────

class FaceTree {
public:
    explicit FaceTree(const std::vector<Quat>& face);

    FaceTree& split(const Quat& q);
    std::vector<Face>& collect(std::vector<Face>& arr, bool leftfirst);

private:
    std::vector<Quat>        face_;
    std::unique_ptr<FaceTree> left_;
    std::unique_ptr<FaceTree> right_;
};

// ── MoveSetGeo: [posname, postype, negname, negtype, order] ──────────────────

using MoveSetGeo = std::tuple<std::string, std::string, std::string, std::string, int>;

// ── Free factory functions ────────────────────────────────────────────────────

const std::map<std::string, PuzzleDescriptionString>& getPG3DNamedPuzzles();
PuzzleDescriptionString getPuzzleDescriptionString(const std::string& name);

// ── PuzzleGeometry ────────────────────────────────────────────────────────────

class PuzzleGeometry {
public:
    // ParsedMove: [name_override, msi, loslice, hislice, firstgrip, amount]
    using ParsedMove = std::tuple<std::optional<std::string>,int,int,int,bool,int>;
    using FaceHash   = std::map<std::string, std::vector<int>>;

    // ── Public members (read by bin / PGNotation) ──────────────────────────
    PuzzleDescription puzzleDescription;

    std::vector<Quat>              basePlaneRotations;
    std::optional<std::vector<std::vector<Quat>>> movePlaneSets;
    std::optional<std::vector<Quat>>              movePlaneNormals;
    std::optional<std::vector<int>>               movesetorders;
    std::optional<std::vector<MoveSetGeo>>        movesetgeos;
    int    stickersPerFace = 0;
    double shortestEdge    = 0;

    std::vector<std::vector<int>>       cubies;
    std::vector<std::vector<std::vector<int>>> cmovesBySlice;
    std::optional<std::vector<ParsedMove>> parsedMoveList;

    // Notation mapper (owned via notationMapperOwned_; pointer valid for
    // the lifetime of this object).
    NotationMapper* notationMapper = nullptr;

    // ── Constructor / lifecycle ───────────────────────────────────────────
    PuzzleGeometry(const PuzzleDescription& desc,
                   const PuzzleGeometryOptions& options = {});
    ~PuzzleGeometry();

    // ── Primary computation steps ─────────────────────────────────────────
    void allstickers();
    void genperms();

    // ── Output methods ────────────────────────────────────────────────────
    std::string writeksolve(const std::string& name = "PuzzleGeometryPuzzle") const;
    std::string generatesvg(int w = 800, int h = 500, int trim = 10,
                             bool threed = false);
    std::string writegap();
    std::string writemathematica();
    void writeSchreierSims(std::function<void(const std::string&)> tw);
    void showcanon(std::function<void(const std::string&)> disp);
    StickerDat get3d();

    // ── Move / orbit helpers (needed by PGNotation) ───────────────────────
    ParsedMove parseMove(const Move& move) const;
    PGTransform getMoveFromBits(const std::vector<int>& moverange, int amount,
                                 bool inverted,
                                 const std::vector<std::vector<int>>& axiscmoves,
                                 const std::vector<int>* setmoves,
                                 int movesetorder);

    PGOrbitsDef            getOrbitsDef(bool fortwisty, bool includemoves = true);
    std::vector<Perm>      getMovesAsPerms();
    KTransformationData    getScramble(int n = 0);
    Perm                   getsolved() const;
    std::optional<Move>    unswizzle(const Move& mv) const;
    std::string            textForTwizzleExplorer() const;

private:
    PuzzleGeometryOptions options_;

    // ── 3D geometry ───────────────────────────────────────────────────────
    std::vector<Quat> rotations_;
    std::vector<Quat> basePlanes_;
    std::vector<std::pair<std::vector<Quat>, std::string>> faceNames_;
    std::vector<std::pair<Quat, std::string>> facePlanes_;
    std::vector<std::pair<Quat, std::string>> edgeNames_;
    std::vector<std::pair<Quat, std::string>> vertexNames_;
    std::vector<std::tuple<Quat,std::string,std::string>> geometryNormals_;
    std::vector<Quat>  movePlanes_;
    std::vector<Quat>  movePlanesFiltered_;
    std::optional<std::vector<std::vector<Quat>>> moveRotations_;
    std::vector<Face>  baseFaces_;
    std::vector<Face>  faces_;
    std::optional<std::vector<Quat>> faceCenterMass_;
    int baseFaceCount_ = 0;
    double edgeDistance_   = 0;
    double vertexDistance_ = 0;

    // ── Cubie data ────────────────────────────────────────────────────────
    std::vector<int>  markedFaceLookup_;
    std::vector<int>  faceToCubie_;
    std::vector<int>  faceToCubieOrd_;
    std::optional<FaceHash>         faceListHash_;
    std::optional<std::vector<std::string>> cubieSetNames_;
    std::optional<std::vector<int>> cubieOrbitSizes_;
    std::optional<std::vector<int>> cubieSetNums_;
    std::optional<std::vector<int>> cubieOrdNums_;
    std::optional<std::vector<int>> orbitOrientations_;
    std::optional<std::vector<int>> cubieValueMap_;
    std::optional<std::vector<std::vector<int>>> cubieSetCubies_;
    std::vector<int>  duplicatedFaces_;
    std::vector<int>  duplicatedCubies_;
    int fixedCubie_ = -1;

    // ── Net / colors / notation ───────────────────────────────────────────
    std::vector<std::vector<std::string>> net_;
    std::map<std::string, std::string>    colors_;
    FaceNameSwizzler                      swizzler_;
    std::string                           addNotationMapper_;
    bool                                  setReidOrSpeffzOrder_ = false;
    std::shared_ptr<NotationMapper>       notationMapperOwned_;

    // ── Private helpers ───────────────────────────────────────────────────
    std::string        keyface(const Face& f) const;
    std::string        keyface2(const Quat& cm) const;
    std::vector<int>   keyface3(const Face& f) const;
    int                findface(const Quat& cm) const;

    std::tuple<Quat,Quat,Quat> project2d(int facen, int edgen,
                                           const std::vector<Quat>& tv) const;
    int upperStringToBitSet(const std::string& geo) const;

    std::vector<int>   getmovesets(int k) const;
    bool               graybyori(int cubie) const;
    bool               skipbyori(int cubie) const;
    bool               skipcubie(int fi) const;
    bool               omitSet(const std::string& name) const;
    bool               diffmvsets(const std::vector<int>& a,
                                   const std::vector<int>& b,
                                   int slices, bool neg) const;
    std::string        header(const std::string& comment) const;
    int                getfaceindex(int facenum) const;

    Quat getOrientationRotation(
        const FaceBasedOrientationDescription& desc) const;
    Quat getInitial3DRotation() const;

    std::function<std::vector<double>(int, const Quat&)>
    generate2dmapping(int w = 800, int h = 500, int trim = 10,
                      bool threed = false, double twodshrink = 0.92);

    ParsedMove parsemove(const std::string& mv) const;
};
