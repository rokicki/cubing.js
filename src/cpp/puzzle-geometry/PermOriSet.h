#pragma once
#include "KPuzzleTypes.h"
#include "Move.h"
#include "NotationMapper.h"
#include "Perm.h"
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// ── PGOrbitDef ────────────────────────────────────────────────────────────────

struct PGOrbitDef {
    int size;
    int mod;
    PGOrbitDef(int size, int mod) : size(size), mod(mod) {}
    BigInt reassemblySize() const;
};

// ── PGOrbit ───────────────────────────────────────────────────────────────────

class PGOrbit {
public:
    std::vector<int> perm;
    std::vector<int> ori;
    int orimod;

    static PGOrbit e(int n, int mod);

    PGOrbit(std::vector<int> perm, std::vector<int> ori, int orimod)
        : perm(std::move(perm)), ori(std::move(ori)), orimod(orimod) {}

    PGOrbit mul(const PGOrbit& b) const;
    PGOrbit inv() const;
    bool equal(const PGOrbit& b) const;
    PGOrbit& killOri();               // in-place mutator
    Perm toPerm() const;
    std::vector<std::vector<int>> identicalPieces() const;
    int order() const;
    bool isIdentity() const;
    PGOrbit remap(const std::vector<int>& no,
                  const std::vector<int>& on,
                  int nv) const;
    PGOrbit remapVS(const std::vector<int>& no, int nv) const;
    void appendDefinition(std::vector<std::string>& result,
                          const std::string& name,
                          bool useVS,
                          bool concise = true) const;
    KTransformationOrbitData toKTransformationOrbitData() const;
    KPatternOrbitData toKPatternOrbitData() const;

private:
    bool zeroOris() const;
};

// ── PGTransformBase ───────────────────────────────────────────────────────────

class PGTransformBase {
public:
    std::vector<PGOrbit> orbits;
    explicit PGTransformBase(std::vector<PGOrbit> orbits)
        : orbits(std::move(orbits)) {}

    bool equal(const PGTransformBase& b) const;
    Perm toPerm() const;
    std::vector<std::vector<int>> identicalPieces() const;
    int order() const;

protected:
    std::vector<PGOrbit> internalMul(const PGTransformBase& b) const;
    std::vector<PGOrbit> internalInv() const;
    PGTransformBase& killOri();
};

// ── PGTransform ───────────────────────────────────────────────────────────────

class PGTransform : public PGTransformBase {
public:
    explicit PGTransform(std::vector<PGOrbit> orbits)
        : PGTransformBase(std::move(orbits)) {}

    PGTransform mul(const PGTransform& b) const;
    PGTransform mulScalar(int n) const;
    PGTransform inv() const;
    PGTransform identity() const;  // identity element with same orbit structure
};

// ── VisibleState ──────────────────────────────────────────────────────────────

class VisibleState : public PGTransformBase {
public:
    explicit VisibleState(std::vector<PGOrbit> orbits)
        : PGTransformBase(std::move(orbits)) {}

    VisibleState mul(const PGTransform& b) const;
};

// ── PGOrbitsDef ───────────────────────────────────────────────────────────────

class PGOrbitsDef {
public:
    std::vector<std::string> orbitnames;
    std::vector<PGOrbitDef>  orbitdefs;
    VisibleState             solved;
    std::vector<std::string> movenames;
    std::vector<PGTransform> moveops;
    std::vector<bool>        isRotation;
    std::vector<bool>        forcenames;

    PGOrbitsDef(std::vector<std::string> orbitnames,
                std::vector<PGOrbitDef>  orbitdefs,
                VisibleState             solved,
                std::vector<std::string> movenames,
                std::vector<PGTransform> moveops,
                std::vector<bool>        isRotation,
                std::vector<bool>        forcenames);

    KTransformationData toKTransformationData(const PGTransform& t) const;
    KPatternData        toKPatternData(const PGTransform& t) const;
    std::vector<std::string> toKsolve(const std::string& name,
                                       const NotationMapper* mapper = nullptr) const;
    KPuzzleDefinition toKPuzzleDefinition(bool includemoves) const;
    PGOrbitsDef optimize() const;
    void scramble(int n);
    PGTransform getScrambleTransformation(int n);
    BigInt reassemblySize() const;

private:
    void describeSet(int s, std::vector<std::string>& r,
                     const NotationMapper& mapper) const;
};

// Returns the external name for an internal move name given a mapper.
std::string externalName(const NotationMapper& mapper, const std::string& moveString);

// Canonical-sequence analysis (from showcanon in TS).
void showcanon(const PGOrbitsDef& g, std::function<void(const std::string&)> disp);
void showcanon0(const PGOrbitsDef& g, std::function<void(const std::string&)> disp);
