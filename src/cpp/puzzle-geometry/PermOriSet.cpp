#include "PermOriSet.h"
#include "NullMapper.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <random>
#include <stdexcept>
#include <unordered_map>

// ── PGOrbitDef ────────────────────────────────────────────────────────────────

BigInt PGOrbitDef::reassemblySize() const {
    BigInt r = factorial(size);
    BigInt modpow = 1;
    for (int i = 0; i < size; i++) modpow *= mod;
    return r * modpow;
}

// ── PGOrbit ───────────────────────────────────────────────────────────────────

PGOrbit PGOrbit::e(int n, int mod) {
    std::vector<int> p(n), o(n, 0);
    for (int i = 0; i < n; i++) p[i] = i;
    return PGOrbit(std::move(p), std::move(o), mod);
}

PGOrbit PGOrbit::mul(const PGOrbit& b) const {
    int n = (int)perm.size();
    std::vector<int> newPerm(n);
    if (orimod == 1) {
        for (int i = 0; i < n; i++)
            newPerm[i] = perm[b.perm[i]];
        return PGOrbit(std::move(newPerm), ori, orimod);
    } else {
        std::vector<int> newOri(n);
        for (int i = 0; i < n; i++) {
            newPerm[i] = perm[b.perm[i]];
            newOri[i] = (ori[b.perm[i]] + b.ori[i]) % orimod;
        }
        return PGOrbit(std::move(newPerm), std::move(newOri), orimod);
    }
}

PGOrbit PGOrbit::inv() const {
    int n = (int)perm.size();
    std::vector<int> newPerm(n), newOri(n);
    for (int i = 0; i < n; i++) {
        newPerm[perm[i]] = i;
        newOri[perm[i]] = (orimod - ori[i]) % orimod;
    }
    return PGOrbit(std::move(newPerm), std::move(newOri), orimod);
}

bool PGOrbit::equal(const PGOrbit& b) const {
    int n = (int)perm.size();
    for (int i = 0; i < n; i++)
        if (perm[i] != b.perm[i] || ori[i] != b.ori[i])
            return false;
    return true;
}

PGOrbit& PGOrbit::killOri() {
    int n = (int)perm.size();
    for (int i = 0; i < n; i++) ori[i] = 0;
    orimod = 1;
    return *this;
}

Perm PGOrbit::toPerm() const {
    int o = orimod;
    if (o == 1) {
        return Perm(perm);
    }
    int n = (int)perm.size();
    std::vector<int> newPerm(n * o);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < o; j++)
            newPerm[i * o + j] = o * perm[i] + ((ori[i] + j) % o);
    return Perm(std::move(newPerm));
}

std::vector<std::vector<int>> PGOrbit::identicalPieces() const {
    int n = (int)perm.size();
    std::vector<bool> done(n, false);
    std::vector<std::vector<int>> r;
    for (int i = 0; i < n; i++) {
        int v = perm[i];
        if (!done[v]) {
            std::vector<int> s{i};
            done[v] = true;
            for (int j = i + 1; j < n; j++)
                if (perm[j] == v) s.push_back(j);
            r.push_back(std::move(s));
        }
    }
    return r;
}

int PGOrbit::order() const {
    return toPerm().order();
}

bool PGOrbit::isIdentity() const {
    int n = (int)perm.size();
    for (int i = 0; i < n; i++)
        if (perm[i] != i || ori[i] != 0)
            return false;
    return true;
}

bool PGOrbit::zeroOris() const {
    for (int v : ori)
        if (v != 0) return false;
    return true;
}

PGOrbit PGOrbit::remap(const std::vector<int>& no,
                        const std::vector<int>& on,
                        int nv) const {
    std::vector<int> newPerm(nv), newOri(nv);
    for (int i = 0; i < nv; i++) {
        newPerm[i] = on[perm[no[i]]];
        newOri[i] = ori[no[i]];
    }
    return PGOrbit(std::move(newPerm), std::move(newOri), orimod);
}

PGOrbit PGOrbit::remapVS(const std::vector<int>& no, int nv) const {
    std::vector<int> newPerm(nv), newOri(nv);
    int nextNew = 0;
    std::unordered_map<int,int> reassign;
    for (int i = 0; i < nv; i++) {
        int ov = perm[no[i]];
        auto it = reassign.find(ov);
        if (it == reassign.end()) {
            reassign[ov] = nextNew;
            newPerm[i] = nextNew++;
        } else {
            newPerm[i] = it->second;
        }
        newOri[i] = ori[no[i]];
    }
    return PGOrbit(std::move(newPerm), std::move(newOri), orimod);
}

void PGOrbit::appendDefinition(std::vector<std::string>& result,
                                const std::string& name,
                                bool useVS,
                                bool concise) const {
    if (concise && isIdentity()) return;
    result.push_back(name);
    // perm as 1-indexed space-separated
    std::string s;
    for (int i = 0; i < (int)perm.size(); i++) {
        if (i) s += ' ';
        s += std::to_string(perm[i] + 1);
    }
    result.push_back(s);
    if (!zeroOris()) {
        std::string os;
        if (useVS) {
            std::vector<int> newori(ori.size(), 0);
            for (int i = 0; i < (int)perm.size(); i++)
                newori[perm[i]] = ori[i];
            for (int i = 0; i < (int)newori.size(); i++) {
                if (i) os += ' ';
                os += std::to_string(newori[i]);
            }
        } else {
            for (int i = 0; i < (int)ori.size(); i++) {
                if (i) os += ' ';
                os += std::to_string(ori[i]);
            }
        }
        result.push_back(os);
    }
}

KTransformationOrbitData PGOrbit::toKTransformationOrbitData() const {
    return { perm, ori };
}

KPatternOrbitData PGOrbit::toKPatternOrbitData() const {
    int n = (int)perm.size();
    std::vector<int> orientationMod(n, 0);
    return { perm, ori, std::move(orientationMod) };
}

// ── PGTransformBase ───────────────────────────────────────────────────────────

std::vector<PGOrbit> PGTransformBase::internalMul(const PGTransformBase& b) const {
    std::vector<PGOrbit> newOrbits;
    newOrbits.reserve(orbits.size());
    for (int i = 0; i < (int)orbits.size(); i++)
        newOrbits.push_back(orbits[i].mul(b.orbits[i]));
    return newOrbits;
}

std::vector<PGOrbit> PGTransformBase::internalInv() const {
    std::vector<PGOrbit> newOrbits;
    newOrbits.reserve(orbits.size());
    for (const auto& orbit : orbits)
        newOrbits.push_back(orbit.inv());
    return newOrbits;
}

bool PGTransformBase::equal(const PGTransformBase& b) const {
    for (int i = 0; i < (int)orbits.size(); i++)
        if (!orbits[i].equal(b.orbits[i])) return false;
    return true;
}

PGTransformBase& PGTransformBase::killOri() {
    for (auto& orbit : orbits) orbit.killOri();
    return *this;
}

Perm PGTransformBase::toPerm() const {
    std::vector<Perm> perms;
    int total = 0;
    for (const auto& orbit : orbits) {
        Perm p = orbit.toPerm();
        total += p.n;
        perms.push_back(std::move(p));
    }
    std::vector<int> newPerm(total);
    int n = 0;
    for (const auto& p : perms) {
        for (int j = 0; j < p.n; j++)
            newPerm[n + j] = n + p.p[j];
        n += p.n;
    }
    return Perm(std::move(newPerm));
}

std::vector<std::vector<int>> PGTransformBase::identicalPieces() const {
    std::vector<std::vector<int>> r;
    int n = 0;
    for (const auto& orbit : orbits) {
        int o = orbit.orimod;
        auto s = orbit.identicalPieces();
        for (auto& grp : s) {
            std::vector<int> mapped;
            for (int x : grp) mapped.push_back(x * o + n);
            r.push_back(std::move(mapped));
        }
        n += o * (int)orbit.perm.size();
    }
    return r;
}

int PGTransformBase::order() const {
    int r = 1;
    for (const auto& orbit : orbits)
        r = lcm(r, orbit.order());
    return r;
}

// ── PGTransform ───────────────────────────────────────────────────────────────

PGTransform PGTransform::mul(const PGTransform& b) const {
    return PGTransform(internalMul(b));
}

PGTransform PGTransform::mulScalar(int n) const {
    if (n == 0) return identity();
    PGTransform t = *this;
    if (n < 0) {
        t = t.inv();
        n = -n;
    }
    // strip trailing zero bits
    while ((n & 1) == 0) {
        t = t.mul(t);
        n >>= 1;
    }
    if (n == 1) return t;
    PGTransform s = t;
    PGTransform r = identity();
    while (n > 0) {
        if (n & 1) r = r.mul(s);
        if (n > 1) s = s.mul(s);
        n >>= 1;
    }
    return r;
}

PGTransform PGTransform::inv() const {
    return PGTransform(internalInv());
}

PGTransform PGTransform::identity() const {
    std::vector<PGOrbit> newOrbits;
    newOrbits.reserve(orbits.size());
    for (const auto& o : orbits)
        newOrbits.push_back(PGOrbit::e((int)o.perm.size(), o.orimod));
    return PGTransform(std::move(newOrbits));
}

// ── VisibleState ──────────────────────────────────────────────────────────────

VisibleState VisibleState::mul(const PGTransform& b) const {
    return VisibleState(internalMul(b));
}

// ── DisjointUnion (local helper) ──────────────────────────────────────────────

namespace {
struct DisjointUnion {
    std::vector<int> heads;
    explicit DisjointUnion(int n) : heads(n) {
        for (int i = 0; i < n; i++) heads[i] = i;
    }
    int find(int v) {
        int h = heads[v];
        if (heads[h] == h) return h;
        h = find(heads[h]);
        heads[v] = h;
        return h;
    }
    void unite(int a, int b) {
        int ah = find(a), bh = find(b);
        if (ah < bh) heads[bh] = ah;
        else if (ah > bh) heads[ah] = bh;
    }
};
} // namespace

// ── PGOrbitsDef ───────────────────────────────────────────────────────────────

PGOrbitsDef::PGOrbitsDef(std::vector<std::string> orbitnames,
                          std::vector<PGOrbitDef>  orbitdefs,
                          VisibleState             solved,
                          std::vector<std::string> movenames,
                          std::vector<PGTransform> moveops,
                          std::vector<bool>        isRotation,
                          std::vector<bool>        forcenames)
    : orbitnames(std::move(orbitnames))
    , orbitdefs(std::move(orbitdefs))
    , solved(std::move(solved))
    , movenames(std::move(movenames))
    , moveops(std::move(moveops))
    , isRotation(std::move(isRotation))
    , forcenames(std::move(forcenames))
{}

KTransformationData PGOrbitsDef::toKTransformationData(const PGTransform& t) const {
    KTransformationData d;
    for (int i = 0; i < (int)orbitnames.size(); i++)
        d[orbitnames[i]] = t.orbits[i].toKTransformationOrbitData();
    return d;
}

KPatternData PGOrbitsDef::toKPatternData(const PGTransform& t) const {
    KPatternData d;
    for (int i = 0; i < (int)orbitnames.size(); i++)
        d[orbitnames[i]] = t.orbits[i].toKPatternOrbitData();
    return d;
}

void PGOrbitsDef::describeSet(int s, std::vector<std::string>& r,
                               const NotationMapper& mapper) const {
    int n = orbitdefs[s].size;
    std::vector<std::vector<std::string>> m(n);
    for (int i = 0; i < (int)movenames.size(); i++) {
        if (isRotation[i]) continue;
        std::string mvname = movenames[i];
        if (!forcenames[i]) {
            mvname = externalName(mapper, mvname);
            if (!mvname.empty() && mvname.back() == '\'')
                mvname.pop_back();
        }
        const PGOrbit& pd = moveops[i].orbits[s];
        for (int j = 0; j < n; j++)
            if (pd.perm[j] != j || pd.ori[j] != 0)
                m[j].push_back(mvname);
    }
    for (int j = 0; j < n; j++) {
        std::string line = "# " + std::to_string(j + 1);
        for (const auto& mv : m[j]) line += " " + mv;
        r.push_back(line);
    }
}

std::vector<std::string> PGOrbitsDef::toKsolve(
    const std::string& name,
    const NotationMapper* mapperPtr) const
{
    NullMapper nullMapper;
    const NotationMapper& mapper = mapperPtr ? *mapperPtr : static_cast<const NotationMapper&>(nullMapper);

    std::vector<std::string> result;
    result.push_back("Name " + name);
    result.push_back("");
    for (int i = 0; i < (int)orbitnames.size(); i++) {
        result.push_back("Set " + orbitnames[i] + " " +
                         std::to_string(orbitdefs[i].size) + " " +
                         std::to_string(orbitdefs[i].mod));
        describeSet(i, result, mapper);
    }
    result.push_back("");
    result.push_back("Solved");
    for (int i = 0; i < (int)orbitnames.size(); i++)
        solved.orbits[i].appendDefinition(result, orbitnames[i], false, false);
    result.push_back("End");

    for (int i = 0; i < (int)movenames.size(); i++) {
        result.push_back("");
        std::string mvname = movenames[i];
        if (!forcenames[i])
            mvname = externalName(mapper, movenames[i]);
        bool doinv = false;
        if (!mvname.empty() && mvname.back() == '\'') {
            doinv = true;
            mvname.pop_back();
        }
        result.push_back("Move " + mvname);
        for (int j = 0; j < (int)orbitnames.size(); j++) {
            if (doinv)
                moveops[i].orbits[j].inv().appendDefinition(result, orbitnames[j], true);
            else
                moveops[i].orbits[j].appendDefinition(result, orbitnames[j], true);
        }
        result.push_back("End");
    }
    return result;
}

KPuzzleDefinition PGOrbitsDef::toKPuzzleDefinition(bool includemoves) const {
    static int counter = 0;
    KPuzzleDefinition def;
    def.name = "PG3D #" + std::to_string(++counter);
    for (int i = 0; i < (int)orbitnames.size(); i++) {
        def.orbits.push_back({ orbitnames[i], orbitdefs[i].size, orbitdefs[i].mod });
        auto ktd = solved.orbits[i].toKTransformationOrbitData();
        KPatternOrbitData kpd;
        kpd.pieces = ktd.permutation;
        kpd.orientation = ktd.orientationDelta;
        kpd.orientationMod = std::vector<int>((int)ktd.permutation.size(), 0);
        def.defaultPattern[orbitnames[i]] = std::move(kpd);
    }
    if (includemoves) {
        for (int i = 0; i < (int)movenames.size(); i++)
            def.moves[movenames[i]] = toKTransformationData(moveops[i]);
    }
    return def;
}

PGOrbitsDef PGOrbitsDef::optimize() const {
    std::vector<std::string> neworbitnames;
    std::vector<PGOrbitDef>  neworbitdefs;
    std::vector<PGOrbit>     newsolved;
    std::vector<std::vector<PGOrbit>> newmoveops((int)moveops.size());

    for (int i = 0; i < (int)orbitdefs.size(); i++) {
        int om = orbitdefs[i].mod;
        int n  = orbitdefs[i].size;
        DisjointUnion du(n);
        std::vector<bool> changed(n, false);

        for (int j = 0; j < (int)moveops.size(); j++) {
            const PGOrbit& orb = moveops[j].orbits[i];
            for (int k = 0; k < n; k++) {
                if (orb.perm[k] != k || orb.ori[k] != 0) {
                    if (!isRotation[j]) changed[k] = true;
                    du.unite(k, orb.perm[k]);
                }
            }
        }

        bool keepori = true;
        if (om > 1) {
            keepori = false;
            DisjointUnion duo(n * om);
            for (int j = 0; j < (int)moveops.size(); j++) {
                const PGOrbit& orb = moveops[j].orbits[i];
                for (int k = 0; k < n; k++) {
                    if (orb.perm[k] != k || orb.ori[k] != 0) {
                        for (int o = 0; o < om; o++)
                            duo.unite(k * om + o,
                                      orb.perm[k] * om + ((o + orb.ori[k]) % om));
                    }
                }
            }
            for (int j = 0; !keepori && j < n; j++)
                for (int o = 1; o < om; o++)
                    if (duo.find(j * om) == duo.find(j * om + o))
                        keepori = true;
            for (int j = 0; !keepori && j < n; j++)
                for (int k = 0; k < j; k++)
                    if (solved.orbits[i].perm[j] == solved.orbits[i].perm[k])
                        keepori = true;
        }

        // find connectivity components of changed pieces
        int nontriv = -1;
        bool multiple = false;
        for (int j = 0; j < n; j++) {
            if (changed[j]) {
                int h = du.find(j);
                if (nontriv < 0) nontriv = h;
                else if (nontriv != h) multiple = true;
            }
        }

        for (int j = 0; j < n; j++) {
            if (!changed[j]) continue;
            if (du.find(j) != j) continue;

            std::vector<int> no, on(n, -1);
            int nv = 0;
            for (int k = 0; k < n; k++) {
                if (du.find(k) == j) {
                    if ((int)no.size() <= nv) no.resize(nv + 1);
                    no[nv] = k;
                    on[k] = nv;
                    nv++;
                }
            }
            if (multiple)
                neworbitnames.push_back(orbitnames[i] + "_p" + std::to_string(j));
            else
                neworbitnames.push_back(orbitnames[i]);

            if (keepori) {
                neworbitdefs.push_back(PGOrbitDef(nv, orbitdefs[i].mod));
                newsolved.push_back(solved.orbits[i].remapVS(no, nv));
                for (int k = 0; k < (int)moveops.size(); k++)
                    newmoveops[k].push_back(moveops[k].orbits[i].remap(no, on, nv));
            } else {
                neworbitdefs.push_back(PGOrbitDef(nv, 1));
                newsolved.push_back(solved.orbits[i].remapVS(no, nv).killOri());
                for (int k = 0; k < (int)moveops.size(); k++) {
                    PGOrbit o = moveops[k].orbits[i].remap(no, on, nv);
                    o.killOri();
                    newmoveops[k].push_back(std::move(o));
                }
            }
        }
    }

    std::vector<PGTransform> newTransforms;
    newTransforms.reserve(newmoveops.size());
    for (auto& orbv : newmoveops)
        newTransforms.push_back(PGTransform(std::move(orbv)));

    return PGOrbitsDef(
        std::move(neworbitnames),
        std::move(neworbitdefs),
        VisibleState(std::move(newsolved)),
        movenames,
        std::move(newTransforms),
        isRotation,
        forcenames
    );
}

void PGOrbitsDef::scramble(int n) {
    solved = solved.mul(getScrambleTransformation(n));
}

PGTransform PGOrbitsDef::getScrambleTransformation(int n) {
    if (n < 100) n = 100;

    std::vector<PGTransform> pool = moveops;

    std::random_device rd;
    std::mt19937 rng(rd());

    // shuffle pool
    for (int i = 0; i < (int)pool.size(); i++) {
        int j = (int)(rng() % pool.size());
        std::swap(pool[i], pool[j]);
    }

    if (n < (int)pool.size()) n = (int)pool.size();

    for (int i = 0; i < n; i++) {
        int ri = (int)(rng() % pool.size());
        int rj = (int)(rng() % pool.size());
        int rm = (int)(rng() % moveops.size());
        pool[ri] = pool[ri].mul(pool[rj]).mul(moveops[rm]);
        if ((rng() % 10) == 0)
            pool[ri] = pool[ri].mul(moveops[rm]);
    }

    PGTransform s = pool[0];
    for (int i = 1; i < (int)pool.size(); i++)
        s = s.mul(pool[i]);
    return s;
}

BigInt PGOrbitsDef::reassemblySize() const {
    BigInt r = 1;
    for (const auto& d : orbitdefs)
        r *= d.reassemblySize();
    return r;
}

// ── externalName ──────────────────────────────────────────────────────────────

std::string externalName(const NotationMapper& mapper, const std::string& moveString) {
    Move mv = Move::fromString(moveString);
    auto mv2 = mapper.notationToExternal(mv);
    if (!mv2) return moveString;
    return mv2->toString();
}

// ── showcanon / showcanon0 ────────────────────────────────────────────────────

void showcanon(const PGOrbitsDef& g, std::function<void(const std::string&)> disp) {
    int n = (int)g.moveops.size();
    if (n > 30)
        throw std::runtime_error("Canon info too big for bitmask");

    std::vector<int> orders(n), commutes(n, 0);
    for (int i = 0; i < n; i++) {
        orders[i] = g.moveops[i].order();
        for (int j = 0; j < n; j++) {
            if (j == i) continue;
            if (g.moveops[i].mul(g.moveops[j]).equal(g.moveops[j].mul(g.moveops[i])))
                commutes[i] |= (1 << j);
        }
    }

    std::unordered_map<int,long long> curlev;
    curlev[0] = 1;

    for (int d = 0; d < 100; d++) {
        long long sum = 0;
        int uniq = 0;
        std::unordered_map<int,long long> nextlev;

        for (auto& [st, cnt] : curlev) {
            sum += cnt;
            uniq++;
            for (int mv = 0; mv < n; mv++) {
                if (((st >> mv) & 1) == 0 &&
                    (st & commutes[mv] & ((1 << mv) - 1)) == 0) {
                    int nst = (st & commutes[mv]) | (1 << mv);
                    nextlev[nst] += (long long)(orders[mv] - 1) * cnt;
                }
            }
        }
        disp(std::to_string(d) + ": canonseq " + std::to_string(sum) +
             " states " + std::to_string(uniq));
        curlev = std::move(nextlev);
    }
}

void showcanon0(const PGOrbitsDef& g, std::function<void(const std::string&)> disp) {
    int n = (int)g.moveops.size();
    if (n > 30)
        throw std::runtime_error("Canon info too big for bitmask");

    std::vector<int> orders(n), commutes(n, 0);
    for (int i = 0; i < n; i++) {
        orders[i] = g.moveops[i].order();
        for (int j = 0; j < n; j++) {
            if (j == i) continue;
            if (g.moveops[i].mul(g.moveops[j]).equal(g.moveops[j].mul(g.moveops[i])))
                commutes[i] |= (1 << j);
        }
    }

    disp("0: canonseq 1");
    std::unordered_map<int,long long> curlev;
    for (int x = 0; x < n; x++)
        curlev[x] = orders[x] - 1;

    for (int d = 1; d < 100; d++) {
        long long sum = 0;
        int uniq = 0;
        std::unordered_map<int,long long> nextlev;

        for (auto& [st, cnt] : curlev) {
            sum += cnt;
            uniq++;
            for (int mv = 0; mv < n; mv++) {
                if (mv == st || (commutes[mv] & (1 << st) && mv < st))
                    continue;
                nextlev[mv] += (long long)(orders[mv] - 1) * cnt;
            }
        }
        disp(std::to_string(d) + ": canonseq " + std::to_string(sum) +
             " states " + std::to_string(uniq));
        curlev = std::move(nextlev);
    }
}
