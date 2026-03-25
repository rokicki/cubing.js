#include "PuzzleGeometry.h"
#include "FaceRenamingMapper.h"
#include "FTONotationMapper.h"
#include "MegaminxScramblingNotationMapper.h"
#include "NxNxNCubeMapper.h"
#include "PyraminxNotationMapper.h"
#include "SchreierSims.h"
#include "SkewbNotationMapper.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <sstream>
#include <stdexcept>

static const double eps = 1e-9;
static const char* copyright_str =
    "PuzzleGeometry 0.1 Copyright 2018 Tomas Rokicki.";

// ── local helpers ─────────────────────────────────────────────────────────────

static std::vector<double> toCoords(const Quat& q, double maxdist) {
    return { q.b / maxdist, -q.c / maxdist, q.d / maxdist };
}

static std::vector<double> toFaceCoords(const Face& f, double maxdist) {
    int n = f.length;
    std::vector<double> r(3 * n);
    for (int i = 0; i < n; i++) {
        Quat pt = f.get(n - i - 1);
        r[3*i]   = pt.b / maxdist;
        r[3*i+1] = -pt.c / maxdist;
        r[3*i+2] = pt.d / maxdist;
    }
    return r;
}

static int findelement(const std::vector<std::pair<Quat,std::string>>& a,
                        const Quat& p) {
    for (int i = 0; i < (int)a.size(); i++)
        if (a[i].first.dist(p) < eps) return i;
    throw std::runtime_error("Element not found");
}

// Defaultnets: face count → net description
static std::map<int, std::vector<std::vector<std::string>>> defaultnets() {
    return {
        { 4, { {"F","D","L","R"} } },
        { 6, { {"F","D","L","U","R"}, {"R","F","","B",""} } },
        { 8, {
            {"F","D","L","R"}, {"D","F","BR",""},
            {"BR","D","","BB"}, {"BB","BR","U","BL"} } },
        {12, {
            {"U","F","","","",""},
            {"F","U","R","C","A","L"},
            {"R","F","","","E",""},
            {"E","R","","BF","",""},
            {"BF","E","BR","BL","I","D"} } },
        {20, {
            {"R","C","F","E"}, {"F","R","L","U"}, {"L","F","A",""},
            {"E","R","G","I"}, {"I","E","S","H"}, {"S","I","J","B"},
            {"B","S","K","D"}, {"K","B","M","O"}, {"O","K","P","N"},
            {"P","O","Q",""} } }
    };
}

// OrientationDefaults: face count → {v, e, c}
struct OriData {
    std::vector<std::string> v, e, c;
};

static std::map<int, OriData> orientationDefaults() {
    return {
        { 4, {
            {"DFR","DLF","DRL","FLR"},
            {"FR","LF","DF","DL","RD","RL"},
            {"DF","FD","RL","LR"} } },
        { 6, {
            {"URF","UBR","ULB","UFL","DFR","DRB","DBL","DLF"},
            {"UF","UR","UB","UL","DF","DR","DB","DL","FR","FL","BR","BL"},
            {"UB","LU","FU","RU","BU","DF"} } },
        { 8, {
            {"UBBBRR","URFL","ULBLBB","DBRBBBL","DBLLF","DFRBR"},
            {"UL","UBB","UR","BRD","BLD","FD","BRR","FR","FL","BLL","BLBB","BRBB"},
            {"BBU","LU","RU","BRD","FD","BLD","DF","UBB"} } },
        {12, {
            {"URF","UFL","ULBL","UBLBR","UBRR","DEBF","DBFI","DIA","DAC","DCE",
             "LAI","ALF","FCA","CFR","REC","ERBR","BRBFE","BFBRBL","BLIBF","IBLL"},
            {"UF","UR","UBR","UBL","UL","ER","EBR","EBF","ED","EC","IBF","IBL",
             "IL","IA","ID","AC","CF","FA","BFBR","BRBL","BLBF","CD","AD","AL",
             "FL","FR","CR","BFD","BRR","BLL"},
            {"UF","FU","DBF","BFD","AD","CD","BRU","BLU","LA","RA","EBR","IBL"} } },
        {20, {
            {"FLPQU","FUGER","FRCAL","HCREI","ISBDH","JSIEG","BSJMK","MQPOK",
             "ONDBK","NOPLA","UQMJG","DNACH"},
            {"FU","FL","FR","EG","ER","EI","SJ","SI","SB","KM","KB","KO",
             "PQ","PO","PL","UG","JG","MQ","UQ","HC","HD","ND","NA","JM",
             "CA","AL","CR","HI","DB","NO"},
            {"FU","UF","GE","EG","JS","SJ","MK","KM","QP","PQ","LA","AL",
             "RC","CR","IH","HI","BD","DB","ON","NO"} } }
    };
}

static std::map<int, FaceBasedOrientationDescription> defaultOrientations() {
    return {
        { 4, { {{"FLR", {0,1,0}}, {"F", {0,0,1}}} } },
        { 6, { {{"U",   {0,1,0}}, {"F", {0,0,1}}} } },
        { 8, { {{"U",   {0,1,0}}, {"F", {0,0,1}}} } },
        {12, { {{"U",   {0,1,0}}, {"F", {0,0,1}}} } },
        {20, { {{"GUQMJ",{0,1,0}},{"F", {0,0,1}}} } }
    };
}

// getmovename: returns (name, inverted)
static std::pair<std::string,bool> getmovename(
    const MoveSetGeo& geo,
    const std::vector<int>& bits,
    int slices)
{
    std::string geo0 = std::get<0>(geo);
    std::string geo2 = std::get<2>(geo);
    bool inverted = false;
    std::vector<int> b = bits;
    auto g0 = geo0, g2 = geo2;
    if (slices - b[1] < b[0]) {
        std::swap(g0, g2);
        b = { slices - b[1], slices - b[0] };
        inverted = true;
    }
    std::string family = g0;
    std::string prefix;
    if (b[0] == 0 && b[1] == slices) {
        family += 'v';
    } else if (b[0] == b[1]) {
        if (b[1] > 0) prefix = std::to_string(b[1] + 1);
    } else if (b[0] == 0) {
        // lowercase family
        for (auto& c : family) c = (char)std::tolower((unsigned char)c);
        if (b[1] > 1) prefix = std::to_string(b[1] + 1);
    } else {
        throw std::runtime_error("Only slice and outer block moves supported");
    }
    return { prefix + family, inverted };
}

// ── Face ──────────────────────────────────────────────────────────────────────

Face::Face(const std::vector<Quat>& q) : length((int)q.size()) {
    coords.resize(3 * length);
    for (int i = 0; i < length; i++) {
        coords[3*i]   = q[i].b;
        coords[3*i+1] = q[i].c;
        coords[3*i+2] = q[i].d;
    }
}

Quat Face::get(int off) const {
    return Quat(0, coords[3*off], coords[3*off+1], coords[3*off+2]);
}

Quat Face::centermass() const {
    double sx=0, sy=0, sz=0;
    for (int i = 0; i < length; i++) {
        sx += coords[3*i]; sy += coords[3*i+1]; sz += coords[3*i+2];
    }
    return Quat(0, sx/length, sy/length, sz/length);
}

Face Face::rotate(const Quat& q) const {
    std::vector<Quat> pts(length);
    for (int i = 0; i < length; i++) pts[i] = get(i).rotatepoint(q);
    return Face(pts);
}

Face Face::rotateforward() const {
    std::vector<Quat> pts(length);
    for (int i = 0; i < length; i++) pts[i] = get((i+1) % length);
    return Face(pts);
}

std::vector<Face> expandfaces(const std::vector<Quat>& rots,
                               const std::vector<Face>& faces) {
    std::vector<Face> nfaces;
    for (const auto& rot : rots)
        for (const auto& face : faces)
            nfaces.push_back(face.rotate(rot));
    return nfaces;
}

// ── FaceTree ──────────────────────────────────────────────────────────────────

FaceTree::FaceTree(const std::vector<Quat>& face) : face_(face) {}

FaceTree& FaceTree::split(const Quat& q) {
    std::vector<Quat> left, right;
    bool cut = q.cutface(face_, left, right);
    if (cut) {
        if (!left_) {
            left_  = std::make_unique<FaceTree>(left);
            right_ = std::make_unique<FaceTree>(right);
        } else {
            left_->split(q);
            right_->split(q);
        }
    }
    return *this;
}

std::vector<Face>& FaceTree::collect(std::vector<Face>& arr, bool leftfirst) {
    if (!left_) {
        arr.push_back(Face(face_));
    } else if (leftfirst) {
        left_->collect(arr, false);
        right_->collect(arr, true);
    } else {
        right_->collect(arr, false);
        left_->collect(arr, true);
    }
    return arr;
}

// ── parsePuzzleDescription ────────────────────────────────────────────────────

std::optional<PuzzleDescription> parsePuzzleDescription(const std::string& s) {
    std::istringstream ss(s);
    std::vector<std::string> a;
    std::string tok;
    while (ss >> tok) a.push_back(tok);
    if (a.size() % 2 == 0) return std::nullopt;
    char shape = a[0][0];
    if (std::string("octid").find(shape) == std::string::npos) return std::nullopt;
    PuzzleDescription pd;
    pd.shape = shape;
    for (int i = 1; i < (int)a.size(); i += 2) {
        char ct = a[i][0];
        if (ct != 'f' && ct != 'v' && ct != 'e') return std::nullopt;
        pd.cuts.push_back({ ct, std::stod(a[i+1]) });
    }
    return pd;
}

// ── getPG3DNamedPuzzles ───────────────────────────────────────────────────────

const std::map<std::string, PuzzleDescriptionString>& getPG3DNamedPuzzles() {
    return getPgPuzzleMap();
}

PuzzleDescriptionString getPuzzleDescriptionString(const std::string& name) {
    const auto& m = getPgPuzzleMap();
    auto it = m.find(name);
    if (it == m.end()) throw std::runtime_error("Unknown puzzle: " + name);
    return it->second;
}

// ── PuzzleGeometry constructor ────────────────────────────────────────────────

PuzzleGeometry::PuzzleGeometry(const PuzzleDescription& desc,
                                const PuzzleGeometryOptions& options)
    : puzzleDescription(desc)
    , options_(options)
    , swizzler_(std::vector<std::string>{})
{
    // Install a NullMapper by default
    notationMapperOwned_ = std::make_shared<NullMapper>();
    notationMapper = notationMapperOwned_.get();

    const auto& cuts = desc.cuts;
    char shape = desc.shape;

    movePlanes_.clear();
    movePlanesFiltered_.clear();

    // 1. Generate Platonic solid base planes
    std::vector<Quat> g;
    switch (shape) {
        case 'c': g = cube();        break;
        case 'o': g = octahedron();  break;
        case 'i': g = icosahedron(); break;
        case 't': g = tetrahedron(); break;
        case 'd': g = dodecahedron();break;
        default: throw std::runtime_error(std::string("Bad shape: ") + shape);
    }
    rotations_ = closure(g);
    Quat baseplane = g[0];
    basePlaneRotations = uniqueplanes(baseplane, rotations_);
    std::vector<Quat> baseplanes;
    for (const auto& r : basePlaneRotations)
        baseplanes.push_back(baseplane.rotateplane(r));
    basePlanes_ = baseplanes;
    baseFaceCount_ = (int)baseplanes.size();
    auto nets = defaultnets();
    net_ = nets[baseFaceCount_];
    auto colorSchemes = defaultPlatonicColorSchemes();
    colors_ = colorSchemes[baseFaceCount_];

    // 2. Compute first face and distances
    Quat facenormal  = baseplanes[0].makenormal();
    std::vector<Quat> firstfaceverts = getface(baseplanes);
    Quat edgenormal   = firstfaceverts[0].sum(firstfaceverts[1]).makenormal();
    Quat vertexnormal = firstfaceverts[0].makenormal();
    Quat boundary(1, facenormal.b, facenormal.c, facenormal.d);
    std::vector<Quat> planerot = uniqueplanes(boundary, rotations_);
    std::vector<Quat> planes;
    for (const auto& r : planerot) planes.push_back(boundary.rotateplane(r));
    std::vector<Quat> firstface = getface(planes);
    Quat zero;
    edgeDistance_   = firstface[0].sum(firstface[1]).smul(0.5).dist(zero);
    vertexDistance_ = firstface[0].dist(zero);

    // 3. Process cuts
    std::vector<Quat> cutplanes;
    std::vector<bool> intersects;
    bool sawface=false, sawedge=false, sawvertex=false;
    for (const auto& cut : cuts) {
        Quat normal; double distance=0;
        switch (cut.cutType) {
            case 'f': normal=facenormal;  distance=1.0;           sawface=true;   break;
            case 'v': normal=vertexnormal;distance=vertexDistance_;sawvertex=true; break;
            case 'e': normal=edgenormal;  distance=edgeDistance_;  sawedge=true;   break;
            default: throw std::runtime_error("Bad cut type");
        }
        cutplanes.push_back(normal.makecut(cut.distance));
        intersects.push_back(cut.distance < distance);
    }
    if (options_.addRotations) {
        if (!sawface)   cutplanes.push_back(facenormal.makecut(10)), intersects.push_back(false);
        if (!sawvertex) cutplanes.push_back(vertexnormal.makecut(10)), intersects.push_back(false);
        if (!sawedge)   cutplanes.push_back(edgenormal.makecut(10)), intersects.push_back(false);
    }

    // 4. Build baseFaces
    for (const auto& r : basePlaneRotations)
        baseFaces_.push_back(Face(r.rotateface(firstface)));

    // 5. Name building — intermediate types
    struct EdgeEntry { Quat point; std::vector<int> faces; };
    struct VtxFaceInfo { std::string faceName; int e2, e1; };
    struct VertexEntry { Quat point; std::vector<VtxFaceInfo> info; };

    std::vector<EdgeEntry> edgenames_int;
    std::vector<VertexEntry> vertexnames_int;
    int edgesperface = (int)firstface.size();

    auto searchadd_edge = [&](const Quat& p, int idx) {
        for (auto& e : edgenames_int)
            if (e.point.dist(p) < eps) { e.faces.push_back(idx); return; }
        edgenames_int.push_back({p, {idx}});
    };
    auto searchadd_vertex = [&](const Quat& p, VtxFaceInfo info) {
        for (auto& v : vertexnames_int)
            if (v.point.dist(p) < eps) { v.info.push_back(info); return; }
        vertexnames_int.push_back({p, {info}});
    };

    // Build edge entries (each edge shared by 2 faces)
    for (int i = 0; i < (int)basePlaneRotations.size(); i++) {
        auto face = basePlaneRotations[i].rotateface(firstface);
        for (int j = 0; j < (int)face.size(); j++) {
            int jj = (j+1) % face.size();
            Quat midpoint = face[j].sum(face[jj]).smul(0.5);
            searchadd_edge(midpoint, i);
        }
    }

    // Build otherfaces: for each face, what face index is across each edge
    std::vector<std::vector<int>> otherfaces;
    for (int i = 0; i < (int)basePlaneRotations.size(); i++) {
        auto face = basePlaneRotations[i].rotateface(firstface);
        std::vector<int> facelist;
        for (int j = 0; j < edgesperface; j++) {
            int jj = (j+1) % edgesperface;
            Quat midpoint = face[j].sum(face[jj]).smul(0.5);
            // find in edgenames_int
            int ei = -1;
            for (int k=0; k<(int)edgenames_int.size(); k++)
                if (edgenames_int[k].point.dist(midpoint) < eps) { ei=k; break; }
            if (ei < 0) throw std::runtime_error("Edge not found");
            auto& ef = edgenames_int[ei].faces;
            if ((int)ef[0] == i) facelist.push_back(ef[1]);
            else if ((int)ef[1] == i) facelist.push_back(ef[0]);
            else throw std::runtime_error("Could not find edge");
        }
        otherfaces.push_back(facelist);
    }

    // Assign names to face indices using net
    std::map<std::string,int> facenametoindex;
    std::vector<std::string> faceindextoname(basePlaneRotations.size());
    faceindextoname[0] = net_[0][0];
    facenametoindex[net_[0][0]] = 0;
    faceindextoname[otherfaces[0][0]] = net_[0][1];
    facenametoindex[net_[0][1]] = otherfaces[0][0];
    for (const auto& neti : net_) {
        const std::string& f0 = neti[0];
        auto it = facenametoindex.find(f0);
        if (it == facenametoindex.end())
            throw std::runtime_error("Bad edge description; first edge not connected");
        int fi = it->second;
        int ii = -1;
        for (int j = 0; j < (int)otherfaces[fi].size(); j++) {
            int of = otherfaces[fi][j];
            if (of < (int)faceindextoname.size() && faceindextoname[of] == neti[1]) {
                ii = j; break;
            }
        }
        if (ii < 0) throw std::runtime_error("First element of a net not known");
        for (int j = 2; j < (int)neti.size(); j++) {
            if (neti[j].empty()) continue;
            int of = otherfaces[fi][(j + ii - 1) % edgesperface];
            if (of < (int)faceindextoname.size() && !faceindextoname[of].empty() && faceindextoname[of] != neti[j])
                throw std::runtime_error("Face mismatch in net");
            faceindextoname[of] = neti[j];
            facenametoindex[neti[j]] = of;
        }
    }

    std::vector<std::pair<std::vector<Quat>,std::string>> facenames;
    std::vector<std::pair<Quat,std::string>> faceplanes;
    for (int i = 0; i < (int)basePlaneRotations.size(); i++) {
        auto face = basePlaneRotations[i].rotateface(firstface);
        Quat faceplane = boundary.rotateplane(basePlaneRotations[i]);
        facenames.push_back({face, faceindextoname[i]});
        faceplanes.push_back({faceplane, faceindextoname[i]});
    }

    // Build vertex entries
    for (int i = 0; i < (int)basePlaneRotations.size(); i++) {
        auto face = basePlaneRotations[i].rotateface(firstface);
        const std::string& facename = faceindextoname[i];
        for (int j = 0; j < edgesperface; j++) {
            int jj  = (j+1) % edgesperface;
            int jjj = (j+2) % edgesperface;
            Quat mp1 = face[j].sum(face[jj]).smul(0.5);
            Quat mp2 = face[jj].sum(face[jjj]).smul(0.5);
            // find edge indices
            int e1=-1, e2=-1;
            for (int k=0; k<(int)edgenames_int.size(); k++) {
                if (edgenames_int[k].point.dist(mp1)<eps) e1=k;
                if (edgenames_int[k].point.dist(mp2)<eps) e2=k;
            }
            searchadd_vertex(face[jj], {facename, e2, e1});
        }
    }

    // Set up FaceNameSwizzler before using it
    std::vector<std::string> fnNames;
    for (const auto& fn : facenames) fnNames.push_back(fn.second);
    swizzler_ = FaceNameSwizzler(fnNames);
    const std::string sep = swizzler_.prefixFree ? "" : "_";

    // Build markedFaceLookup
    auto oridata = orientationDefaults()[baseFaceCount_];
    markedFaceLookup_.resize(1 << (baseFaceCount_ + 1), -1);
    for (int i = 0; i < baseFaceCount_; i++) markedFaceLookup_[1<<i] = i;

    auto process_ori_names = [&](const std::vector<std::string>& oriprefs, bool isCenter) {
        for (const auto& name : oriprefs) {
            auto fn = swizzler_.splitByFaceNames(name);
            if (isCenter) {
                if (fn.size() >= 2) {
                    int bits = (1 << fn[0]) | (1 << baseFaceCount_);
                    if (bits < (int)markedFaceLookup_.size()) markedFaceLookup_[bits] = fn[1];
                }
            } else {
                int bits = 0;
                for (int idx : fn) bits |= 1 << idx;
                if (bits < (int)markedFaceLookup_.size()) markedFaceLookup_[bits] = fn[0];
            }
        }
    };
    process_ori_names(oridata.v, false);
    process_ori_names(oridata.e, false);
    process_ori_names(oridata.c, true);

    // Fix edge names
    for (auto& e : edgenames_int) {
        if (e.faces.size() != 2)
            throw std::runtime_error("Bad length in edge names");
        int f1 = e.faces[0], f2 = e.faces[1];
        std::string c1 = faceindextoname[f1], c2 = faceindextoname[f2];
        int bits = (1<<f1)|(1<<f2);
        std::string name;
        if (markedFaceLookup_[bits] == f1)
            name = c1 + sep + c2;
        else
            name = c2 + sep + c1;
        edgeNames_.push_back({e.point, name});
    }

    // Fix vertex names
    for (auto& v : vertexnames_int) {
        int bits = 0;
        for (const auto& inf : v.info)
            bits |= 1 << facenametoindex[inf.faceName];
        int fi = markedFaceLookup_[bits];
        int st = -1;
        for (int j = 0; j < (int)v.info.size(); j++)
            if (facenametoindex[v.info[j].faceName] == fi) st = j;
        if (st < 0) throw std::runtime_error("Couldn't find face name when fixing corners");
        std::string r;
        for (int j = 0; j < (int)v.info.size(); j++) {
            if (j == 0) r = v.info[st].faceName;
            else        r = r + sep + v.info[st].faceName;
            // advance st: find the entry whose e1 == v.info[st].e2
            int nexte = v.info[st].e2;
            for (int k = 0; k < (int)v.info.size(); k++) {
                if (v.info[k].e1 == nexte) { st = k; break; }
            }
        }
        vertexNames_.push_back({v.point, r});
    }

    faceNames_  = facenames;
    facePlanes_ = faceplanes;

    // Build geometryNormals
    for (const auto& fp : faceplanes)
        geometryNormals_.emplace_back(fp.first.makenormal(), fp.second, "f");
    for (const auto& en : edgeNames_)
        geometryNormals_.emplace_back(en.first.makenormal(), en.second, "e");
    for (const auto& vn : vertexNames_)
        geometryNormals_.emplace_back(vn.first.makenormal(), vn.second, "v");

    // Set grip names on swizzler
    std::vector<std::string> geonormalnames;
    for (const auto& gn : geometryNormals_) geonormalnames.push_back(std::get<1>(gn));
    swizzler_.setGripNames(geonormalnames);

    // 6. Expand cutplanes by rotations
    for (int c = 0; c < (int)cutplanes.size(); c++) {
        for (const auto& rot : rotations_) {
            Quat q = cutplanes[c].rotateplane(rot);
            bool wasseen = false;
            for (const auto& mp : movePlanes_)
                if (q.sameplane(mp)) { wasseen=true; break; }
            if (!wasseen) {
                movePlanes_.push_back(q);
                if (intersects[c]) movePlanesFiltered_.push_back(q);
            }
        }
    }

    // 7. FaceTree split and collect → faces_
    FaceTree ft(firstface);
    std::vector<Quat> tar = movePlanesFiltered_;
    int rval = 31;
    for (int i = 0; i < (int)tar.size(); i++) {
        int j = i + (int)((tar.size() - i) * (rval / 65536.0));
        ft.split(tar[j]);
        tar[j] = tar[i];
        rval = (rval * 1657 + 101) % 65536;
    }
    std::vector<Face> facesTmp;
    ft.collect(facesTmp, true);
    faces_ = facesTmp;
    stickersPerFace = (int)faces_.size();

    // 8. Fix vertex ordering in faces (align with neighboring faces by rotation)
    {
        Quat cm0 = centermassface(firstface);
        std::vector<Quat> simplerot;
        for (const auto& rot : rotations_) {
            auto f = rot.rotateface(firstface);
            if (cm0.dist(centermassface(f)) < eps) simplerot.push_back(rot);
        }
        std::vector<bool> finished(faces_.size(), false);
        using SortTuple = std::tuple<double, Quat, int>;
        std::vector<SortTuple> sortme;
        for (int i = 0; i < (int)faces_.size(); i++) {
            Quat cm2 = faces_[i].centermass();
            sortme.emplace_back(cm0.dist(cm2), cm2, i);
        }
        std::sort(sortme.begin(), sortme.end(),
            [](const SortTuple& a, const SortTuple& b){ return std::get<0>(a) < std::get<0>(b); });
        for (int ii = 0; ii < (int)faces_.size(); ii++) {
            int i = std::get<2>(sortme[ii]);
            if (!finished[i]) {
                finished[i] = true;
                for (const auto& rot : simplerot) {
                    Face f2 = faces_[i].rotate(rot);
                    Quat cm2 = f2.centermass();
                    for (int kk = ii+1; kk < (int)faces_.size(); kk++) {
                        if (std::get<0>(sortme[kk]) - std::get<0>(sortme[ii]) > eps) break;
                        int k = std::get<2>(sortme[kk]);
                        if (!finished[k] && cm2.dist(std::get<1>(sortme[kk])) < eps) {
                            finished[k] = true;
                            faces_[k] = f2;
                            break;
                        }
                    }
                }
            }
        }
    }

    // 9. Shortest edge
    shortestEdge = 1e99;
    for (const auto& face : faces_)
        for (int j = 0; j < face.length; j++) {
            int k = (j+1) % face.length;
            double t = face.get(j).dist(face.get(k));
            if (t < shortestEdge) shortestEdge = t;
        }

    // 10. Set up notation mapper types
    addNotationMapper_ = "";
    setReidOrSpeffzOrder_ = false;
    if (shape=='c' && sawface && !sawedge && !sawvertex) {
        addNotationMapper_ = "NxNxNCubeMapper";
        setReidOrSpeffzOrder_ = true;
    }
    if (shape=='c' && sawvertex && !sawface && !sawedge)
        addNotationMapper_ = "SkewbMapper";
    if (shape=='t' && (sawvertex || sawface) && !sawedge)
        addNotationMapper_ = "PyraminxOrTetraminxMapper";
    if (shape=='o' && sawface) {
        notationMapperOwned_ = std::make_shared<FaceRenamingMapper>(
            swizzler_,
            FaceNameSwizzler(std::vector<std::string>{"F","D","L","BL","R","U","BR","B"}));
        notationMapper = notationMapperOwned_.get();
        if (!sawedge && !sawvertex) addNotationMapper_ = "FTOMapper";
    }
    if (shape=='d' && sawface) {
        addNotationMapper_ = "MegaminxMapper";
        notationMapperOwned_ = std::make_shared<FaceRenamingMapper>(
            swizzler_,
            FaceNameSwizzler(std::vector<std::string>{
                "U","F","R","C","A","L","E","BF","BR","BL","I","D"}));
        notationMapper = notationMapperOwned_.get();
    }
}

PuzzleGeometry::~PuzzleGeometry() = default;

// ── Helper methods ────────────────────────────────────────────────────────────

std::string PuzzleGeometry::header(const std::string& comment) const {
    return comment + copyright_str + "\n" + comment + "\n";
}

int PuzzleGeometry::getfaceindex(int facenum) const {
    return facenum / stickersPerFace;
}

int PuzzleGeometry::upperStringToBitSet(const std::string& geo) const {
    int r = 0;
    for (char c : geo) r |= 1 << (c - 'A');
    return r;
}

std::string PuzzleGeometry::keyface2(const Quat& cm) const {
    std::string s;
    for (const auto& mps : *movePlaneSets) {
        if (mps.empty()) continue;
        double dv = cm.dot(mps[0]);
        int t=0, b=1;
        while (b*2 <= (int)mps.size()) b*=2;
        for (; b>0; b>>=1)
            if (t+b <= (int)mps.size() && dv > mps[t+b-1].a) t+=b;
        // encode t
        if (t < 47) {
            s += (char)(33+t);
        } else if (t < 47+47*47) {
            s += (char)(33+47+(t/47)-1);
            s += (char)(33+(t%47));
        } else {
            s += (char)(33+47+((t-47)/(47*47))-1);
            s += (char)(33+47+((t-47)/47)%47);
            s += (char)(33+(t%47));
        }
    }
    return s;
}

std::string PuzzleGeometry::keyface(const Face& f) const {
    return keyface2(f.centermass());
}

std::vector<int> PuzzleGeometry::keyface3(const Face& f) const {
    Quat cm = f.centermass();
    std::vector<int> r;
    for (const auto& mps : *movePlaneSets) {
        if (mps.empty()) continue;
        double dv = cm.dot(mps[0]);
        int t=0, b=1;
        while (b*2 <= (int)mps.size()) b*=2;
        for (; b>0; b>>=1)
            if (t+b <= (int)mps.size() && dv > mps[t+b-1].a) t+=b;
        r.push_back(t);
    }
    return r;
}

int PuzzleGeometry::findface(const Quat& cm) const {
    std::string key = keyface2(cm);
    auto it = faceListHash_->find(key);
    if (it == faceListHash_->end()) throw std::runtime_error("Face not found");
    const auto& arr = it->second;
    if (arr.size() == 1) return arr[0];
    for (int i = 0; i+1 < (int)arr.size(); i++) {
        int face2 = arr[i];
        if (std::abs(cm.dist((*faceCenterMass_)[face2])) < eps) return face2;
    }
    return arr.back();
}

bool PuzzleGeometry::graybyori(int cubie) const {
    int ori = (int)cubies[cubie].size();
    if (!duplicatedCubies_.empty() && duplicatedCubies_[cubie]) ori = 1;
    return (ori==1 && (options_.grayCenters || !options_.includeCenterOrbits)) ||
           (ori==2 && (options_.grayEdges   || !options_.includeEdgeOrbits)) ||
           (ori>2  && (options_.grayCorners || !options_.includeCornerOrbits));
}

bool PuzzleGeometry::skipbyori(int cubie) const {
    int ori = (int)cubies[cubie].size();
    if (!duplicatedCubies_.empty() && duplicatedCubies_[cubie]) ori = 1;
    return (ori==1 && !options_.includeCenterOrbits) ||
           (ori==2 && !options_.includeEdgeOrbits) ||
           (ori>2  && !options_.includeCornerOrbits);
}

bool PuzzleGeometry::skipcubie(int fi) const { return skipbyori(fi); }

bool PuzzleGeometry::omitSet(const std::string& name) const {
    for (const auto& ex : options_.excludeOrbits)
        if (ex == name) return true;
    return false;
}

// ── allstickers ───────────────────────────────────────────────────────────────

void PuzzleGeometry::allstickers() {
    // Expand faces by all base-plane rotations
    faces_ = expandfaces(basePlaneRotations, faces_);
    faceCenterMass_ = std::vector<Quat>(faces_.size());
    for (int i = 0; i < (int)faces_.size(); i++)
        (*faceCenterMass_)[i] = faces_[i].centermass();

    // Split moveplanes into parallel sets
    std::vector<std::vector<Quat>> mps;
    std::vector<Quat> mpn;
    for (const auto& q : movePlanes_) {
        Quat qn = q.makenormal();
        bool wasseen = false;
        for (const auto& mn : mpn)
            if (qn.sameplane(mn.makenormal())) { wasseen=true; break; }
        if (!wasseen) { mpn.push_back(qn); mps.push_back({}); }
    }
    for (const auto& q : movePlanesFiltered_) {
        Quat qn = q.makenormal();
        for (int j = 0; j < (int)mpn.size(); j++) {
            if (qn.sameplane(mpn[j])) { mps[j].push_back(q); break; }
        }
    }
    // normalise planes in each set to face the same direction, then sort
    for (int i = 0; i < (int)mps.size(); i++) {
        Quat goodnormal = mpn[i];
        for (auto& q : mps[i]) {
            q = q.normalizeplane();
            if (q.makenormal().dist(goodnormal) > eps) q = q.smul(-1);
        }
        std::sort(mps[i].begin(), mps[i].end(),
            [](const Quat& a, const Quat& b){ return a.a < b.a; });
    }
    movePlaneSets = mps;
    movePlaneNormals = mpn;

    // For each moveset, gather the rotations and sort by angle
    std::vector<std::vector<Quat>> moverotations(mps.size());
    for (const auto& q : rotations_) {
        if (std::abs(std::abs(q.a) - 1) < eps) continue;
        Quat qn = q.makenormal();
        for (int j = 0; j < (int)mpn.size(); j++) {
            if (qn.sameplane(mpn[j])) { moverotations[j].push_back(q); break; }
        }
    }
    for (int i = 0; i < (int)moverotations.size(); i++) {
        auto& r = moverotations[i];
        if (r.empty()) continue;
        Quat goodnormal = r[0].makenormal();
        for (auto& q : r)
            if (goodnormal.dist(q.makenormal()) > eps) q = q.smul(-1);
        std::sort(r.begin(), r.end(),
            [](const Quat& a, const Quat& b){ return a.angle() < b.angle(); });
        if (r[0].dot(mpn[i]) < 0) std::reverse(r.begin(), r.end());
    }
    moveRotations_ = moverotations;
    std::vector<int> mso;
    for (const auto& mr : moverotations) mso.push_back(1 + (int)mr.size());
    movesetorders = mso;

    // Build movesetgeos
    std::vector<MoveSetGeo> msgs;
    for (int i = 0; i < (int)mps.size(); i++) {
        Quat p0 = mpn[i];
        std::string posname, postype, negname, negtype;
        for (const auto& gn : geometryNormals_) {
            double d = p0.dot(std::get<0>(gn));
            if (std::abs(d-1) < eps) { posname=std::get<1>(gn); postype=std::get<2>(gn); }
            if (std::abs(d+1) < eps) { negname=std::get<1>(gn); negtype=std::get<2>(gn); }
        }
        msgs.emplace_back(posname, postype, negname, negtype, 1+(int)mps[i].size());
        std::string gtype = postype;
        if (!addNotationMapper_.empty()) {
            if (addNotationMapper_ == "NxNxNCubeMapper" && gtype == "f") {
                notationMapperOwned_ = std::make_shared<NxNxNCubeMapper>(1+(int)mps[i].size());
                notationMapper = notationMapperOwned_.get();
                addNotationMapper_ = "";
            }
            if (addNotationMapper_ == "SkewbMapper" && !mps[0].empty() && mps[0].size()==1) {
                notationMapperOwned_ = std::make_shared<SkewbNotationMapper>(swizzler_);
                notationMapper = notationMapperOwned_.get();
                addNotationMapper_ = "";
            }
            if (addNotationMapper_ == "PyraminxOrTetraminxMapper") {
                if (mps[0].size()==2 &&
                    std::abs(mps[0][0].a - 0.333333333333333) < 1e-6 &&
                    std::abs(mps[0][1].a - 1.66666666666667) < 1e-6) {
                    notationMapperOwned_ = std::make_shared<PyraminxNotationMapper>(swizzler_);
                } else {
                    notationMapperOwned_ = std::make_shared<TetraminxNotationMapper>(swizzler_);
                }
                notationMapper = notationMapperOwned_.get();
                addNotationMapper_ = "";
            }
            if (addNotationMapper_ == "MegaminxMapper" && gtype == "f") {
                if (1+(int)mps[i].size() == 3) {
                    auto prev = notationMapperOwned_;
                    notationMapperOwned_ = std::make_shared<MegaminxScramblingNotationMapper>(prev);
                    notationMapper = notationMapperOwned_.get();
                }
                addNotationMapper_ = "";
            }
            if (addNotationMapper_ == "FTOMapper" && gtype == "f") {
                if (1+(int)mps[i].size() == 3) {
                    auto prev = notationMapperOwned_;
                    notationMapperOwned_ = std::make_shared<FTONotationMapper>(prev, swizzler_);
                    notationMapper = notationMapperOwned_.get();
                }
                addNotationMapper_ = "";
            }
        }
    }
    movesetgeos = msgs;

    // Build face list hash (key→[sticker indices])
    FaceHash facelisthash;
    for (int i = 0; i < (int)faces_.size(); i++) {
        std::string s = keyface(faces_[i]);
        auto& arr = facelisthash[s];
        arr.push_back(i);
        if ((int)arr.size() == baseFaceCount_) {
            // split core cubies
            for (int suff = 0; suff < (int)arr.size(); suff++) {
                std::string s2 = s + " " + std::to_string(suff);
                facelisthash[s2] = { arr[suff] };
            }
        }
    }
    faceListHash_ = facelisthash;

    // Assign cubies from face list hash
    std::vector<std::vector<int>> cubieList;
    std::vector<int> facetocubie(faces_.size(), -1), facetoord(faces_.size(), -1);
    for (auto& [key, facelist] : *faceListHash_) {
        if ((int)facelist.size() == baseFaceCount_) continue; // split core, skip
        if (facelist.size() > 1) {
            // sort counterclockwise
            std::vector<Quat> cm;
            for (int f : facelist) cm.push_back(faces_[f].centermass());
            Quat cmall = centermassface(cm);
            for (int loops = 0; facelist.size() > 2; loops++) {
                bool changed = false;
                for (int i = 0; i < (int)facelist.size(); i++) {
                    int j = (i+1) % facelist.size();
                    if (cmall.dot(cm[i].cross(cm[j])) < 0) {
                        std::swap(cm[i], cm[j]);
                        std::swap(facelist[i], facelist[j]);
                        changed = true;
                    }
                }
                if (!changed) break;
                if (loops > 1000) throw std::runtime_error("Bad epsilon math");
            }
            // find marked face and put it first
            int bits = 0;
            for (int f : facelist) bits |= 1 << getfaceindex(f);
            int markedface = markedFaceLookup_[bits];
            int mini = -1;
            for (int i = 0; i < (int)facelist.size(); i++)
                if (getfaceindex(facelist[i]) == markedface) mini = i;
            if (mini < 0) throw std::runtime_error("Could not find marked face in list");
            if (mini != 0) {
                auto tmp = facelist;
                for (int i = 0; i < (int)facelist.size(); i++)
                    facelist[i] = tmp[(mini+i) % facelist.size()];
            }
        }
        for (int j = 0; j < (int)facelist.size(); j++) {
            facetocubie[facelist[j]] = (int)cubieList.size();
            facetoord[facelist[j]] = j;
        }
        cubieList.push_back(facelist);
    }
    cubies = cubieList;
    faceToCubie_ = facetocubie;
    faceToCubieOrd_ = facetoord;

    // Calculate orbits
    const std::vector<std::string> typenames = {"?","CENTERS","EDGES","CORNERS","C4RNER","C5RNER"};
    std::vector<std::string> cubiesetnames;
    std::vector<int> cubietypecounts(6, 0);
    std::vector<int> orbitoris;
    std::vector<bool> seen(cubies.size(), false);
    int cubiesetnum = 0;
    std::vector<int> cubiesetnums(cubies.size(), -1);
    std::vector<int> cubieordnums(cubies.size(), -1);
    std::vector<int> cubieords;
    std::vector<int> cubievaluemap(cubies.size(), -1);
    std::vector<std::vector<int>> cubiesetcubies;

    auto getcolorkey = [&](int cubienum) {
        std::string s;
        for (int f : cubies[cubienum]) {
            if (!s.empty()) s += " ";
            s += std::to_string(getfaceindex(f));
        }
        return s;
    };

    for (int i = 0; i < (int)cubies.size(); i++) {
        if (cubies[i].empty() || seen[i]) continue;
        std::map<std::string,int> cubiekeymap;
        int cubievalueid = 0;
        cubieords.push_back(0);
        cubiesetcubies.push_back({});
        int facecnt = (int)cubies[i].size();
        int typectr = cubietypecounts[facecnt < 6 ? facecnt : 0]++;
        std::string tname = (facecnt<6) ? typenames[facecnt] : "CORE";
        if (facecnt == baseFaceCount_) tname = "CORE";
        tname += (typectr==0 ? "" : std::to_string(typectr+1));
        cubiesetnames.push_back(tname);
        orbitoris.push_back(facecnt);
        std::vector<int> queue = {i};
        seen[i] = true;
        for (int qg = 0; qg < (int)queue.size(); qg++) {
            int cind = queue[qg];
            std::string ckey = getcolorkey(cind);
            if (facecnt > 1 || cubiekeymap.find(ckey)==cubiekeymap.end())
                cubiekeymap[ckey] = cubievalueid++;
            cubievaluemap[cind] = cubiekeymap[ckey];
            cubiesetnums[cind] = cubiesetnum;
            cubiesetcubies[cubiesetnum].push_back(cind);
            cubieordnums[cind] = cubieords[cubiesetnum]++;
            if ((int)queue.size() < (int)rotations_.size()) {
                Quat cm = (*faceCenterMass_)[cubies[cind][0]];
                for (const auto& mr : *moveRotations_) {
                    if (mr.empty()) continue;
                    int tq = faceToCubie_[findface(cm.rotatepoint(mr[0]))];
                    if (!seen[tq]) { queue.push_back(tq); seen[tq]=true; }
                }
            }
        }
        cubiesetnum++;
    }

    // Reid/Speffz order for NxNxN cubes
    if (setReidOrSpeffzOrder_ && 4 <= stickersPerFace) {
        // Reid order for edges and corners on 3x3
        std::vector<std::vector<std::string>> reidorder = {
            {"UF","UR","UB","UL","DF","DR","DB","DL","FR","FL","BR","BL"},
            {"UFR","URB","UBL","ULF","DRF","DFL","DLB","DBR"},
            {"U","L","F","R","B","D"}
        };
        std::map<int,int> reidmap;
        for (const auto& cubie : reidorder)
            for (int j = 0; j < (int)cubie.size(); j++)
                reidmap[upperStringToBitSet(cubie[j])] = j;

        std::vector<std::string> spefffaceorder = {"U","L","F","R","B","D"};
        std::vector<std::string> speffcornerorder = {
            "UBL","URB","UFR","ULF","UBL","ULF","DFL","DLB",
            "ULF","UFR","DRF","DFL","UFR","URB","DBR","DRF",
            "URB","UBL","DLB","DBR","DFL","DRF","DBR","DLB"
        };
        std::map<int,Quat> cornerloc;
        std::map<std::string,int> spefffacelookup;
        std::vector<Quat> speffcornerlocs;
        std::vector<int> speffuncorner = {-1,0,1,0,2,-1,1,-1,3,3,-1,-1,2,-1,-1,-1};

        if (stickersPerFace > 9) {
            for (const auto& vn : vertexNames_)
                cornerloc[upperStringToBitSet(vn.second)] = vn.first;
            for (int i = 0; i < 6; i++)
                spefffacelookup[spefffaceorder[i]] = i;
            for (const auto& co : speffcornerorder)
                speffcornerlocs.push_back(cornerloc[upperStringToBitSet(co)]);
        }

        for (const auto& cubieset : cubiesetcubies) {
            for (int cubienum : cubieset) {
                if ((int)cubies[cubienum].size()==3 || stickersPerFace<=9) {
                    int mask = 0;
                    for (int f : cubies[cubienum])
                        mask |= 1 << (faceNames_[getfaceindex(f)].second[0] - 'A');
                    auto it = reidmap.find(mask);
                    if (it != reidmap.end()) cubieordnums[cubienum] = it->second;
                } else if ((int)cubies[cubienum].size() <= 2) {
                    std::vector<std::pair<int,std::string>> ordset;
                    for (int k = 0; k < (int)cubies[cubienum].size(); k++) {
                        int sticker = cubies[cubienum][k];
                        const std::string& fname = faceNames_[getfaceindex(sticker)].second;
                        auto fit = spefffacelookup.find(fname);
                        if (fit == spefffacelookup.end()) continue;
                        int facekey = fit->second;
                        double bestdist = 1e20;
                        int bestmask = 0;
                        Quat cubieloc = faces_[sticker].centermass();
                        for (int ii = 0; ii < 4; ii++) {
                            double t = cubieloc.dist(speffcornerlocs[4*facekey+ii]);
                            if (t + eps < bestdist) { bestdist=t; bestmask=1<<ii; }
                            else if (t < bestdist + eps) bestmask |= 1<<ii;
                        }
                        bestmask = speffuncorner[bestmask];
                        if (bestmask >= 0) {
                            int speffind = 4*facekey + bestmask;
                            ordset.push_back({speffind, speffcornerorder[speffind]});
                        }
                    }
                    if (!ordset.empty()) {
                        if ((int)cubies[cubienum].size()==1) {
                            cubieordnums[cubienum] = ordset[0].first;
                        } else if (ordset.size()==2 && ordset[0].second==ordset[1].second) {
                            int k=0;
                            const std::string& corn = ordset[0].second;
                            std::string f0c = spefffaceorder[ordset[0].first>>2];
                            std::string f1c = spefffaceorder[ordset[1].first>>2];
                            while (k<3 && (f0c[0]==corn[k] || f1c[0]==corn[k])) k++;
                            if (k==3) throw std::runtime_error("Internal error in Speffz");
                            k = (k+1)%3;
                            if (f0c[0]==corn[k]) cubieordnums[cubienum]=ordset[0].first;
                            else cubieordnums[cubienum]=ordset[1].first;
                        }
                    }
                }
            }
        }
    }

    cubieSetNums_     = cubiesetnums;
    cubieOrdNums_     = cubieordnums;
    cubieSetNames_    = cubiesetnames;
    cubieOrbitSizes_  = cubieords;
    orbitOrientations_= orbitoris;
    cubieValueMap_    = cubievaluemap;
    cubieSetCubies_   = cubiesetcubies;

    if (options_.fixedPieceType) {
        for (int i = 0; i < (int)cubies.size(); i++) {
            int sz = (int)cubies[i].size();
            if ((options_.fixedPieceType=='v' && sz>2) ||
                (options_.fixedPieceType=='e' && sz==2) ||
                (options_.fixedPieceType=='f' && sz==1)) {
                fixedCubie_ = i; break;
            }
        }
        if (fixedCubie_ < 0)
            throw std::runtime_error(std::string("Could not find cubie of type ") +
                                     options_.fixedPieceType);
    }
}

// ── genperms ──────────────────────────────────────────────────────────────────

void PuzzleGeometry::genperms() {
    if (!cmovesBySlice.empty()) return;
    auto& moverotations = *moveRotations_;
    duplicatedFaces_.assign(faces_.size(), 0);
    duplicatedCubies_.assign(cubies.size(), 0);

    if (options_.orientCenters) {
        for (int k = 0; k < (int)cubies.size(); k++) {
            if ((int)cubies[k].size() != 1) continue;
            int kk = cubies[k][0];
            int i = getfaceindex(kk);
            Quat center = baseFaces_[i].centermass();
            if (center.dist((*faceCenterMass_)[kk]) < eps) {
                int bits = (1<<i)|(1<<baseFaceCount_);
                int towards = markedFaceLookup_[bits];
                Quat normal = basePlanes_[towards].makenormal();
                double hiv = -1e99;
                int hii = -1;
                for (int ii = 0; ii < faces_[kk].length; ii++) {
                    Quat pt = faces_[kk].get(ii);
                    double t = normal.dot(pt.sub(center));
                    if (t > hiv) { hiv=t; hii=ii; }
                }
                int hii2 = (hii+1) % faces_[kk].length;
                if (std::abs(normal.dot(faces_[kk].get(hii2).sub(center)) - hiv) < eps)
                    hii = hii2;
                if (hii != 0) {
                    std::vector<Quat> qs(faces_[kk].length);
                    for (int ii=0; ii<faces_[kk].length; ii++)
                        qs[ii] = faces_[kk].get((ii+hii) % faces_[kk].length);
                    faces_[kk] = Face(qs);
                }
                int o = (int)baseFaces_[i].length;
                for (int m = 1; m < o; m++) cubies[k].push_back(cubies[k][m-1]);
                duplicatedFaces_[kk] = o;
                duplicatedCubies_[k] = o;
                (*orbitOrientations_)[(*cubieSetNums_)[k]] = o;
            }
        }
    }

    std::vector<std::vector<std::vector<int>>> cmovesbyslice;
    for (int k = 0; k < (int)(*movePlaneSets).size(); k++) {
        const auto& moveplaneset = (*movePlaneSets)[k];
        std::vector<int> slicenum;
        int maxslice = (int)moveplaneset.size();
        std::vector<int> slicecnts(maxslice+2, 0);
        int bhi = 1;
        while (bhi*2 <= (int)moveplaneset.size()) bhi*=2;
        for (int i = 0; i < (int)faces_.size(); i++) {
            int t = 0;
            if (!moveplaneset.empty()) {
                double dv = (*faceCenterMass_)[i].dot(moveplaneset[0]);
                for (int b=bhi; b>0; b>>=1)
                    if (t+b<=(int)moveplaneset.size() && dv>moveplaneset[t+b-1].a) t+=b;
                t = (int)moveplaneset.size() - t;
            }
            slicenum.push_back(t);
            while ((int)slicecnts.size() <= t) slicecnts.push_back(0);
            slicecnts[t]++;
        }
        std::vector<std::vector<int>> axiscmoves(slicecnts.size());
        std::vector<bool> cubiedone(cubies.size(), false);
        for (int i = 0; i < (int)faces_.size(); i++) {
            if (slicenum[i] < 0) continue;
            std::vector<int> b = { faceToCubie_[i], faceToCubieOrd_[i] };
            Quat cm = (*faceCenterMass_)[i];
            Quat ocm = cm;
            int fi2 = i;
            int sc = slicenum[fi2];
            for (;;) {
                slicenum[fi2] = -1;
                Quat cm2 = cm.rotatepoint(moverotations[k][0]);
                if (cm2.dist(ocm) < eps) break;
                fi2 = findface(cm2);
                b.push_back(faceToCubie_[fi2]);
                b.push_back(faceToCubieOrd_[fi2]);
                cm = cm2;
            }
            // oriented center handling
            if ((int)b.size() > 2 && options_.orientCenters &&
                ((int)cubies[b[0]].size()==1 || duplicatedCubies_[b[0]]>1)) {
                if ((*faceCenterMass_)[i].dist(baseFaces_[getfaceindex(i)].centermass()) < eps) {
                    Face face1 = faces_[cubies[b[0]][0]];
                    for (int ii = 0; ii < (int)b.size(); ii += 2) {
                        const Face& face0 = faces_[cubies[b[ii]][0]];
                        int o = -1;
                        for (int jj = 0; jj < face1.length; jj++)
                            if (face0.get(jj).dist(face1.get(0)) < eps) { o=jj; break; }
                        if (o < 0) throw std::runtime_error("Couldn't find rotation of center faces");
                        b[ii+1] = o;
                        face1 = face1.rotate(moverotations[k][0]);
                    }
                }
            }
            if ((int)b.size()==2 && options_.orientCenters) {
                double dir = (*faceCenterMass_)[i].dot((*movePlaneNormals)[k]);
                for (int ii=1; ii<(*movesetorders)[k]; ii++) {
                    if (dir > 0) { b.push_back(b[0]); b.push_back(ii); }
                    else { b.push_back(b[0]); b.push_back(((*movesetorders)[k]-ii)%(*movesetorders)[k]); }
                }
            }
            if ((int)b.size() > 2 && !cubiedone[b[0]]) {
                if ((int)b.size() != 2 * (*movesetorders)[k])
                    throw std::runtime_error("Bad length in perm gen");
                for (int v : b) axiscmoves[sc].push_back(v);
            }
            for (int j = 0; j < (int)b.size(); j+=2) cubiedone[b[j]] = true;
        }
        cmovesbyslice.push_back(axiscmoves);
    }
    cmovesBySlice = cmovesbyslice;

    if (options_.moveList) {
        std::vector<ParsedMove> pml;
        for (const auto& mv : *options_.moveList)
            pml.push_back(parsemove(mv.toString()));
        parsedMoveList = pml;
    }
    faceListHash_.reset();
    faceCenterMass_.reset();
}

// ── parseMove ─────────────────────────────────────────────────────────────────

PuzzleGeometry::ParsedMove PuzzleGeometry::parseMove(const Move& move) const {
    auto bmOpt = notationMapper->notationToInternal(move);
    if (!bmOpt) throw std::runtime_error(std::string("Bad move ") + move.family);
    Move bm = *bmOpt;
    std::string grip = bm.family;
    bool fullrotation = false;
    if (!grip.empty() && grip.back()=='v' && grip[0]<='Z') {
        if (bm.innerLayer || bm.outerLayer)
            throw std::runtime_error("Cannot use prefix with full cube rotations");
        grip.pop_back();
        fullrotation = true;
    }
    if (!grip.empty() && grip.back()=='w' && grip[0]<='Z') {
        grip.pop_back();
        for (auto& c : grip) c = (char)std::tolower((unsigned char)c);
    }
    std::string geoname = swizzler_.unswizzle(grip);
    MoveSetGeo geo; int msi = -1; bool firstgrip = false;
    for (int i = 0; i < (int)movesetgeos->size(); i++) {
        const auto& g = (*movesetgeos)[i];
        if (geoname == std::get<0>(g)) { firstgrip=true; geo=g; msi=i; }
        if (geoname == std::get<2>(g)) { firstgrip=false; geo=g; msi=i; }
    }
    if (msi < 0) throw std::runtime_error(std::string("Bad grip in move ") + move.family);
    int loslice=1, hislice=1;
    bool isLower = !grip.empty() && grip[0]>='a' && grip[0]<='z';
    if (isLower) hislice=2;
    if (bm.outerLayer) loslice = bm.outerLayer;
    if (bm.innerLayer) {
        if (!bm.outerLayer) {
            hislice = bm.innerLayer;
            if (!isLower) loslice = hislice;
        } else {
            hislice = bm.innerLayer;
        }
    }
    loslice--; hislice--;
    const auto& mps = (*movePlaneSets)[msi];
    if (fullrotation) { loslice=0; hislice=(int)mps.size(); }
    if (loslice<0 || loslice>(int)mps.size() || hislice<0 || hislice>(int)mps.size())
        throw std::runtime_error("Bad slice spec");
    return { std::nullopt, msi, loslice, hislice, firstgrip, bm.amount };
}

PuzzleGeometry::ParsedMove PuzzleGeometry::parsemove(const std::string& mv) const {
    Move m = Move::fromString(mv);
    auto r = parseMove(m);
    std::get<0>(r) = mv;
    return r;
}

// ── getMoveFromBits ───────────────────────────────────────────────────────────

PGTransform PuzzleGeometry::getMoveFromBits(
    const std::vector<int>& moverange, int amount, bool inverted,
    const std::vector<std::vector<int>>& axiscmoves,
    const std::vector<int>* setmoves, int movesetorder)
{
    std::vector<std::vector<int>> perms, oris;
    for (int len : *cubieOrbitSizes_) {
        auto iv = iota_cached(len);
        perms.emplace_back(iv.begin(), iv.end());
        oris.push_back(std::vector<int>(len, 0));
    }

    for (int m = moverange[0]; m <= moverange[1]; m++) {
        const auto& slicecmoves = axiscmoves[m];
        for (int j = 0; j < (int)slicecmoves.size(); j += 2*movesetorder) {
            std::vector<int> mperm(slicecmoves.begin()+j, slicecmoves.begin()+j+2*movesetorder);
            int setnum = (*cubieSetNums_)[mperm[0]];
            for (int ii = 0; ii < (int)mperm.size(); ii+=2)
                mperm[ii] = (*cubieOrdNums_)[mperm[ii]];
            int inc = 2, oinc = 3;
            if (inverted) { inc = (int)mperm.size()-2; oinc = (int)mperm.size()-1; }
            for (int ii = 0; ii < (int)mperm.size(); ii+=2) {
                perms[setnum][mperm[(ii+inc)%mperm.size()]] = mperm[ii];
                int ori = (*orbitOrientations_)[setnum];
                if (ori > 1 && !options_.fixedOrientation) {
                    oris[setnum][mperm[ii]] =
                        (mperm[(ii+oinc)%mperm.size()] - mperm[(ii+1)%mperm.size()] +
                         2*ori) % ori;
                }
            }
        }
    }

    std::vector<PGOrbit> moveorbits;
    for (int ii = 0; ii < (int)cubieSetNames_->size(); ii++) {
        if (setmoves && !(*setmoves)[ii]) continue;
        int ori = (*orbitOrientations_)[ii];
        if (ori == 1 || options_.fixedOrientation) {
            moveorbits.push_back(PGOrbit(perms[ii], oris[ii], 1));
        } else {
            int n = (int)oris[ii].size();
            std::vector<int> no(n);
            for (int jj = 0; jj < n; jj++) no[jj] = oris[ii][perms[ii][jj]];
            moveorbits.push_back(PGOrbit(perms[ii], std::move(no), ori));
        }
    }
    PGTransform mv(std::move(moveorbits));
    if (amount != 1) mv = mv.mulScalar(amount);
    return mv;
}

// ── getmovesets ───────────────────────────────────────────────────────────────
// Returns flat array: [lo0, hi0, mult0, lo1, hi1, mult1, ...]

std::vector<int> PuzzleGeometry::getmovesets(int k) const {
    int slices = (int)(*movePlaneSets)[k].size();
    std::vector<int> r;
    if (parsedMoveList) {
        for (const auto& pm : *parsedMoveList) {
            if (std::get<1>(pm) != k) continue;
            if (std::get<4>(pm)) {
                r.push_back(std::get<2>(pm)); r.push_back(std::get<3>(pm));
            } else {
                r.push_back(slices - std::get<3>(pm));
                r.push_back(slices - std::get<2>(pm));
            }
            r.push_back(std::get<5>(pm));
        }
    } else {
        const auto& msg = (*movesetgeos)[k];
        bool isTetra = std::get<1>(msg) != std::get<3>(msg);
        if (options_.vertexMoves && isTetra && !options_.allMoves) {
            for (int i = 0; i < slices; i++) {
                if (std::get<1>(msg) != "v") {
                    if (options_.outerBlockMoves) { r.push_back(i+1); r.push_back(slices); }
                    else { r.push_back(i+1); r.push_back(i+1); }
                } else {
                    if (options_.outerBlockMoves) { r.push_back(0); r.push_back(i); }
                    else { r.push_back(i); r.push_back(i); }
                }
                r.push_back(1);
            }
        } else {
            for (int i = 0; i <= slices; i++) {
                if (!options_.allMoves && i+i == slices) continue;
                if (options_.outerBlockMoves) {
                    if (i+i > slices) { r.push_back(i); r.push_back(slices); }
                    else              { r.push_back(0); r.push_back(i); }
                } else {
                    r.push_back(i); r.push_back(i);
                }
                r.push_back(1);
            }
        }
    }
    if (fixedCubie_ >= 0) {
        int dep = keyface3(faces_[cubies[fixedCubie_][0]])[k];
        std::vector<int> newr;
        for (int i = 0; i < (int)r.size(); i+=3) {
            int lo=r[i], hi=r[i+1], mult=r[i+2];
            if (dep>=lo && dep<=hi) {
                if (lo==0)      { lo=hi+1; hi=slices; }
                else if (hi==slices) { hi=lo-1; lo=0; }
                else throw std::runtime_error("fixed cubie option would disconnect move");
            }
            bool found = false;
            for (int j=0; j<(int)newr.size(); j+=3)
                if (newr[j]==lo && newr[j+1]==hi && newr[j+2]==mult) { found=true; break; }
            if (!found) { newr.push_back(lo); newr.push_back(hi); newr.push_back(mult); }
        }
        r = newr;
    }
    return r;
}

bool PuzzleGeometry::diffmvsets(const std::vector<int>& a, const std::vector<int>& b,
                                  int slices, bool neg) const {
    for (int i = 0; i < (int)a.size(); i+=3) {
        bool found = false;
        for (int j = 0; !found && j < (int)b.size(); j+=3) {
            if (neg) {
                found = a[i]+b[j+1]==slices && a[i+1]+b[j]==slices && a[i+2]==b[j+2];
            } else {
                found = a[i]==b[j] && a[i+1]==b[j+1] && a[i+2]==b[j+2];
            }
        }
        if (!found) return true;
    }
    return false;
}

// ── getOrbitsDef ─────────────────────────────────────────────────────────────

PGOrbitsDef PuzzleGeometry::getOrbitsDef(bool fortwisty, bool includemoves) {
    std::vector<int> setmoves;
    if (fortwisty)
        setmoves.assign(cubieSetNames_->size(), 1);
    else
        setmoves.assign(cubieSetNames_->size(), 0);

    // Build mps (move sets per axis), flat: [lo,hi,mult,...]
    std::vector<std::vector<int>> mps;
    std::vector<int> addrot(movePlaneSets->size(), 0);
    for (int k = 0; k < (int)movePlaneSets->size(); k++) {
        mps.push_back(getmovesets(k));
        if (options_.addRotations) addrot[k] = 1;
    }

    // Check which axes already have a rotation
    std::vector<bool> hasrotation(movePlaneSets->size(), false);
    for (int k = 0; k < (int)movePlaneSets->size(); k++) {
        int slices = (int)(*movePlaneSets)[k].size();
        const auto& ms = mps[k];
        for (int i = 0; i < (int)ms.size(); i+=3)
            if (ms[i]==0 && ms[i+1]==slices) hasrotation[k]=true;
    }

    // Complex rotation-preservation logic for move lists / fixed pieces
    if (options_.addRotations && (options_.moveList || options_.fixedPieceType)) {
        addrot.assign(movePlaneSets->size(), 0);
        for (int i = 0; i < (int)moveRotations_->size(); i++) {
            if (hasrotation[i]) { addrot[i]=3; continue; }
            for (int k = 0; k < (int)movePlaneSets->size(); k++) {
                Quat nn = (*movePlaneNormals)[k];
                for (int ii=1; ii*2<=(int)(*movesetorders)[i]; ii++) {
                    nn = nn.rotatepoint((*moveRotations_)[i][0]);
                    if (addrot[i] & ii) continue;
                    int found=-1; bool neg=false;
                    for (int j=0; j<(int)movePlaneNormals->size(); j++) {
                        if (nn.dist((*movePlaneNormals)[j]) < eps) { found=j; break; }
                        if (nn.dist((*movePlaneNormals)[j].smul(-1)) < eps) { found=j; neg=true; break; }
                    }
                    if (found<0) throw std::runtime_error("Could not find rotation");
                    if (mps[found].size()!=mps[k].size() ||
                        (*movePlaneSets)[k].size()!=(*movePlaneSets)[found].size() ||
                        diffmvsets(mps[found],mps[k],(int)(*movePlaneSets)[found].size(),neg))
                        addrot[i] |= ii;
                }
            }
        }
        for (int i = 0; i < (int)moveRotations_->size(); i++) {
            if (addrot[i]==0) addrot[i]=1;
            else if (addrot[i]==1) {
                if ((*movesetorders)[i] > 3) addrot[i]=2;
                else addrot[i]=0;
            } else if (addrot[i]==3) addrot[i]=0;
            else throw std::runtime_error("Impossible addrot val");
        }
    }
    for (int k = 0; k < (int)movePlaneSets->size(); k++) {
        if (addrot[k] != 0 && !hasrotation[k]) {
            mps[k].push_back(0);
            mps[k].push_back((int)(*movePlaneSets)[k].size());
            mps[k].push_back(addrot[k]);
        }
    }

    // Mark which cubie sets are moved
    for (int k = 0; k < (int)movePlaneSets->size(); k++) {
        const auto& ms = mps[k];
        int movesetorder = (*movesetorders)[k];
        // collect allbits
        std::vector<bool> allbits((*movePlaneSets)[k].size()+1, false);
        for (int i=0; i<(int)ms.size(); i+=3)
            for (int j=ms[i]; j<=ms[i+1]; j++) allbits[j]=true;
        for (int i=0; i<(int)cmovesBySlice[k].size(); i++) {
            if (!allbits[i]) continue;
            const auto& slicecmoves = cmovesBySlice[k][i];
            for (int j=0; j<(int)slicecmoves.size(); j+=2*movesetorder) {
                if (skipcubie(slicecmoves[j])) continue;
                setmoves[(*cubieSetNums_)[slicecmoves[j]]] = 1;
            }
        }
    }

    std::vector<std::string> setnames;
    std::vector<PGOrbitDef> setdefs;
    for (int i = 0; i < (int)cubieSetNames_->size(); i++) {
        if (!setmoves[i]) continue;
        if (omitSet((*cubieSetNames_)[i])) { setmoves[i]=0; continue; }
        setnames.push_back((*cubieSetNames_)[i]);
        setdefs.push_back(PGOrbitDef((*cubieOrbitSizes_)[i],
            options_.fixedOrientation ? 1 : (*orbitOrientations_)[i]));
    }

    std::vector<PGOrbit> solved;
    for (int i = 0; i < (int)cubieSetNames_->size(); i++) {
        if (!setmoves[i]) continue;
        if (omitSet((*cubieSetNames_)[i])) continue;
        int sz = (*cubieOrbitSizes_)[i];
        std::vector<int> p(sz, -1), o(sz, 0);
        for (int j = 0; j < sz; j++) {
            if (fortwisty) { p[j]=j; }
            else {
                int cubie = (*cubieSetCubies_)[i][j];
                p[(*cubieOrdNums_)[cubie]] = (*cubieValueMap_)[cubie];
            }
        }
        solved.push_back(PGOrbit(p, o, options_.fixedOrientation ? 1 : (*orbitOrientations_)[i]));
    }

    std::vector<std::string> movenames;
    std::vector<bool> forcenames;
    std::vector<PGTransform> moves;
    std::vector<bool> isrots;
    if (includemoves) {
        for (int k = 0; k < (int)movePlaneSets->size(); k++) {
            int slices = (int)(*movePlaneSets)[k].size();
            const auto& ms = mps[k];
            const auto& geo = (*movesetgeos)[k];
            for (int i = 0; i < (int)ms.size(); i+=3) {
                std::vector<int> movebits = {ms[i], ms[i+1]};
                std::optional<std::string> nameoverride;
                bool inverted = false;
                if (parsedMoveList) {
                    for (const auto& pm : *parsedMoveList) {
                        if (std::get<1>(pm) != k) continue;
                        std::vector<int> r;
                        if (std::get<4>(pm)) r={std::get<2>(pm),std::get<3>(pm)};
                        else r={slices-std::get<3>(pm),slices-std::get<2>(pm)};
                        if (r[0]==movebits[0] && r[1]==movebits[1]) {
                            nameoverride = std::get<0>(pm);
                            inverted = !std::get<4>(pm);
                        }
                    }
                }
                if (nameoverride) {
                    movenames.push_back(*nameoverride);
                    forcenames.push_back(true);
                } else {
                    auto [name, inv] = getmovename(geo, movebits, slices);
                    inverted = inv;
                    if (ms[i+2] == 1) movenames.push_back(name);
                    else movenames.push_back(name + std::to_string(ms[i+2]));
                    forcenames.push_back(false);
                }
                isrots.push_back(movebits[0]==0 && movebits[1]==slices);
                auto mv = getMoveFromBits(movebits, ms[i+2], inverted,
                    cmovesBySlice[k], &setmoves, (*movesetorders)[k]);
                moves.push_back(std::move(mv));
            }
        }
    }

    PGOrbitsDef r(setnames, setdefs, VisibleState(solved), movenames, moves, isrots, forcenames);
    if (options_.optimizeOrbits) r = r.optimize();
    if (options_.scrambleAmount != 0) r.scramble(options_.scrambleAmount);
    return r;
}

// ── Utility methods ───────────────────────────────────────────────────────────

std::vector<Perm> PuzzleGeometry::getMovesAsPerms() {
    auto od = getOrbitsDef(false);
    std::vector<Perm> result;
    for (const auto& mv : od.moveops) result.push_back(mv.toPerm());
    return result;
}

KTransformationData PuzzleGeometry::getScramble(int n) {
    auto od = getOrbitsDef(false);
    return od.toKTransformationData(od.getScrambleTransformation(n));
}

Perm PuzzleGeometry::getsolved() const {
    std::vector<int> r;
    for (int i = 0; i < baseFaceCount_; i++)
        for (int j = 0; j < stickersPerFace; j++)
            r.push_back(i);
    return Perm(r);
}

std::optional<Move> PuzzleGeometry::unswizzle(const Move& mv) const {
    auto newmv = notationMapper->notationToInternal(mv);
    if (!newmv) return std::nullopt;
    std::string newfam = swizzler_.unswizzle(newmv->family);
    Move result = *newmv;
    result.family = newfam;
    return result;
}

std::string PuzzleGeometry::textForTwizzleExplorer() const {
    std::ostringstream ss;
    ss << "Faces " << basePlaneRotations.size() << "\n"
       << "Stickers per face " << stickersPerFace << "\n"
       << "Short edge " << shortestEdge << "\n"
       << "Cubies " << cubies.size() << "\n"
       << "Edge distance " << edgeDistance_ << "\n"
       << "Vertex distance " << vertexDistance_;
    return ss.str();
}

// ── Output methods ────────────────────────────────────────────────────────────

std::string PuzzleGeometry::writeksolve(const std::string& name) const {
    // Cast away const for getOrbitsDef (it doesn't modify logical state)
    PGOrbitsDef od = const_cast<PuzzleGeometry*>(this)->getOrbitsDef(false);
    auto lines = od.toKsolve(name, notationMapper);
    std::string r = header("# ");
    for (const auto& l : lines) r += l + "\n";
    return r;
}

std::string PuzzleGeometry::writegap() {
    auto od = getOrbitsDef(false);
    std::vector<std::string> r, mvs;
    for (int i = 0; i < (int)od.moveops.size(); i++) {
        std::string movename = od.movenames[i];
        if (!od.forcenames[i])
            movename = "M_" + externalName(*notationMapper, movename);
        else
            movename = "M_" + movename;
        bool doinv = false;
        if (!movename.empty() && movename.back()=='\'') {
            movename.pop_back(); doinv=true;
        }
        mvs.push_back(movename);
        if (doinv) r.push_back(movename + ":=" + od.moveops[i].toPerm().inv().toGap() + ";");
        else       r.push_back(movename + ":=" + od.moveops[i].toPerm().toGap() + ";");
    }
    r.push_back("Gen:=[");
    std::string genline;
    for (int i=0; i<(int)mvs.size(); i++) { if(i) genline+=","; genline+=mvs[i]; }
    r.push_back(genline);
    r.push_back("];");
    auto ip = od.solved.identicalPieces();
    std::string ipline = "ip:=[";
    for (int i=0; i<(int)ip.size(); i++) {
        if (i) ipline+=",";
        ipline+="[";
        for (int j=0; j<(int)ip[i].size(); j++) {
            if(j) ipline+=",";
            ipline+=std::to_string(ip[i][j]+1);
        }
        ipline+="]";
    }
    ipline+="];";
    r.push_back(ipline);
    r.push_back("# Size(Group(Gen));");
    r.push_back("# Size(Stabilizer(Group(Gen), ip, OnTuplesSets));");
    r.push_back("");
    std::string result = header("# ");
    for (const auto& l : r) result += l + "\n";
    return result;
}

std::string PuzzleGeometry::writemathematica() {
    auto od = getOrbitsDef(false);
    std::vector<std::string> r, mvs;
    r.push_back("(* " + std::string(copyright_str) + " *)");
    for (int i = 0; i < (int)od.moveops.size(); i++) {
        std::string movename = "m" + externalName(*notationMapper, od.movenames[i]);
        bool doinv = false;
        if (!movename.empty() && movename.back()=='\'') {
            movename.pop_back(); doinv=true;
        }
        mvs.push_back(movename);
        if (doinv) r.push_back(movename+"="+od.moveops[i].toPerm().inv().toMathematica()+";");
        else       r.push_back(movename+"="+od.moveops[i].toPerm().toMathematica()+";");
    }
    std::string genline = "gen={";
    for (int i=0; i<(int)mvs.size(); i++) { if(i) genline+=","; genline+=mvs[i]; }
    genline += "};";
    r.push_back(genline);
    std::string result;
    for (const auto& l : r) result += l + "\n";
    return result;
}

void PuzzleGeometry::writeSchreierSims(std::function<void(const std::string&)> tw) {
    auto od = getOrbitsDef(false);
    BigInt as = od.reassemblySize();
    tw("Reassembly size is " + std::to_string((long long)as));
    auto perms = getMovesAsPerms();
    BigInt ss = schreierSims(perms, tw);
    double r = as / ss;
    tw("Ratio is " + std::to_string((long long)r));
}

void PuzzleGeometry::showcanon(std::function<void(const std::string&)> disp) {
    ::showcanon(getOrbitsDef(false), disp);
}

// ── project2d ─────────────────────────────────────────────────────────────────

std::tuple<Quat,Quat,Quat> PuzzleGeometry::project2d(
    int facen, int edgen, const std::vector<Quat>& targvec) const
{
    const auto& face = faceNames_[facen].first;
    int edgen2 = (edgen+1) % face.size();
    const Quat& plane = basePlanes_[facen];
    Quat x0 = face[edgen2].sub(face[edgen]);
    double olen = x0.len();
    x0 = x0.normalize();
    Quat y0 = x0.cross(plane).normalize();
    Quat delta = targvec[1].sub(targvec[0]);
    double len = delta.len() / olen;
    delta = delta.normalize();
    double cosr = delta.b, sinr = delta.c;
    Quat x1 = x0.smul(cosr).sub(y0.smul(sinr)).smul(len);
    Quat y1 = y0.smul(cosr).sum(x0.smul(sinr)).smul(len);
    Quat off(0, targvec[0].b - x1.dot(face[edgen]),
                targvec[0].c - y1.dot(face[edgen]), 0);
    return {x1, y1, off};
}

// ── getOrientationRotation ────────────────────────────────────────────────────

Quat PuzzleGeometry::getOrientationRotation(
    const FaceBasedOrientationDescription& desc) const
{
    const auto& [feat1name, dir1arr] = desc[0];
    const auto& [feat2name, dir2arr] = desc[1];
    Quat direction1(0, dir1arr[0], -dir1arr[1], dir1arr[2]);
    Quat direction2(0, dir2arr[0], -dir2arr[1], dir2arr[2]);
    Quat feature1, feature2;
    bool found1=false, found2=false;
    std::string g1 = swizzler_.unswizzle(feat1name);
    std::string g2 = swizzler_.unswizzle(feat2name);
    for (const auto& gn : geometryNormals_) {
        if (std::get<1>(gn)==g1) { feature1=std::get<0>(gn); found1=true; }
        if (std::get<1>(gn)==g2) { feature2=std::get<0>(gn); found2=true; }
    }
    if (!found1) throw std::runtime_error("Could not find feature " + feat1name);
    if (!found2) throw std::runtime_error("Could not find feature " + feat2name);
    Quat r1 = feature1.pointrotation(direction1);
    Quat feature2rot = feature2.rotatepoint(r1);
    Quat r2 = feature2rot.unproject(direction1)
                          .pointrotation(direction2.unproject(direction1));
    return r2.mul(r1);
}

Quat PuzzleGeometry::getInitial3DRotation() const {
    FaceBasedOrientationDescription desc;
    bool found = false;
    if (options_.puzzleOrientation) {
        desc = *options_.puzzleOrientation;
        found = true;
    } else if (options_.puzzleOrientations) {
        auto it = options_.puzzleOrientations->find(baseFaceCount_);
        if (it != options_.puzzleOrientations->end()) { desc = it->second; found=true; }
    }
    if (!found) {
        auto defs = defaultOrientations();
        auto it = defs.find(baseFaceCount_);
        if (it == defs.end()) throw std::runtime_error("No default orientation");
        desc = it->second;
    }
    return getOrientationRotation(desc);
}

// ── generate2dmapping ─────────────────────────────────────────────────────────

std::function<std::vector<double>(int, const Quat&)>
PuzzleGeometry::generate2dmapping(int w, int h, int trim, bool threed, double twodshrink)
{
    w -= 2*trim; h -= 2*trim;
    const auto& face0 = faceNames_[0].first;
    int polyn = (int)face0.size();

    auto extendedges = [&](std::vector<std::array<double,2>>& a, int n) {
        double dx = a[1][0]-a[0][0], dy = a[1][1]-a[0][1];
        double ang = 2*M_PI/n;
        double cosa = std::cos(ang), sina = std::sin(ang);
        for (int i=2; i<n; i++) {
            double ndx = dx*cosa + dy*sina;
            dy = dy*cosa - dx*sina;
            dx = ndx;
            a.push_back({a[i-1][0]+dx, a[i-1][1]+dy});
        }
    };

    // First pass: find bounds
    std::map<std::string, std::vector<std::array<double,2>>> edges;
    double minx=0, miny=0, maxx=1, maxy=0;
    edges[net_[0][0]] = {{1.0,0.0},{0.0,0.0}};
    extendedges(edges[net_[0][0]], polyn);
    for (const auto& neti : net_) {
        const std::string& f0 = neti[0];
        for (int j=1; j<(int)neti.size(); j++) {
            const std::string& f1 = neti[j];
            if (f1.empty() || edges.count(f1)) continue;
            auto& ef0 = edges[f0];
            edges[f1] = {ef0[j%polyn], ef0[(j+polyn-1)%polyn]};
            extendedges(edges[f1], polyn);
        }
    }
    for (auto& [f, es] : edges)
        for (auto& e : es) {
            minx=std::min(minx,e[0]); maxx=std::max(maxx,e[0]);
            miny=std::min(miny,e[1]); maxy=std::max(maxy,e[1]);
        }
    double sc = std::min((double)w/(maxx-minx), (double)h/(maxy-miny));
    double xoff = 0.5*(w - sc*(maxx+minx));
    double yoff = 0.5*(h - sc*(maxy+miny));

    // Second pass: compute geos
    std::map<std::string, std::tuple<Quat,Quat,Quat>> geos;
    std::map<std::string, std::vector<std::array<double,2>>> edges2;
    std::vector<int> connectat(baseFaceCount_, 0);
    edges2[net_[0][0]] = {{sc+xoff, yoff},{xoff, yoff}};
    extendedges(edges2[net_[0][0]], polyn);
    geos[faceNames_[0].second] = project2d(0, 0, {
        Quat(0, edges2[net_[0][0]][0][0], edges2[net_[0][0]][0][1], 0),
        Quat(0, edges2[net_[0][0]][1][0], edges2[net_[0][0]][1][1], 0) });
    connectat[0] = 0;

    // Build a fast face-name-to-index lookup
    std::map<std::string,int> fnIdx;
    for (int j=0; j<(int)faceNames_.size(); j++) fnIdx[faceNames_[j].second]=j;

    for (const auto& neti : net_) {
        const std::string& f0 = neti[0];
        int gfi = fnIdx.count(f0) ? fnIdx[f0] : -1;
        if (gfi<0) continue;
        const auto& thisface = faceNames_[gfi].first;
        for (int j=1; j<(int)neti.size(); j++) {
            const std::string& f1 = neti[j];
            if (f1.empty() || edges2.count(f1)) continue;
            auto& ef0 = edges2[f0];
            edges2[f1] = {ef0[j%polyn], ef0[(j+polyn-1)%polyn]};
            extendedges(edges2[f1], polyn);
            int caf0 = connectat[gfi];
            Quat mp = thisface[(caf0+j)%polyn].sum(thisface[(caf0+j+polyn-1)%polyn]).smul(0.5);
            // find edge name at mp
            int epi = findelement(edgeNames_, mp);
            const std::string& edgename = edgeNames_[epi].second;
            // splitByFaceNames using swizzler
            auto el = swizzler_.splitByFaceNames(edgename);
            // el is vector<int> of face indices; find name of the "other" face
            std::string gf1name;
            for (int idx : el) {
                const std::string& cname = faceNames_[idx].second;
                if (cname != f0) { gf1name=cname; break; }
            }
            int gf1i = fnIdx.count(gf1name) ? fnIdx[gf1name] : -1;
            if (gf1i<0) continue;
            const auto& otherface = faceNames_[gf1i].first;
            for (int k=0; k<(int)otherface.size(); k++) {
                Quat mp2 = otherface[k].sum(otherface[(k+1)%polyn]).smul(0.5);
                if (mp2.dist(mp) <= eps) {
                    auto& ef0_2 = edges2[f0];
                    Quat p1(0, ef0_2[(j+polyn-1)%polyn][0], ef0_2[(j+polyn-1)%polyn][1], 0);
                    Quat p2(0, ef0_2[j%polyn][0], ef0_2[j%polyn][1], 0);
                    connectat[gf1i] = k;
                    geos[gf1name] = project2d(gf1i, k, {p2, p1});
                    break;
                }
            }
        }
    }

    // Get initial 3D rotation for threed mode
    Quat rot = getInitial3DRotation();
    double hix=0, hiy=0;
    for (auto face : faces_) {
        if (threed) face = face.rotate(rot);
        for (int j=0; j<face.length; j++) {
            hix = std::max(hix, std::abs(face.get(j).b));
            hiy = std::max(hiy, std::abs(face.get(j).c));
        }
    }
    double sc2 = std::min((double)h/hiy/2, (double)(w-trim)/hix/4);

    auto mappt2d = [=, geos=std::move(geos)](int fn, const Quat& q) -> std::vector<double> {
        if (threed) {
            Quat qr = q.rotatepoint(rot);
            double xoff2 = 0.5*trim + 0.25*w;
            double xmul = basePlanes_[fn].rotateplane(rot).d < 0 ? 1 : -1;
            return { trim + w*0.5 + xmul*(xoff2 - qr.b*sc2),
                     trim + h*0.5 + qr.c*sc2 };
        } else {
            auto git = geos.find(faceNames_[fn].second);
            if (git == geos.end()) return {0,0};
            const auto& g = git->second;
            const Quat& g0=std::get<0>(g); const Quat& g1=std::get<1>(g); const Quat& g2=std::get<2>(g);
            return { trim + twodshrink*q.dot(g0) + g2.b,
                     trim + h - twodshrink*q.dot(g1) - g2.c };
        }
    };
    return mappt2d;
}

// ── generatesvg ───────────────────────────────────────────────────────────────

std::string PuzzleGeometry::generatesvg(int w, int h, int trim, bool threed) {
    auto mappt2d = generate2dmapping(w, h, trim, threed);
    auto pos = getsolved();
    std::vector<std::string> colormap(baseFaceCount_);
    for (int i=0; i<baseFaceCount_; i++) colormap[i] = colors_.at(faceNames_[i].second);

    std::vector<std::vector<std::vector<double>>> facegeo;
    for (int i=0; i<(int)faces_.size(); i++) {
        int facenum = i / stickersPerFace;
        std::vector<std::vector<double>> fg;
        for (int j=0; j<faces_[i].length; j++) fg.push_back(mappt2d(facenum, faces_[i].get(j)));
        facegeo.push_back(fg);
    }

    auto drawedges = [](const std::string& id,
                        const std::vector<std::vector<double>>& pts,
                        const std::string& color) {
        std::string s = "<polygon id=\"" + id + "\" class=\"sticker\" "
                        "style=\"fill: " + color + "\" points=\"";
        for (const auto& p : pts) s += std::to_string(p[0])+" "+std::to_string(p[1])+" ";
        s += "\"/>\n";
        return s;
    };

    std::string svgbody;
    for (int j=0; j<baseFaceCount_; j++) {
        svgbody += "<g><title>" + faceNames_[j].second + "</title>\n";
        for (int ii=0; ii<stickersPerFace; ii++) {
            int i = j*stickersPerFace+ii;
            int cubie = faceToCubie_[i];
            int cubieori = faceToCubieOrd_[i];
            int cubiesetnum = (*cubieSetNums_)[cubie];
            int cubieord = (*cubieOrdNums_)[cubie];
            std::string color = graybyori(cubie) ? "#808080" : colormap[pos.p[i]];
            std::string id = (*cubieSetNames_)[cubiesetnum] + "-l" + std::to_string(cubieord)
                             + "-o" + std::to_string(cubieori);
            svgbody += drawedges(id, facegeo[i], color);
            if (!duplicatedFaces_.empty() && duplicatedFaces_[i]) {
                for (int jj=1; jj<duplicatedFaces_[i]; jj++) {
                    std::string id2 = (*cubieSetNames_)[cubiesetnum] + "-l" + std::to_string(cubieord)
                                      + "-o" + std::to_string(jj);
                    svgbody += drawedges(id2, facegeo[i], color);
                }
            }
        }
        svgbody += "</g>";
    }
    return "<svg id=\"svg\" xmlns=\"http://www.w3.org/2000/svg\" "
           "xmlns:xlink=\"http://www.w3.org/1999/xlink\" viewBox=\"0 0 800 500\">\n"
           "<style type=\"text/css\"><![CDATA[.sticker { stroke: #000000; "
           "stroke-width: 1px; }]]></style>\n" + svgbody + "</svg>";
}

// ── get3d ─────────────────────────────────────────────────────────────────────

StickerDat PuzzleGeometry::get3d() {
    StickerDat result;
    Quat rot = getInitial3DRotation();
    double maxdist = 0.52 * baseFaces_[0].get(0).len();
    for (int i=0; i<(int)baseFaces_.size(); i++) {
        Face coords = baseFaces_[i].rotate(rot);
        result.faces.push_back({ toFaceCoords(coords, maxdist), faceNames_[i].second });
    }
    for (int i=0; i<(int)faces_.size(); i++) {
        int facenum = i / stickersPerFace;
        int cubie = faceToCubie_[i];
        int cubieori = faceToCubieOrd_[i];
        int cubiesetnum = (*cubieSetNums_)[cubie];
        int cubieord = (*cubieOrdNums_)[cubie];
        std::string color = graybyori(cubie) ? "#808080" : colors_.at(faceNames_[facenum].second);
        Face coords = faces_[i].rotate(rot);
        result.stickers.push_back({
            toFaceCoords(coords, maxdist), color,
            (*cubieSetNames_)[cubiesetnum], cubieord, cubieori, facenum, false });
        if (!duplicatedFaces_.empty() && duplicatedFaces_[i]) {
            Face fcoords = coords;
            int rotdist = fcoords.length / duplicatedFaces_[i];
            for (int jj=1; jj<duplicatedFaces_[i]; jj++) {
                for (int k=0; k<rotdist; k++) fcoords = fcoords.rotateforward();
                result.stickers.push_back({
                    toFaceCoords(fcoords, maxdist), color,
                    (*cubieSetNames_)[cubiesetnum], cubieord, jj, facenum, true });
            }
        }
    }
    for (int i=0; i<(int)movesetgeos->size(); i++) {
        const auto& msg = (*movesetgeos)[i];
        int order = (*movesetorders)[i];
        for (const auto& gn : geometryNormals_) {
            if (std::get<0>(msg)==std::get<1>(gn) && std::get<1>(msg)==std::get<2>(gn)) {
                result.axis.push_back({
                    toCoords(std::get<0>(gn).rotatepoint(rot), 1),
                    Move(std::get<0>(msg), 1), order });
                result.axis.push_back({
                    toCoords(std::get<0>(gn).rotatepoint(rot).smul(-1), 1),
                    Move(std::get<2>(msg), 1), order });
            }
        }
    }
    return result;
}
