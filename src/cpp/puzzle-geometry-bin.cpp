// puzzle-geometry-bin.cpp — CLI driver for the puzzle-geometry library.
//
// Usage:
//   puzzle-geometry-bin [OPTIONS] --ksolve|--svg|--gap|--mathematica|--ss|--canon|--3d PUZZLE
//
// PUZZLE is either a named puzzle (e.g. "3x3x3") or a geometric description
// (e.g. "c f 0" for a 2x2x2 cube).
//
// Subcommand flags:
//   --ksolve         Print KSolve (.tws) output
//   --svg            Print SVG (add --3d for three-dimensional format)
//   --gap            Print GAP output
//   --mathematica    Print Mathematica output
//   --ss             Run Schreier-Sims order calculation
//   --canon          Print canonical string analysis
//   --3d             Print 3D sticker data (JSON-like)
//
// Puzzle options:
//   --optimize          Optimize orbits
//   --rotations         Include full-puzzle rotations as moves
//   --allmoves          Include all moves (e.g. slice moves for 3x3x3)
//   --outerblockmoves   Use outer block moves
//   --vertexmoves       Prefer vertex moves (tetrahedral puzzles)
//   --nocorners         Ignore corners
//   --noedges           Ignore edges
//   --nocenters         Ignore centers
//   --graycorners       Gray corners
//   --grayedges         Gray edges
//   --graycenters       Gray centers
//   --noorientation     Ignore piece orientations
//   --orientcenters     Give centers an orientation
//   --fixcorner         Auto-fix a corner in place
//   --fixedge           Auto-fix an edge in place
//   --fixcenter         Auto-fix a center in place
//   --scramble N        Apply N random moves as a scramble
//   --moves M1,M2,...   Restrict to the given comma-separated move list
//   --omit S1,S2,...    Omit the named orbit sets
//   -v / --verbose      Increase verbosity
//   -q / --quiet        Set verbosity to 0
//   -h / --help         Show this help

#include "puzzle-geometry/PuzzleGeometry.h"
#include "puzzle-geometry/Options.h"
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// ── small helpers ─────────────────────────────────────────────────────────────

static void usage(const char* prog, int code = 0) {
    std::ostream& out = (code == 0) ? std::cout : std::cerr;
    out << "Usage: " << prog << " [OPTIONS] <subcommand> PUZZLE\n"
           "\n"
           "Subcommands (exactly one required):\n"
           "  --ksolve          Print KSolve (.tws) output\n"
           "  --svg             Print SVG\n"
           "  --gap             Print GAP output\n"
           "  --mathematica     Print Mathematica output\n"
           "  --ss              Run Schreier-Sims order calculation\n"
           "  --canon           Print canonical string analysis\n"
           "  --3d              Print 3D sticker data\n"
           "\n"
           "Puzzle options:\n"
           "  --optimize           Optimize orbits\n"
           "  --rotations          Include full-puzzle rotations as moves\n"
           "  --allmoves           Include all moves\n"
           "  --outerblockmoves    Use outer block moves\n"
           "  --vertexmoves        Prefer vertex moves (tetrahedra)\n"
           "  --nocorners          Ignore corners\n"
           "  --noedges            Ignore edges\n"
           "  --nocenters          Ignore centers\n"
           "  --graycorners        Gray corners\n"
           "  --grayedges          Gray edges\n"
           "  --graycenters        Gray centers\n"
           "  --noorientation      Ignore piece orientations\n"
           "  --orientcenters      Give centers an orientation\n"
           "  --fixcorner          Fix a corner in place\n"
           "  --fixedge            Fix an edge in place\n"
           "  --fixcenter          Fix a center in place\n"
           "  --scramble N         Apply N random moves as a scramble\n"
           "  --moves M1,M2,...    Restrict to these moves\n"
           "  --omit  S1,S2,...    Omit these orbit sets\n"
           "  -v / --verbose       Increase verbosity\n"
           "  -q / --quiet         Set verbosity to 0\n"
           "  -h / --help          Show this help\n"
           "\n"
           "Known puzzle names:\n";
    for (const auto& [name, _] : getPG3DNamedPuzzles())
        out << "  " << name << "\n";
    std::exit(code);
}

// Split a comma-separated string into tokens.
static std::vector<std::string> splitComma(const std::string& s) {
    std::vector<std::string> result;
    std::stringstream ss(s);
    std::string token;
    while (std::getline(ss, token, ','))
        if (!token.empty())
            result.push_back(token);
    return result;
}

// ── main ──────────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
    const char* progName = argv[0];

    // ── Subcommand ────────────────────────────────────────────────────────────
    enum class Subcommand { None, KSolve, SVG, GAP, Mathematica, SS, Canon, ThreeD };
    Subcommand subcommand = Subcommand::None;
    bool svg3d = false;

    // ── Options ───────────────────────────────────────────────────────────────
    PuzzleGeometryOptions opts;
    int verbosity = 1; // default: print comment header

    std::string puzzleArg;

    // ── Parse arguments ───────────────────────────────────────────────────────
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];

        // Subcommands
        if (a == "--ksolve") {
            subcommand = Subcommand::KSolve;
        } else if (a == "--svg") {
            subcommand = Subcommand::SVG;
            verbosity = 0;
        } else if (a == "--gap") {
            subcommand = Subcommand::GAP;
        } else if (a == "--mathematica") {
            subcommand = Subcommand::Mathematica;
        } else if (a == "--ss") {
            subcommand = Subcommand::SS;
        } else if (a == "--canon") {
            subcommand = Subcommand::Canon;
        } else if (a == "--3d") {
            // --3d is both a subcommand and a modifier for --svg
            if (subcommand == Subcommand::SVG)
                svg3d = true;
            else if (subcommand == Subcommand::None)
                subcommand = Subcommand::ThreeD;
            else
                svg3d = true; // tolerate --3d after --svg
        }

        // Boolean options
        else if (a == "--optimize")         { opts.optimizeOrbits      = true; }
        else if (a == "--rotations")        { opts.addRotations         = true; }
        else if (a == "--allmoves")         { opts.allMoves             = true; }
        else if (a == "--outerblockmoves")  { opts.outerBlockMoves      = true; }
        else if (a == "--vertexmoves")      { opts.vertexMoves          = true; }
        else if (a == "--nocorners")        { opts.includeCornerOrbits  = false; }
        else if (a == "--noedges")          { opts.includeEdgeOrbits    = false; }
        else if (a == "--nocenters")        { opts.includeCenterOrbits  = false; }
        else if (a == "--graycorners")      { opts.grayCorners          = true; }
        else if (a == "--grayedges")        { opts.grayEdges            = true; }
        else if (a == "--graycenters")      { opts.grayCenters          = true; }
        else if (a == "--noorientation")    { opts.fixedOrientation     = true; }
        else if (a == "--orientcenters")    { opts.orientCenters        = true; }
        else if (a == "--fixcorner")        { opts.fixedPieceType       = 'v'; }
        else if (a == "--fixedge")          { opts.fixedPieceType       = 'e'; }
        else if (a == "--fixcenter")        { opts.fixedPieceType       = 'f'; }

        // Verbosity
        else if (a == "-v" || a == "--verbose") { verbosity++; }
        else if (a == "-q" || a == "--quiet")   { verbosity = 0; }

        // Value options
        else if (a == "--scramble") {
            if (++i >= argc) { std::cerr << "--scramble requires an argument\n"; return 1; }
            opts.scrambleAmount = std::stoi(argv[i]);
        }
        else if (a == "--moves") {
            if (++i >= argc) { std::cerr << "--moves requires an argument\n"; return 1; }
            std::vector<Move> ml;
            for (const auto& ms : splitComma(argv[i]))
                ml.push_back(Move::fromString(ms));
            opts.moveList = ml;
        }
        else if (a == "--omit") {
            if (++i >= argc) { std::cerr << "--omit requires an argument\n"; return 1; }
            opts.excludeOrbits = splitComma(argv[i]);
        }

        else if (a == "-h" || a == "--help") {
            usage(progName, 0);
        }

        // Unknown flag
        else if (!a.empty() && a[0] == '-') {
            std::cerr << "Unknown option: " << a << "\n";
            usage(progName, 1);
        }

        // Positional: puzzle description
        else {
            if (!puzzleArg.empty()) {
                std::cerr << "Unexpected argument: " << a << "\n";
                return 1;
            }
            puzzleArg = a;
        }
    }

    // ── Validate ──────────────────────────────────────────────────────────────
    if (subcommand == Subcommand::None) {
        std::cerr << "No subcommand given. Use --ksolve, --svg, --gap, --mathematica, --ss, --canon, or --3d.\n";
        usage(progName, 1);
    }
    if (puzzleArg.empty()) {
        std::cerr << "No puzzle specified.\n";
        usage(progName, 1);
    }

    opts.verbosity = verbosity;

    // ── Resolve puzzle description ────────────────────────────────────────────
    // First try named puzzles, then parse as description string.
    const auto& namedPuzzles = getPG3DNamedPuzzles();
    std::string descStr;
    {
        auto it = namedPuzzles.find(puzzleArg);
        descStr = (it != namedPuzzles.end()) ? it->second : puzzleArg;
    }

    auto descOpt = parsePuzzleDescription(descStr);
    if (!descOpt) {
        std::cerr << "Could not parse puzzle description: " << puzzleArg << "\n";
        return 1;
    }

    // ── Comment header (mirroring TS behaviour) ────────────────────────────────
    if (verbosity > 0) {
        std::string cmd;
        for (int i = 0; i < argc; i++) {
            if (i) cmd += ' ';
            cmd += argv[i];
        }
        if (subcommand == Subcommand::Mathematica)
            std::cout << "(* " << cmd << " *)\n";
        else
            std::cout << "# " << cmd << "\n";
    }

    // ── Build PuzzleGeometry ──────────────────────────────────────────────────
    try {
        PuzzleGeometry pg(*descOpt, opts);
        pg.allstickers();
        pg.genperms();

        switch (subcommand) {
            case Subcommand::KSolve:
                std::cout << pg.writeksolve();
                break;
            case Subcommand::SVG:
                std::cout << pg.generatesvg(800, 500, 10, svg3d);
                break;
            case Subcommand::GAP:
                std::cout << pg.writegap();
                break;
            case Subcommand::Mathematica:
                std::cout << pg.writemathematica();
                break;
            case Subcommand::SS:
                pg.writeSchreierSims([](const std::string& s){ std::cout << s << "\n"; });
                break;
            case Subcommand::Canon:
                pg.showcanon([](const std::string& s){ std::cout << s << "\n"; });
                break;
            case Subcommand::ThreeD: {
                // Emit a human-readable representation of the StickerDat.
                StickerDat dat = pg.get3d();
                // Print as simple text (no external JSON library).
                std::cout << "{\n  \"stickers\": [\n";
                for (int si = 0; si < (int)dat.stickers.size(); si++) {
                    const auto& s = dat.stickers[si];
                    std::cout << "    {\"coords\":[";
                    for (int c = 0; c < (int)s.coords.size(); c++) {
                        if (c) std::cout << ",";
                        std::cout << s.coords[c];
                    }
                    std::cout << "],\"color\":\"" << s.color << "\""
                              << ",\"orbit\":\"" << s.orbit << "\""
                              << ",\"ord\":" << s.ord
                              << ",\"ori\":" << s.ori
                              << ",\"face\":" << s.face;
                    if (s.isDup) std::cout << ",\"isDup\":true";
                    std::cout << "}";
                    if (si + 1 < (int)dat.stickers.size()) std::cout << ",";
                    std::cout << "\n";
                }
                std::cout << "  ],\n  \"faces\": [\n";
                for (int fi = 0; fi < (int)dat.faces.size(); fi++) {
                    const auto& f = dat.faces[fi];
                    std::cout << "    {\"coords\":[";
                    for (int c = 0; c < (int)f.coords.size(); c++) {
                        if (c) std::cout << ",";
                        std::cout << f.coords[c];
                    }
                    std::cout << "],\"name\":\"" << f.name << "\"}";
                    if (fi + 1 < (int)dat.faces.size()) std::cout << ",";
                    std::cout << "\n";
                }
                std::cout << "  ],\n  \"axis\": [\n";
                for (int ai = 0; ai < (int)dat.axis.size(); ai++) {
                    const auto& ax = dat.axis[ai];
                    std::cout << "    {\"coordinates\":[";
                    for (int c = 0; c < (int)ax.coordinates.size(); c++) {
                        if (c) std::cout << ",";
                        std::cout << ax.coordinates[c];
                    }
                    std::cout << "],\"quantumMove\":\""
                              << ax.quantumMove.family
                              << "\",\"order\":" << ax.order << "}";
                    if (ai + 1 < (int)dat.axis.size()) std::cout << ",";
                    std::cout << "\n";
                }
                std::cout << "  ]\n}\n";
                break;
            }
            default:
                break;
        }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
