#include "SkewbNotationMapper.h"
#include <map>

static const std::map<std::string, std::string> skewbFamilyMap = {
    {"U", "UBL"}, {"UL", "ULF"}, {"F", "UFR"}, {"UR", "URB"},
    {"B", "DBL"}, {"D", "DFR"},  {"L", "DLF"}, {"R", "DRB"},
    {"Uv","UBLv"},{"ULv","ULFv"},{"Fv","UFRv"},{"URv","URBv"},
    {"Bv","DBLv"},{"Dv","DFRv"}, {"Lv","DLFv"},{"Rv","DRBv"},
};

SkewbNotationMapper::SkewbNotationMapper(const FaceNameSwizzler& child)
    : child_(child) {}

std::optional<Move> SkewbNotationMapper::notationToInternal(const Move& move) const {
    if (move.innerLayer || move.outerLayer) return std::nullopt;
    auto it = skewbFamilyMap.find(move.family);
    if (it != skewbFamilyMap.end())
        return Move(QuantumMove(it->second, move.outerLayer, move.innerLayer), move.amount);
    if (move.family == "x") return Move("Rv", move.amount);
    if (move.family == "y") return Move("Uv", move.amount);
    if (move.family == "z") return Move("Fv", move.amount);
    return std::nullopt;
}

std::optional<Move> SkewbNotationMapper::notationToExternal(const Move& move) const {
    for (const auto& [ext, intern] : skewbFamilyMap) {
        if (child_.spinmatchv(move.family, intern))
            return Move(QuantumMove(ext, move.innerLayer, move.outerLayer), move.amount);
    }
    if (move.family == "Rv") return Move("x",  move.amount);
    if (move.family == "Lv") return Move("x", -move.amount);
    if (move.family == "Uv") return Move("y",  move.amount);
    if (move.family == "Dv") return Move("y", -move.amount);
    if (move.family == "Fv") return Move("z",  move.amount);
    if (move.family == "Bv") return Move("z", -move.amount);
    return std::nullopt;
}
