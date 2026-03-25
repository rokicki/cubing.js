#include "PyraminxNotationMapper.h"

static const std::map<std::string, std::string> pyraminxFamilyMap = {
    {"U","frl"}, {"L","fld"}, {"R","fdr"}, {"B","dlr"},
    {"u","FRL"}, {"l","FLD"}, {"r","FDR"}, {"b","DLR"},
    {"Uv","FRLv"},{"Lv","FLDv"},{"Rv","FDRv"},{"Bv","DLRv"},
    {"D","D"}, {"F","F"}, {"BL","L"}, {"BR","R"},
};
static const std::map<std::string, std::string> pyraminxFamilyMapWCA = {
    {"U","FRL"}, {"L","FLD"}, {"R","FDR"}, {"B","DLR"},
};
static const std::map<std::string, std::string> tetraminxFamilyMap = {
    {"U","FRL"}, {"L","FLD"}, {"R","FDR"}, {"B","DLR"},
    {"u","frl"}, {"l","fld"}, {"r","fdr"}, {"b","dlr"},
    {"Uv","FRLv"},{"Lv","FLDv"},{"Rv","FDRv"},{"Bv","DLRv"},
    {"D","D"}, {"F","F"}, {"BL","L"}, {"BR","R"},
    {"d","d"}, {"f","f"}, {"bl","l"}, {"br","r"},
};

PyraminxNotationMapper::PyraminxNotationMapper(const FaceNameSwizzler& child)
    : child_(child), map_(pyraminxFamilyMap) {}

TetraminxNotationMapper::TetraminxNotationMapper(const FaceNameSwizzler& child)
    : PyraminxNotationMapper(child) {
    wcaHack = true;
    map_ = tetraminxFamilyMap;
}

std::optional<Move> PyraminxNotationMapper::notationToInternal(const Move& move) const {
    if (wcaHack && move.innerLayer == 2 && !move.outerLayer) {
        auto it = pyraminxFamilyMapWCA.find(move.family);
        if (it != pyraminxFamilyMapWCA.end())
            return Move(QuantumMove(it->second, move.innerLayer, move.outerLayer), move.amount);
    }
    auto it = map_.find(move.family);
    if (it != map_.end())
        return Move(QuantumMove(it->second, move.innerLayer, move.outerLayer), move.amount);
    if (move.family == "y")
        return Move("Dv", -move.amount);
    return std::nullopt;
}

std::optional<Move> PyraminxNotationMapper::notationToExternal(const Move& move) const {
    if (wcaHack && move.innerLayer == 2 && !move.outerLayer) {
        for (const auto& [ext, intern] : pyraminxFamilyMapWCA)
            if (child_.spinmatch(move.family, intern))
                return Move(QuantumMove(ext, move.innerLayer, move.outerLayer), move.amount);
    }
    for (const auto& [ext, intern] : map_)
        if (child_.spinmatch(move.family, intern))
            return Move(QuantumMove(ext, move.innerLayer, move.outerLayer), move.amount);
    if (move.family == "Dv")
        return Move("y", -move.amount);
    return std::nullopt;
}
