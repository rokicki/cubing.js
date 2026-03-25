#include "FaceRenamingMapper.h"
#include <cctype>

FaceRenamingMapper::FaceRenamingMapper(FaceNameSwizzler internal, FaceNameSwizzler external)
    : internalNames(std::move(internal)), externalNames(std::move(external)) {}

std::string FaceRenamingMapper::convertString(const std::string& grip_in,
                                              const FaceNameSwizzler& a,
                                              const FaceNameSwizzler& b) const {
    std::string grip = grip_in;
    std::string suffix;
    // Strip trailing 'v' (rotation suffix) when grip starts with an uppercase
    if (!grip.empty() && (grip.back() == 'v' || grip.back() == 'w') &&
        grip[0] <= 'Z') {
        suffix = grip.substr(grip.size() - 1);
        grip.pop_back();
    }
    std::string upper;
    upper.reserve(grip.size());
    bool isLower = false;
    for (char c : grip) {
        char u = (char)std::toupper((unsigned char)c);
        if (u != c) isLower = true;
        upper += u;
    }
    std::string converted = b.joinByFaceIndices(a.splitByFaceNames(upper));
    if (isLower) {
        std::string lower;
        lower.reserve(converted.size());
        for (char c : converted)
            lower += (char)std::tolower((unsigned char)c);
        converted = std::move(lower);
    }
    return converted + suffix;
}

Move FaceRenamingMapper::convert(const Move& move,
                                  const FaceNameSwizzler& a,
                                  const FaceNameSwizzler& b) const {
    const std::string& grip = move.family;
    std::string ngrip = convertString(grip, a, b);
    if (grip == ngrip) return move;
    return Move(QuantumMove(ngrip, move.innerLayer, move.outerLayer), move.amount);
}

std::optional<Move> FaceRenamingMapper::notationToInternal(const Move& move) const {
    return convert(move, externalNames, internalNames);
}

std::optional<Move> FaceRenamingMapper::notationToExternal(const Move& move) const {
    return convert(move, internalNames, externalNames);
}
