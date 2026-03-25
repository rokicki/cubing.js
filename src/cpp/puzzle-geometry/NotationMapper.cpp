#include "NotationMapper.h"

KPuzzleDefinition remapKPuzzleDefinition(
    const KPuzzleDefinition& internalDef,
    const NotationMapper& mapper)
{
    KPuzzleDefinition externalDef = internalDef;
    externalDef.moves.clear();

    for (const auto& [internalMoveName, transformationData] : internalDef.moves) {
        std::string prefix = internalMoveName;
        std::string suffix;
        if (!internalMoveName.empty()) {
            char last = internalMoveName.back();
            if (last == 'v' || last == 'w') {
                prefix = internalMoveName.substr(0, internalMoveName.size() - 1);
                suffix = std::string(1, last);
            }
        }
        auto externalPrefix = mapper.notationToExternal(Move::fromString(prefix));
        if (!externalPrefix) continue;
        std::string externalMoveName = externalPrefix->toString() + suffix;
        if (externalMoveName.empty())
            throw std::runtime_error("Missing external move name for: " + internalMoveName);
        externalDef.moves[externalMoveName] = transformationData;
    }
    return externalDef;
}
