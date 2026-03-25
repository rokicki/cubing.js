#pragma once
#include "Move.h"
#include "KPuzzleTypes.h"
#include <memory>
#include <optional>

// Abstract base — mirrors the NotationMapper interface in TS.
class NotationMapper {
public:
    virtual ~NotationMapper() = default;

    // Returns nullopt when the move cannot be mapped.
    virtual std::optional<Move> notationToInternal(const Move& move) const = 0;
    virtual std::optional<Move> notationToExternal(const Move& move) const = 0;
};

// Remap move names in a KPuzzleDefinition from internal to external notation.
KPuzzleDefinition remapKPuzzleDefinition(
    const KPuzzleDefinition& internalDef,
    const NotationMapper& mapper);
