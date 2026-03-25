#pragma once
#include "NotationMapper.h"

// Passes every move through unchanged.
class NullMapper : public NotationMapper {
public:
    std::optional<Move> notationToInternal(const Move& move) const override { return move; }
    std::optional<Move> notationToExternal(const Move& move) const override { return move; }
};
