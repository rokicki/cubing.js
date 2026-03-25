#pragma once
#include "NotationMapper.h"

class NxNxNCubeMapper : public NotationMapper {
public:
    int slices;
    explicit NxNxNCubeMapper(int slices) : slices(slices) {}

    std::optional<Move> notationToInternal(const Move& move) const override;
    std::optional<Move> notationToExternal(const Move& move) const override;
};
