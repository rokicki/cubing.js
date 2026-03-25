#pragma once
#include "NotationMapper.h"
#include "FaceNameSwizzler.h"
#include <memory>

class SkewbNotationMapper : public NotationMapper {
public:
    explicit SkewbNotationMapper(const FaceNameSwizzler& child);

    std::optional<Move> notationToInternal(const Move& move) const override;
    std::optional<Move> notationToExternal(const Move& move) const override;

private:
    const FaceNameSwizzler& child_;
};
