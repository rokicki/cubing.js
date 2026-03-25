#pragma once
#include "NotationMapper.h"
#include "FaceNameSwizzler.h"
#include <memory>

class FTONotationMapper : public NotationMapper {
public:
    FTONotationMapper(std::shared_ptr<NotationMapper> child,
                      const FaceNameSwizzler& sw);

    std::optional<Move> notationToInternal(const Move& move) const override;
    std::optional<Move> notationToExternal(const Move& move) const override;

private:
    std::shared_ptr<NotationMapper> child_;
    const FaceNameSwizzler& sw_;
};
