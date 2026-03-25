#pragma once
#include "NotationMapper.h"
#include <memory>

class MegaminxScramblingNotationMapper : public NotationMapper {
public:
    explicit MegaminxScramblingNotationMapper(std::shared_ptr<NotationMapper> child);

    std::optional<Move> notationToInternal(const Move& move) const override;
    std::optional<Move> notationToExternal(const Move& move) const override;

private:
    std::shared_ptr<NotationMapper> child_;
};
