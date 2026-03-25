#pragma once
#include "NotationMapper.h"
#include "FaceNameSwizzler.h"
#include <map>
#include <string>

class PyraminxNotationMapper : public NotationMapper {
public:
    explicit PyraminxNotationMapper(const FaceNameSwizzler& child);

    std::optional<Move> notationToInternal(const Move& move) const override;
    std::optional<Move> notationToExternal(const Move& move) const override;

protected:
    bool wcaHack = false;
    std::map<std::string, std::string> map_;
    const FaceNameSwizzler& child_;
};

class TetraminxNotationMapper : public PyraminxNotationMapper {
public:
    explicit TetraminxNotationMapper(const FaceNameSwizzler& child);
};
