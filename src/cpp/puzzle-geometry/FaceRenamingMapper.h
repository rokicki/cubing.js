#pragma once
#include "NotationMapper.h"
#include "FaceNameSwizzler.h"

class FaceRenamingMapper : public NotationMapper {
public:
    FaceNameSwizzler internalNames;
    FaceNameSwizzler externalNames;

    FaceRenamingMapper(FaceNameSwizzler internal, FaceNameSwizzler external);

    std::string convertString(const std::string& grip,
                              const FaceNameSwizzler& a,
                              const FaceNameSwizzler& b) const;

    Move convert(const Move& move,
                 const FaceNameSwizzler& a,
                 const FaceNameSwizzler& b) const;

    std::optional<Move> notationToInternal(const Move& move) const override;
    std::optional<Move> notationToExternal(const Move& move) const override;
};
