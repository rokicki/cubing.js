#include "FTONotationMapper.h"

FTONotationMapper::FTONotationMapper(std::shared_ptr<NotationMapper> child,
                                     const FaceNameSwizzler& sw)
    : child_(std::move(child)), sw_(sw) {}

std::optional<Move> FTONotationMapper::notationToInternal(const Move& move) const {
    if (move.family == "T" && !move.innerLayer && !move.outerLayer)
        return Move(QuantumMove("FLRv", move.innerLayer, move.outerLayer), move.amount);
    return child_->notationToInternal(move);
}

std::optional<Move> FTONotationMapper::notationToExternal(const Move& move) const {
    std::string fam = move.family;
    if (!fam.empty() && fam.back() == 'v') fam.pop_back();
    if (sw_.spinmatch(fam, "FLUR"))
        return Move(QuantumMove("T", move.innerLayer, move.outerLayer), move.amount);
    return child_->notationToExternal(move);
}
