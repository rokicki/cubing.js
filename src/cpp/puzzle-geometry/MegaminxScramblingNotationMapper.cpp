#include "MegaminxScramblingNotationMapper.h"
#include <cmath>

MegaminxScramblingNotationMapper::MegaminxScramblingNotationMapper(
    std::shared_ptr<NotationMapper> child)
    : child_(std::move(child)) {}

std::optional<Move> MegaminxScramblingNotationMapper::notationToInternal(const Move& move) const {
    if (!move.innerLayer && !move.outerLayer) {
        if (std::abs(move.amount) == 1) {
            if (move.family == "R++" || move.family == "R_PLUSPLUS_")
                return Move(QuantumMove("L", 3, 2), -2 * move.amount);
            if (move.family == "R--")
                return Move(QuantumMove("L", 3, 2),  2 * move.amount);
            if (move.family == "D++" || move.family == "D_PLUSPLUS_")
                return Move(QuantumMove("U", 3, 2), -2 * move.amount);
            if (move.family == "D--")
                return Move(QuantumMove("U", 3, 2),  2 * move.amount);
        }
        if (move.family == "y") return Move("Uv", move.amount);
        if (move.family == "x" && std::abs(move.amount) == 2)
            return Move("ERv", move.amount / 2);
    }
    return child_->notationToInternal(move);
}

std::optional<Move> MegaminxScramblingNotationMapper::notationToExternal(const Move& move) const {
    if (move.family == "ERv" && std::abs(move.amount) == 1)
        return Move(QuantumMove("x", move.innerLayer, move.outerLayer), move.amount * 2);
    if (move.family == "ILv" && std::abs(move.amount) == 1)
        return Move(QuantumMove("x", move.innerLayer, move.outerLayer), -move.amount * 2);
    if (move.family == "Uv")
        return Move(QuantumMove("y", move.innerLayer, move.outerLayer), move.amount);
    if (move.family == "Dv")
        return Move("y", -move.amount);
    return child_->notationToExternal(move);
}
