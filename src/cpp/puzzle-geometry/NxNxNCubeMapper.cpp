#include "NxNxNCubeMapper.h"

std::optional<Move> NxNxNCubeMapper::notationToInternal(const Move& move) const {
    const std::string& grip = move.family;
    if (!move.innerLayer && !move.outerLayer) {
        // Rotation aliases
        if (grip == "x") return Move("Rv", move.amount);
        if (grip == "y") return Move("Uv", move.amount);
        if (grip == "z") return Move("Fv", move.amount);
        // Odd-cube slice moves: E/M/S → middle layer
        if ((slices & 1) == 1) {
            int mid = (slices + 1) / 2;
            if (grip == "E") return Move(QuantumMove("D", mid, mid), move.amount);
            if (grip == "M") return Move(QuantumMove("L", mid, mid), move.amount);
            if (grip == "S") return Move(QuantumMove("F", mid, mid), move.amount);
        }
        // Even/wide slice moves: e/m/s → layers 2..slices-1
        if (slices > 2) {
            if (grip == "e") return Move(QuantumMove("D", slices-1, 2), move.amount);
            if (grip == "m") return Move(QuantumMove("L", slices-1, 2), move.amount);
            if (grip == "s") return Move(QuantumMove("F", slices-1, 2), move.amount);
        }
    }
    return move; // pass through unchanged
}

std::optional<Move> NxNxNCubeMapper::notationToExternal(const Move& move) const {
    const std::string& grip = move.family;
    if (!move.innerLayer && !move.outerLayer) {
        if (grip == "Rv") return Move("x",  move.amount);
        if (grip == "Uv") return Move("y",  move.amount);
        if (grip == "Fv") return Move("z",  move.amount);
        if (grip == "Lv") return Move("x", -move.amount);
        if (grip == "Dv") return Move("y", -move.amount);
        if (grip == "Bv") return Move("z", -move.amount);
    }
    return move;
}
