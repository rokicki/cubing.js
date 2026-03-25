#pragma once
// Move.h — local replacement for cubing/alg Move and QuantumMove types.
// Convention for layers: 0 means "not specified" (i.e. null/undefined in TS).
// Layers are 1-indexed when specified.

#include <string>
#include <stdexcept>
#include <cctype>

struct QuantumMove {
    std::string family;
    int innerLayer = 0; // 0 = not set
    int outerLayer = 0; // 0 = not set

    QuantumMove() = default;
    QuantumMove(std::string f, int inner = 0, int outer = 0)
        : family(std::move(f)), innerLayer(inner), outerLayer(outer) {}

    bool isIdentical(const QuantumMove& o) const {
        return family == o.family &&
               innerLayer == o.innerLayer &&
               outerLayer == o.outerLayer;
    }

    std::string toString() const {
        std::string r;
        if (outerLayer != 0 && innerLayer != 0) {
            if (outerLayer == innerLayer)
                r = std::to_string(outerLayer);
            else
                r = std::to_string(outerLayer) + "-" + std::to_string(innerLayer);
        } else if (innerLayer != 0) {
            r = std::to_string(innerLayer);
        }
        return r + family;
    }
};

struct Move {
    std::string family;
    int innerLayer = 0; // 0 = not set
    int outerLayer = 0; // 0 = not set
    int amount = 1;

    Move() = default;

    // Move("U", 2)
    Move(std::string f, int amt)
        : family(std::move(f)), amount(amt) {}

    // Move(QuantumMove("U", 2, 1), 3)
    Move(QuantumMove q, int amt)
        : family(std::move(q.family)),
          innerLayer(q.innerLayer),
          outerLayer(q.outerLayer),
          amount(amt) {}

    QuantumMove quantum() const { return {family, innerLayer, outerLayer}; }

    // Parse a move string such as "U", "U'", "U2", "2U", "2-3R", "Rv", "R++"
    static Move fromString(const std::string& s) {
        int i = 0;
        int n = (int)s.size();
        int outerLayer = 0, innerLayer = 0;

        // Optional numeric layer prefix
        if (i < n && std::isdigit((unsigned char)s[i])) {
            int v = 0;
            while (i < n && std::isdigit((unsigned char)s[i]))
                v = v * 10 + (s[i++] - '0');
            if (i < n && s[i] == '-') {
                outerLayer = v;
                i++;
                innerLayer = 0;
                while (i < n && std::isdigit((unsigned char)s[i]))
                    innerLayer = innerLayer * 10 + (s[i++] - '0');
            } else {
                // "2U" style — treat as both inner and outer (single layer slice)
                innerLayer = outerLayer = v;
            }
        }

        // Family: letters, '+', '-' (for R++/R--)
        int famStart = i;
        while (i < n && (std::isalpha((unsigned char)s[i]) || s[i] == '+' || s[i] == '_'))
            i++;
        if (i == famStart)
            throw std::runtime_error("Move::fromString: no family in '" + s + "'");
        std::string fam = s.substr(famStart, i - famStart);

        // Optional amount: digits or '
        int amt = 1;
        if (i < n && s[i] == '\'') {
            amt = -1;
            i++;
        } else if (i < n && std::isdigit((unsigned char)s[i])) {
            amt = 0;
            while (i < n && std::isdigit((unsigned char)s[i]))
                amt = amt * 10 + (s[i++] - '0');
        }

        return Move(QuantumMove(fam, innerLayer, outerLayer), amt);
    }

    std::string toString() const {
        std::string r;
        if (outerLayer != 0 && innerLayer != 0) {
            if (outerLayer == innerLayer)
                r = std::to_string(outerLayer);
            else
                r = std::to_string(outerLayer) + "-" + std::to_string(innerLayer);
        } else if (innerLayer != 0) {
            r = std::to_string(innerLayer);
        }
        r += family;
        if (amount == -1)      r += '\'';
        else if (amount != 1)  r += std::to_string(amount);
        return r;
    }

    bool operator==(const Move& o) const {
        return family == o.family && innerLayer == o.innerLayer &&
               outerLayer == o.outerLayer && amount == o.amount;
    }
    bool operator!=(const Move& o) const { return !(*this == o); }
};
