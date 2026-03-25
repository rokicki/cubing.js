#pragma once
#include <string>
#include <map>

// Colour hex strings matching PGColors enum in colors.ts
namespace PGColors {
    inline constexpr const char* White     = "#ffffff";
    inline constexpr const char* Orange    = "#ff8000";
    inline constexpr const char* Green     = "#44ee00";
    inline constexpr const char* Red       = "#ff0000";
    inline constexpr const char* Blue      = "#2266ff";
    inline constexpr const char* Yellow    = "#f4f400";
    inline constexpr const char* LightGray = "#aaaaaa";
    inline constexpr const char* MediumGray= "#888888";
    inline constexpr const char* DarkGray  = "#5c5c5c";
    inline constexpr const char* Purple    = "#8800dd";
    inline constexpr const char* Cream     = "#e8d0a0";
    inline constexpr const char* Pink      = "#ff66cc";
    inline constexpr const char* BoldBlue  = "#0000ff";
    inline constexpr const char* Aqua      = "#3399ff";
    inline constexpr const char* DarkGreen = "#008800";
    inline constexpr const char* Lime      = "#99ff00";
    inline constexpr const char* Teal      = "#007a89";
    inline constexpr const char* Brown     = "#7d3b11";
    inline constexpr const char* Lavender  = "#b9a1ff";
    inline constexpr const char* SeaGreen  = "#5ec4b6";
    inline constexpr const char* Charcoal  = "#292929";
    inline constexpr const char* Burgundy  = "#980000";
    inline constexpr const char* Cerise    = "#d41f69";
}

// Returns color map keyed by face name, indexed by face count (4/6/8/12/20).
inline std::map<int, std::map<std::string, std::string>> defaultPlatonicColorSchemes() {
    return {
        { 4, { {"F", PGColors::Green},  {"D", PGColors::Yellow},
               {"L", PGColors::Red},    {"R", PGColors::Blue} } },
        { 6, { {"U", PGColors::White},  {"F", PGColors::Green},
               {"R", PGColors::Red},    {"D", PGColors::Yellow},
               {"B", PGColors::Blue},   {"L", PGColors::Orange} } },
        { 8, { {"U", PGColors::White},  {"F", PGColors::Green},
               {"R", PGColors::Red},    {"D", PGColors::Yellow},
               {"BB", PGColors::Blue},  {"L", PGColors::Purple},
               {"BL", PGColors::Orange},{"BR", PGColors::MediumGray} } },
        {12, { {"U", PGColors::White},  {"F", PGColors::DarkGreen},
               {"R", PGColors::Red},    {"C", PGColors::Cream},
               {"A", PGColors::Aqua},   {"L", PGColors::Purple},
               {"E", PGColors::Pink},   {"BF", PGColors::Lime},
               {"BR", PGColors::BoldBlue}, {"BL", PGColors::Yellow},
               {"I", PGColors::Orange}, {"D", PGColors::MediumGray} } },
        {20, { {"R", PGColors::Yellow}, {"C", PGColors::Cerise},
               {"F", PGColors::DarkGreen}, {"E", PGColors::DarkGray},
               {"L", PGColors::Purple}, {"U", PGColors::White},
               {"A", PGColors::Teal},   {"G", PGColors::Red},
               {"I", PGColors::Brown},  {"S", PGColors::Lavender},
               {"H", PGColors::Aqua},   {"J", PGColors::SeaGreen},
               {"B", PGColors::Green},  {"K", PGColors::Cream},
               {"D", PGColors::LightGray}, {"M", PGColors::Pink},
               {"O", PGColors::Charcoal}, {"P", PGColors::Orange},
               {"N", PGColors::Burgundy}, {"Q", PGColors::BoldBlue} } },
    };
}
