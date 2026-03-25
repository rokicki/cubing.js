#pragma once
#include <string>
#include <map>

using PuzzleDescriptionString = std::string;

// All named puzzles, mapping name → description string.
const std::map<std::string, PuzzleDescriptionString>& getPgPuzzleMap();

// Returns true if name is known; sets desc.
bool getPuzzleDescriptionString(const std::string& name, std::string& desc);
