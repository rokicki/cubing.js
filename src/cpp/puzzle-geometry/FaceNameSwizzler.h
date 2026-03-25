#pragma once
#include <string>
#include <vector>

class FaceNameSwizzler {
public:
    std::vector<std::string> facenames;
    std::vector<std::string> gripnames;
    bool prefixFree = true;

    explicit FaceNameSwizzler(std::vector<std::string> facenames,
                              std::vector<std::string> gripnames = {});

    void setGripNames(std::vector<std::string> names);

    // Split a string into face-name indices using greedy longest-match.
    std::vector<int> splitByFaceNames(const std::string& s) const;

    // Join a list of face indices into a string (with '_' separator if not prefix-free).
    std::string joinByFaceIndices(const std::vector<int>& list) const;

    // True if userinput matches longname rotationally (as a set of face names).
    bool spinmatch(const std::string& userinput, const std::string& longname) const;

    // Same as spinmatch but strips trailing 'v' from both before comparing.
    bool spinmatchv(const std::string& userinput, const std::string& longname) const;

    // Map an internal move name to the canonical grip name.
    std::string unswizzle(const std::string& s) const;
};
