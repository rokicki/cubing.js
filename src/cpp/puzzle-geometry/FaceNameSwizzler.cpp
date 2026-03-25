#include "FaceNameSwizzler.h"
#include <algorithm>
#include <stdexcept>
#include <cctype>

FaceNameSwizzler::FaceNameSwizzler(std::vector<std::string> fn,
                                   std::vector<std::string> gn)
    : facenames(std::move(fn)), gripnames(std::move(gn)) {
    for (int i = 0; prefixFree && i < (int)facenames.size(); i++)
        for (int j = 0; prefixFree && j < (int)facenames.size(); j++)
            if (i != j && facenames[i].rfind(facenames[j], 0) == 0 &&
                facenames[j].size() < facenames[i].size())
                prefixFree = false;
    // also check if j is a prefix of i
    for (int i = 0; prefixFree && i < (int)facenames.size(); i++)
        for (int j = 0; prefixFree && j < (int)facenames.size(); j++)
            if (i != j) {
                const auto& a = facenames[i];
                const auto& b = facenames[j];
                if (a.size() >= b.size() && a.substr(0, b.size()) == b)
                    prefixFree = false;
            }
}

void FaceNameSwizzler::setGripNames(std::vector<std::string> names) {
    gripnames = std::move(names);
}

std::vector<int> FaceNameSwizzler::splitByFaceNames(const std::string& s) const {
    std::vector<int> r;
    int at = 0;
    int len = (int)s.size();
    while (at < len) {
        if (at > 0 && at < len && s[at] == '_') at++;
        int currentMatch = -1;
        for (int i = 0; i < (int)facenames.size(); i++) {
            const auto& fn = facenames[i];
            if (at + (int)fn.size() <= len &&
                s.substr(at, fn.size()) == fn &&
                (currentMatch < 0 ||
                 (int)fn.size() > (int)facenames[currentMatch].size()))
                currentMatch = i;
        }
        if (currentMatch >= 0) {
            r.push_back(currentMatch);
            at += (int)facenames[currentMatch].size();
        } else {
            throw std::runtime_error("Could not split '" + s + "' into face names.");
        }
    }
    return r;
}

std::string FaceNameSwizzler::joinByFaceIndices(const std::vector<int>& list) const {
    std::string r;
    bool first = true;
    for (int idx : list) {
        if (!first && !prefixFree) r += '_';
        first = false;
        r += facenames[idx];
    }
    return r;
}

bool FaceNameSwizzler::spinmatch(const std::string& userinput,
                                  const std::string& longname) const {
    if (userinput == longname) return true;
    try {
        auto e1 = splitByFaceNames(userinput);
        auto e2 = splitByFaceNames(longname);
        if (e1.size() != e2.size() && e1.size() < 3) return false;
        for (int i = 0; i < (int)e1.size(); i++) {
            for (int j = 0; j < i; j++)
                if (e1[i] == e1[j]) return false;
            bool found = false;
            for (int j = 0; j < (int)e2.size(); j++)
                if (e1[i] == e2[j]) { found = true; break; }
            if (!found) return false;
        }
        return true;
    } catch (...) {
        return false;
    }
}

bool FaceNameSwizzler::spinmatchv(const std::string& userinput,
                                   const std::string& longname) const {
    if (!userinput.empty() && userinput.back() == 'v' &&
        !longname.empty()  && longname.back()  == 'v')
        return spinmatch(userinput.substr(0, userinput.size()-1),
                         longname.substr(0, longname.size()-1));
    return spinmatch(userinput, longname);
}

std::string FaceNameSwizzler::unswizzle(const std::string& sin) const {
    std::string s = sin;
    if (!s.empty() && (s.back() == 'v' || s.back() == 'w') && s[0] <= 'Z')
        s.pop_back();
    std::string upper;
    upper.reserve(s.size());
    for (char c : s) upper += (char)std::toupper((unsigned char)c);
    for (const auto& g : gripnames)
        if (spinmatch(upper, g)) return g;
    return s;
}
