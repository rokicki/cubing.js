#include "Perm.h"
#include <map>
#include <sstream>
#include <stdexcept>
#include <cstdlib>
#include <algorithm>

// ── Caches ────────────────────────────────────────────────────────────────────

static std::map<int, std::vector<int>> s_zerocache;
static std::map<int, std::vector<int>> s_iotacache;

const std::vector<int>& zeros_cached(int n) {
    auto it = s_zerocache.find(n);
    if (it == s_zerocache.end()) {
        s_zerocache[n] = std::vector<int>(n, 0);
        it = s_zerocache.find(n);
    }
    return it->second;
}

const std::vector<int>& iota_cached(int n) {
    auto it = s_iotacache.find(n);
    if (it == s_iotacache.end()) {
        std::vector<int> c(n);
        for (int i = 0; i < n; i++) c[i] = i;
        s_iotacache[n] = std::move(c);
        it = s_iotacache.find(n);
    }
    return it->second;
}

// ── Free functions ────────────────────────────────────────────────────────────

Perm identity(int n) { return Perm(std::vector<int>(iota_cached(n))); }

Perm random_perm(int n) {
    std::vector<int> c(n);
    for (int i = 0; i < n; i++) c[i] = i;
    for (int i = 0; i < n; i++) {
        int j = i + rand() % (n - i);
        std::swap(c[i], c[j]);
    }
    return Perm(std::move(c));
}

BigInt factorial(int a) {
    BigInt r = 1.0;
    while (a > 1) { r *= a; a--; }
    return r;
}

int gcd(int a, int b) {
    if (a > b) std::swap(a, b);
    while (a > 0) { int m = b % a; b = a; a = m; }
    return b;
}

int lcm(int a, int b) { return (a / gcd(a, b)) * b; }

// ── Perm methods ──────────────────────────────────────────────────────────────

std::string Perm::toString() const {
    std::ostringstream os;
    os << "Perm[";
    for (int i = 0; i < n; i++) {
        if (i) os << ' ';
        os << p[i];
    }
    os << ']';
    return os.str();
}

Perm Perm::mul(const Perm& p2) const {
    std::vector<int> c(n);
    for (int i = 0; i < n; i++) c[i] = p2.p[p[i]];
    return Perm(std::move(c));
}

Perm Perm::rmul(const Perm& p2) const {
    std::vector<int> c(n);
    for (int i = 0; i < n; i++) c[i] = p[p2.p[i]];
    return Perm(std::move(c));
}

Perm Perm::inv() const {
    std::vector<int> c(n);
    for (int i = 0; i < n; i++) c[p[i]] = i;
    return Perm(std::move(c));
}

int Perm::compareTo(const Perm& p2) const {
    for (int i = 0; i < n; i++)
        if (p[i] != p2.p[i]) return p[i] - p2.p[i];
    return 0;
}

std::string Perm::toGap() const {
    std::vector<bool> seen(n, false);
    std::string r;
    for (int i = 0; i < n; i++) {
        if (seen[i] || p[i] == i) continue;
        std::vector<int> incyc;
        for (int j = p[i]; !seen[j]; j = p[j]) {
            incyc.push_back(1 + j);
            seen[j] = true;
        }
        std::reverse(incyc.begin(), incyc.end());
        r += '(';
        for (int k = 0; k < (int)incyc.size(); k++) {
            if (k) r += ',';
            r += std::to_string(incyc[k]);
        }
        r += ')';
    }
    return r;
}

std::string Perm::toMathematica() const {
    std::vector<bool> seen(n, false);
    std::string r = "Cycles[{";
    bool first = true;
    for (int i = 0; i < n; i++) {
        if (seen[i] || p[i] == i) continue;
        std::vector<int> incyc;
        for (int j = p[i]; !seen[j]; j = p[j]) {
            incyc.push_back(1 + j);
            seen[j] = true;
        }
        std::reverse(incyc.begin(), incyc.end());
        if (!first) r += ',';
        first = false;
        r += '{';
        for (int k = 0; k < (int)incyc.size(); k++) {
            if (k) r += ',';
            r += std::to_string(incyc[k]);
        }
        r += '}';
    }
    return r + "}]";
}

int Perm::order() const {
    std::vector<bool> seen(n, false);
    int r = 1;
    for (int i = 0; i < n; i++) {
        if (seen[i] || p[i] == i) continue;
        int cs = 0;
        for (int j = i; !seen[j]; j = p[j]) { cs++; seen[j] = true; }
        r = lcm(r, cs);
    }
    return r;
}
