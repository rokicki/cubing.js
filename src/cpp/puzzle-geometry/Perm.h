#pragma once
#include <vector>
#include <string>
#include <cstdint>

// typedef for bigint; see note in CLAUDE.md — use double for now.
using BigInt = double;

const std::vector<int>& zeros_cached(int n);
const std::vector<int>& iota_cached(int n);

class Perm {
public:
    int n;
    std::vector<int> p;

    explicit Perm(std::vector<int> a) : n((int)a.size()), p(std::move(a)) {}

    std::string toString() const;
    Perm mul(const Perm& p2) const;
    Perm rmul(const Perm& p2) const;
    Perm inv() const;
    int compareTo(const Perm& p2) const;
    std::string toGap() const;
    std::string toMathematica() const;
    int order() const;
};

Perm identity(int n);
Perm random_perm(int n);
BigInt factorial(int a);
int lcm(int a, int b);
int gcd(int a, int b);
