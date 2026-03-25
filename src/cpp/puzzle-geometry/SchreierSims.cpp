#include "SchreierSims.h"
#include <map>
#include <optional>
#include <sstream>
#include <vector>
#include <functional>

class FactoredNumber {
    std::map<int, int> mult;
public:
    void multiply(int n) {
        for (int f = 2; f * f <= n; f++) {
            while (n % f == 0) { mult[f]++; n /= f; }
        }
        if (n > 1) mult[n]++;
    }
    std::string toString() const {
        std::string r;
        for (auto& [f, cnt] : mult) {
            if (!r.empty()) r += '*';
            r += std::to_string(f);
            if (cnt > 1) r += '^' + std::to_string(cnt);
        }
        return r;
    }
};

BigInt schreierSims(const std::vector<Perm>& g,
                    std::function<void(const std::string&)> disp) {
    if (g.empty()) return 1.0;
    int n = g[0].n;
    Perm e = identity(n);

    using OptPerm = std::optional<Perm>;

    // sgs[k][j]  = coset representative s.t. s[k] == j
    // sgsi[k][j] = its inverse
    std::vector<std::vector<OptPerm>> sgs (n, std::vector<OptPerm>(n));
    std::vector<std::vector<OptPerm>> sgsi(n, std::vector<OptPerm>(n));
    std::vector<std::vector<double>>  sgslen(n, std::vector<double>(n, 0.0));
    std::vector<std::vector<Perm>>    Tk(n);
    std::vector<std::vector<double>>  Tklen(n);

    // Initialise: identity at each level
    for (int i = 0; i < n; i++) {
        sgs [i][i] = e;
        sgsi[i][i] = e;
    }

    std::function<bool(Perm)> resolve = [&](Perm p) -> bool {
        for (int i = p.n - 1; i >= 0; i--) {
            int j = p.p[i];
            if (j != i) {
                if (!sgs[i][j]) return false;
                p = p.mul(*sgsi[i][j]);
            }
        }
        return true;
    };

    // Forward declarations needed because knutha and knuthb are mutually recursive
    std::function<void(int, Perm, double)> knutha, knuthb;

    knutha = [&](int k, Perm p, double len) {
        Tk[k].push_back(p);
        Tklen[k].push_back(len);
        for (int i = 0; i < n; i++) {
            if (sgs[k][i])
                knuthb(k, sgs[k][i]->mul(p), len + sgslen[k][i]);
        }
    };

    knuthb = [&](int k, Perm p, double len) {
        int j = p.p[k];
        if (!sgs[k][j]) {
            sgs [k][j] = p;
            sgsi[k][j] = p.inv();
            sgslen[k][j] = len;
            for (int i = 0; i < (int)Tk[k].size(); i++)
                knuthb(k, p.mul(Tk[k][i]), len + Tklen[k][i]);
            return;
        }
        Perm p2 = p.mul(*sgsi[k][j]);
        if (!resolve(p2))
            knutha(k - 1, p2, len + sgslen[k][j]);
    };

    BigInt sz = 1.0;
    int none = 0;
    for (int gi = 0; gi < (int)g.size(); gi++) {
        knutha(n - 1, g[gi], 1.0);
        sz = 1.0;
        double tks = 0.0, sollen = 0.0;
        FactoredNumber mults;
        for (int j = 0; j < n; j++) {
            int cnt = 0;
            double lensum = 0.0;
            for (int k = 0; k < n; k++) {
                if (sgs[j][k]) {
                    cnt++;
                    lensum += sgslen[j][k];
                    if (j != k) none++;
                }
            }
            tks += (double)Tk[j].size();
            sz *= cnt;
            if (cnt > 1) mults.multiply(cnt);
            sollen += lensum / cnt;
        }
        std::ostringstream os;
        os << gi << ": sz " << sz << " T " << tks
           << " sol " << sollen << " none " << none
           << " mults " << mults.toString();
        disp(os.str());
    }
    return sz;
}
