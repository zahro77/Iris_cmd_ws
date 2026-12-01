#include "ts_controller/ts_gains.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace ts {

static bool next_data_line(std::ifstream& f, std::string& line) {
    while (std::getline(f, line)) {
        const auto p = line.find_first_not_of(" \t");
        if (p == std::string::npos || line[p] == '#') continue;
        return true;
    }
    return false;
}

bool TsGains::load(const std::string& path, std::string* err) {
    std::ifstream f(path);
    if (!f) {
        if (err) *err = "fichier introuvable : " + path;
        return false;
    }
    std::string line;
    if (!next_data_line(f, line)) {
        if (err) *err = "en-tête manquant";
        return false;
    }
    double step_deg = 0, max_deg = 0;
    int nq = 0;
    std::istringstream h(line);
    h >> kind_ >> nq >> N_ >> step_deg >> max_deg >> n_ >> m_;
    nonquad_ = nq != 0;
    step_ = step_deg * M_PI / 180.0;
    max_ = max_deg * M_PI / 180.0;
    const int K = N_ * N_;
    F_.assign(K, Eigen::MatrixXd(m_, n_));
    X_.assign(K, Eigen::MatrixXd(n_, n_));
    for (int k = 0; k < K; ++k) {
        if (!next_data_line(f, line)) {
            if (err) *err = "modèle " + std::to_string(k) + " manquant";
            F_.clear();
            return false;
        }  // ligne "i j"
        auto read_rows = [&](Eigen::MatrixXd& Mx) {
            for (int r = 0; r < Mx.rows(); ++r) {
                if (!next_data_line(f, line)) return false;
                std::istringstream s(line);
                for (int c = 0; c < Mx.cols(); ++c) s >> Mx(r, c);
            }
            return true;
        };
        if (!read_rows(F_[k]) || !read_rows(X_[k])) {
            if (err) *err = "valeurs manquantes au modèle " + std::to_string(k);
            F_.clear();
            return false;
        }
    }
    K_.resize(K);
    Xinv_.resize(K);
    for (int k = 0; k < K; ++k) {
        Xinv_[k] = X_[k].inverse();
        K_[k] = F_[k] * Xinv_[k];
    }
    return true;
}

std::vector<std::pair<int, double>> TsGains::tri(double a) const {
    a = std::clamp(a, -max_, max_);
    const double s = (a + max_) / step_;
    const int i0 = std::min(static_cast<int>(std::floor(s)), N_ - 2);
    const double w1 = s - i0;
    return {{i0, 1.0 - w1}, {i0 + 1, w1}};
}

std::vector<Weight> TsGains::weights(double phi, double theta) const {
    std::vector<Weight> out;
    if (single_) {
        out.push_back({(N_ / 2) * N_ + N_ / 2, 1.0});
        return out;
    }
    for (const auto& [i, wi] : tri(phi))
        for (const auto& [j, wj] : tri(theta))
            if (wi * wj > 1e-12) out.push_back({i * N_ + j, wi * wj});
    return out;
}

Eigen::VectorXd TsGains::control(const std::vector<Weight>& w, const Eigen::VectorXd& x, double* V) const {
    if (!nonquad_) {
        // PDC : u = - sum h K x ; V = x^T X^-1 x (X commun)
        Eigen::MatrixXd Kh = Eigen::MatrixXd::Zero(m_, n_);
        for (const auto& wk : w) Kh += wk.h * K_[wk.k];
        if (V) *V = x.dot(Xinv_[w.front().k] * x);
        return -Kh * x;
    }
    // non-PDC : u = - (sum h F)(sum h X)^-1 x ; V = x^T (sum h X)^-1 x
    Eigen::MatrixXd Fh = Eigen::MatrixXd::Zero(m_, n_), Xh = Eigen::MatrixXd::Zero(n_, n_);
    for (const auto& wk : w) {
        Fh += wk.h * F_[wk.k];
        Xh += wk.h * X_[wk.k];
    }
    const Eigen::LLT<Eigen::MatrixXd> llt(Xh);
    const Eigen::VectorXd z = llt.solve(x);
    if (V) *V = x.dot(z);
    return -Fh * z;
}

}  // namespace ts
