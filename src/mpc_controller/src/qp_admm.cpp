#include "mpc_controller/qp_admm.hpp"

#include <algorithm>
#include <cmath>

namespace mpc {

void AdmmQp::setup(const Eigen::MatrixXd& H, const Eigen::MatrixXd& G, const AdmmSettings& s) {
    H_ = H;
    G_ = G;
    s_ = s;
    n_ = static_cast<int>(H.rows());
    m_ = static_cast<int>(G.rows());
    const Eigen::MatrixXd K = H_ + s_.sigma * Eigen::MatrixXd::Identity(n_, n_) +
                              s_.rho * G_.transpose() * G_;
    kkt_.compute(K);
    reset_warm_start();
}

void AdmmQp::reset_warm_start() {
    x_ = Eigen::VectorXd::Zero(n_);
    z_ = Eigen::VectorXd::Zero(m_);
    y_ = Eigen::VectorXd::Zero(m_);
}

const Eigen::VectorXd& AdmmQp::solve(const Eigen::VectorXd& f, const Eigen::VectorXd& l,
                                     const Eigen::VectorXd& u, QpInfo* info) {
    const double rho = s_.rho, sigma = s_.sigma, a = s_.alpha;
    // Le démarrage à chaud doit respecter les nouvelles bornes
    z_ = z_.cwiseMax(l).cwiseMin(u);
    int it = 0;
    bool ok = false;
    double rp = 0, rd = 0;
    for (it = 1; it <= s_.max_iter; ++it) {
        const Eigen::VectorXd rhs = sigma * x_ - f + G_.transpose() * (rho * z_ - y_);
        const Eigen::VectorXd xt = kkt_.solve(rhs);
        const Eigen::VectorXd zt = G_ * xt;
        x_ = a * xt + (1.0 - a) * x_;
        const Eigen::VectorXd zr = a * zt + (1.0 - a) * z_;
        const Eigen::VectorXd zn = (zr + y_ / rho).cwiseMax(l).cwiseMin(u);
        y_ += rho * (zr - zn);
        z_ = zn;

        if (it % 10 == 0 || it == s_.max_iter) {
            const Eigen::VectorXd Gx = G_ * x_;
            const Eigen::VectorXd Hx = H_ * x_;
            const Eigen::VectorXd Gty = G_.transpose() * y_;
            rp = (Gx - z_).lpNorm<Eigen::Infinity>();
            rd = (Hx + f + Gty).lpNorm<Eigen::Infinity>();
            const double ep = s_.eps_abs + s_.eps_rel * std::max(Gx.lpNorm<Eigen::Infinity>(),
                                                               z_.lpNorm<Eigen::Infinity>());
            const double ed = s_.eps_abs +
                              s_.eps_rel * std::max({Hx.lpNorm<Eigen::Infinity>(),
                                                     Gty.lpNorm<Eigen::Infinity>(),
                                                     f.lpNorm<Eigen::Infinity>()});
            if (rp <= ep && rd <= ed) {
                ok = true;
                break;
            }
        }
    }
    if (info) {
        info->iterations = std::min(it, s_.max_iter);
        info->converged = ok;
        info->primal_residual = rp;
        info->dual_residual = rd;
    }
    return x_;
}

}  // namespace mpc
