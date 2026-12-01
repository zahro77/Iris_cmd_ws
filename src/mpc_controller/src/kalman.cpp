#include "mpc_controller/kalman.hpp"

#include <cmath>
#include <unsupported/Eigen/MatrixFunctions>

namespace mpc {

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

void DisturbanceKalman::configure(const lqr::ContinuousModel& cont, double dt,
                                  const KalmanNoise& n) {
    // Modèle continu augmenté [x ; d] (on retire xi, qui n'est pas un état physique)
    Eigen::Matrix<double, NA, NA> Ac = Eigen::Matrix<double, NA, NA>::Zero();
    Eigen::Matrix<double, NA, 4> Bc = Eigen::Matrix<double, NA, 4>::Zero();
    Ac.topLeftCorner<NXP, NXP>() = cont.A.topLeftCorner<NXP, NXP>();
    Bc.topRows<NXP>() = cont.B.topRows<NXP>();
    Ac(lqr::VAV, NXP + 0) = 1.0;  // d_av agit sur v_av'
    Ac(lqr::VG, NXP + 1) = 1.0;   // d_g  agit sur v_g'
    Ac(lqr::VZ, NXP + 2) = 1.0;   // d_z  agit sur v_z'

    // Discrétisation (bloqueur d'ordre zéro)
    Eigen::Matrix<double, NA + 4, NA + 4> M = Eigen::Matrix<double, NA + 4, NA + 4>::Zero();
    M.topLeftCorner<NA, NA>() = Ac * dt;
    M.topRightCorner<NA, 4>() = Bc * dt;
    const Eigen::Matrix<double, NA + 4, NA + 4> E = M.exp();
    A_ = E.topLeftCorner<NA, NA>();
    B_ = E.topRightCorner<NA, 4>();
    C_.setZero();
    C_.leftCols<NXP>().setIdentity();

    // Covariances
    Eigen::Matrix<double, NA, 1> qd;
    qd << n.q_v, n.q_v, n.q_v, n.q_angle, n.q_angle, n.q_angle, n.q_rate, n.q_rate, n.q_rate,
        n.q_d, n.q_d, n.q_d;
    Eigen::Matrix<double, NXP, 1> rd;
    rd << n.r_v, n.r_v, n.r_v, n.r_angle, n.r_angle, n.r_angle, n.r_rate, n.r_rate, n.r_rate;
    const Eigen::Matrix<double, NA, NA> Qk = qd.cwiseAbs2().asDiagonal();
    const Eigen::Matrix<double, NXP, NXP> Rk = rd.cwiseAbs2().asDiagonal();

    // Riccati du filtre, itérée jusqu'au point fixe
    Eigen::Matrix<double, NA, NA> P = Qk;
    iters_ = 0;
    for (int it = 1; it <= 100000; ++it) {
        const Eigen::Matrix<double, NXP, NXP> S = C_ * P * C_.transpose() + Rk;
        const Eigen::Matrix<double, NA, NXP> K = P * C_.transpose() * S.inverse();
        Eigen::Matrix<double, NA, NA> Pn = A_ * (P - K * C_ * P) * A_.transpose() + Qk;
        Pn = 0.5 * (Pn + Pn.transpose());
        const double delta = (Pn - P).cwiseAbs().maxCoeff();
        P = Pn;
        iters_ = it;
        if (delta < 1e-14 + 1e-10 * P.cwiseAbs().maxCoeff()) break;
    }
    L_ = P * C_.transpose() * (C_ * P * C_.transpose() + Rk).inverse();
    init_ = false;
}

void DisturbanceKalman::init(const Eigen::Matrix<double, NXP, 1>& y) {
    xa_.setZero();
    xa_.head<NXP>() = y;
    init_ = true;
}

void DisturbanceKalman::step(const Eigen::Vector4d& u_prev, const Eigen::Matrix<double, NXP, 1>& y) {
    if (!init_) {
        init(y);
        return;
    }
    // Prédiction
    Eigen::Matrix<double, NA, 1> xp = A_ * xa_ + B_ * u_prev;
    // Correction (innovation, le cap est ramené dans [-pi, pi])
    Eigen::Matrix<double, NXP, 1> innov = y - C_ * xp;
    innov(lqr::PSI) = wrap_pi(innov(lqr::PSI));
    xa_ = xp + L_ * innov;
    xa_(lqr::PSI) = wrap_pi(xa_(lqr::PSI));
}

Eigen::Matrix<double, NXP, 1> DisturbanceKalman::predict_ahead(const Eigen::Vector4d& u,
                                                               int steps) const {
    Eigen::Matrix<double, NA, 1> x = xa_;
    for (int i = 0; i < steps; ++i) x = A_ * x + B_ * u;
    x(lqr::PSI) = wrap_pi(x(lqr::PSI));
    return x.head<NXP>();
}

}  // namespace mpc
