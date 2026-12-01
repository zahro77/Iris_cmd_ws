#include "mpc_controller/mpc.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace mpc {

using lqr::NU;
using lqr::NX;

void MpcController::configure(const lqr::DroneParams& p, const MpcSettings& s) {
    p_ = p;
    s_ = s;
    const int N = s.horizon;

    // Même modèle que le LQR, discrétisé au pas de prédiction
    const lqr::ContinuousModel cont = lqr::linearize_hover(p);
    disc_ = lqr::discretize(cont, s.dt);
    Qw_ = lqr::bryson_Q(s.weights);
    Rw_ = lqr::bryson_R(s.weights);
    // Coût terminal = Riccati du LQR au même pas (stabilité de l'horizon glissant)
    const lqr::LqrResult lq = lqr::solve_dlqr(disc_, Qw_, Rw_);
    P_ = lq.P;
    K_ = lq.K;

    // ---- Prédiction condensée : E = Phi e0 + Gamma dU  (E = [e_1 ... e_N]) ----
    const Eigen::MatrixXd Ad = disc_.Ad, Bd = disc_.Bd;
    Phi_ = Eigen::MatrixXd::Zero(NX * N, NX);
    Gamma_ = Eigen::MatrixXd::Zero(NX * N, NU * N);
    Eigen::MatrixXd Ak = Eigen::MatrixXd::Identity(NX, NX);
    std::vector<Eigen::MatrixXd> pw(N + 1);  // Ad^k
    for (int k = 0; k <= N; ++k) {
        pw[k] = Ak;
        Ak = Ak * Ad;
    }
    for (int k = 1; k <= N; ++k) {
        Phi_.block(NX * (k - 1), 0, NX, NX) = pw[k];
        for (int j = 0; j < k; ++j)
            Gamma_.block(NX * (k - 1), NU * j, NX, NU) = pw[k - 1 - j] * Bd;
    }

    // ---- Coût : 1/2 dU^T H dU + f^T dU ----
    Eigen::MatrixXd Qbar = Eigen::MatrixXd::Zero(NX * N, NX * N);
    Eigen::MatrixXd Rbar = Eigen::MatrixXd::Zero(NU * N, NU * N);
    for (int k = 0; k < N; ++k) {
        Qbar.block(NX * k, NX * k, NX, NX) = (k == N - 1) ? Eigen::MatrixXd(P_) : Eigen::MatrixXd(Qw_);
        Rbar.block(NU * k, NU * k, NU, NU) = Rw_;
    }
    const Eigen::MatrixXd H = Gamma_.transpose() * Qbar * Gamma_ + Rbar;
    QbarGamma_ = Gamma_.transpose() * Qbar * Phi_;  // f = QbarGamma_ * e0

    // ---- Mise à l'échelle : dU = D z, z sans dimension (meilleur conditionnement pour ADMM) ----
    scale_ = Eigen::VectorXd(NU * N);
    for (int k = 0; k < N; ++k)
        scale_.segment<4>(NU * k) << s.weights.thrust, s.weights.tau_rp, s.weights.tau_rp,
            s.weights.tau_yaw;
    const Eigen::MatrixXd D = scale_.asDiagonal();

    // ---- Contraintes : bornes sur les entrées + inclinaison phi, theta à chaque pas prédit ----
    Ftilt_ = Eigen::MatrixXd::Zero(2 * N, NX);
    Gtilt_ = Eigen::MatrixXd::Zero(2 * N, NU * N);
    for (int k = 0; k < N; ++k) {
        Ftilt_.row(2 * k) = Phi_.row(NX * k + lqr::PHI);
        Ftilt_.row(2 * k + 1) = Phi_.row(NX * k + lqr::THETA);
        Gtilt_.row(2 * k) = Gamma_.row(NX * k + lqr::PHI);
        Gtilt_.row(2 * k + 1) = Gamma_.row(NX * k + lqr::THETA);
    }
    // Chaque ligne d'inclinaison est normalisée (norme 1) : toutes les contraintes ont la même
    // échelle, sinon l'ADMM (un seul rho) converge mal sur ces lignes.
    Eigen::MatrixXd Gt = Gtilt_ * D;
    row_scale_ = Eigen::VectorXd::Ones(NU * N + 2 * N);
    for (int i = 0; i < 2 * N; ++i) {
        const double nrm = std::max(1e-9, Gt.row(i).norm());
        Gt.row(i) /= nrm;
        row_scale_(NU * N + i) = 1.0 / nrm;
    }
    Eigen::MatrixXd G(NU * N + 2 * N, NU * N);
    G << Eigen::MatrixXd::Identity(NU * N, NU * N), Gt;

    qp_.setup(D * H * D, G, s.admm);
}

MpcTarget MpcController::target(const Eigen::Matrix<double, NX, 1>& x_ref,
                                const Eigen::Vector3d& d) const {
    MpcTarget t;
    t.x_s = x_ref;
    // Équilibre en présence de la perturbation : g theta + d_av = 0, -g phi + d_g = 0, dT/m + d_z = 0
    const double lim = 0.8 * s_.tilt_max;
    t.x_s(lqr::THETA) = std::clamp(-d(0) / p_.g, -lim, lim);
    t.x_s(lqr::PHI) = std::clamp(d(1) / p_.g, -lim, lim);
    t.u_s(lqr::DT) = -p_.mass * d(2);
    return t;
}

MpcOutput MpcController::solve(const Eigen::Matrix<double, NX, 1>& e0, const MpcTarget& t) {
    const int N = s_.horizon;
    MpcOutput out;

    const Eigen::VectorXd f = scale_.asDiagonal() * (QbarGamma_ * e0);

    Eigen::VectorXd l(NU * N + 2 * N), u(NU * N + 2 * N);
    const double mg = p_.mass * p_.g;
    const Eigen::Vector4d umin(s_.thrust_min - mg, -s_.tau_rp_max, -s_.tau_rp_max, -s_.tau_yaw_max);
    const Eigen::Vector4d umax(s_.thrust_max - mg, s_.tau_rp_max, s_.tau_rp_max, s_.tau_yaw_max);
    for (int k = 0; k < N; ++k) {
        for (int i = 0; i < NU; ++i) {
            const double sc = scale_(NU * k + i);
            l(NU * k + i) = std::min(0.0, (umin(i) - t.u_s(i)) / sc);
            u(NU * k + i) = std::max(0.0, (umax(i) - t.u_s(i)) / sc);
        }
    }
    const Eigen::VectorXd tilt0 = Ftilt_ * e0;  // inclinaison prédite sans commande (écart)
    for (int k = 0; k < N; ++k) {
        for (int a = 0; a < 2; ++a) {
            const double base = tilt0(2 * k + a) + (a == 0 ? t.x_s(lqr::PHI) : t.x_s(lqr::THETA));
            // -tilt_max <= base + (Gtilt dU) <= tilt_max   (toujours l < u : aucun relâchement)
            const double rs = row_scale_(NU * N + 2 * k + a);
            l(NU * N + 2 * k + a) = (-s_.tilt_max - base) * rs;
            u(NU * N + 2 * k + a) = (s_.tilt_max - base) * rs;
        }
    }

    const Eigen::VectorXd& z = qp_.solve(f, l, u, &out.qp);
    const Eigen::VectorXd dU = scale_.asDiagonal() * z;
    out.u = t.u_s + dU.head<NU>();

    const Eigen::VectorXd tilt = tilt0 + Gtilt_ * dU;
    double mx = 0;
    for (int k = 0; k < N; ++k)
        mx = std::max({mx, std::abs(tilt(2 * k) + t.x_s(lqr::PHI)),
                       std::abs(tilt(2 * k + 1) + t.x_s(lqr::THETA))});
    out.predicted_max_tilt = mx;
    return out;
}

}  // namespace mpc
