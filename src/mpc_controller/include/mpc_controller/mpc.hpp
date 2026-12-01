// Commande prédictive (MPC) linéaire du drone Iris.
//
// Même modèle et même représentation d'état que le LQR (lqr_controller/drone_model.hpp) :
//   x = [v_av v_g v_z phi theta psi p q r xi]   u = [dT tau_x tau_y tau_z]
//   x[k+1] = Ad x[k] + Bd u[k]       (discrétisé au pas de prédiction Ts)
//
// À chaque pas, on résout sur un horizon de N pas :
//   min  sum_{k=0}^{N-1} e_k^T Q e_k + du_k^T R du_k  +  e_N^T P e_N
//   s.c. e_{k+1} = Ad e_k + Bd du_k                       (écart au point d'équilibre visé)
//        u_min <= u_s + du_k <= u_max                     (poussée, couples)
//        |phi_s + e_phi,k| <= tilt_max, |theta_s + e_theta,k| <= tilt_max   (inclinaison)
// où (x_s, u_s) est le point d'équilibre qui donne la vitesse demandée malgré la perturbation d
// estimée par le filtre de Kalman (offset-free MPC) :
//   theta_s = -d_av / g,  phi_s = d_g / g,  dT_s = -m d_z.
// P = solution de Riccati du LQR (coût terminal => stabilité). Seule la première commande est
// appliquée (horizon glissant). Le QP condensé est résolu par ADMM (qp_admm.hpp).
#pragma once
#include <Eigen/Dense>

#include "lqr_controller/drone_model.hpp"
#include "lqr_controller/lqr.hpp"
#include "mpc_controller/qp_admm.hpp"

namespace mpc {

struct MpcSettings {
    int horizon = 20;            // N pas
    double dt = 0.05;            // s, pas de prédiction (horizon = N * dt)
    lqr::BrysonLimits weights;   // Q et R (règle de Bryson)
    double tilt_max = 0.45;      // rad, contrainte d'inclinaison
    double thrust_min = 4.0;     // N, poussée totale minimale (rotors jamais arrêtés en vol)
    double thrust_max = 33.0;    // N, ~80 % de 4 x Fmax
    double tau_rp_max = 1.5;     // N.m
    double tau_yaw_max = 0.3;    // N.m
    AdmmSettings admm;
};

struct MpcTarget {
    Eigen::Matrix<double, lqr::NX, 1> x_s = Eigen::Matrix<double, lqr::NX, 1>::Zero();
    Eigen::Vector4d u_s = Eigen::Vector4d::Zero();
};

struct MpcOutput {
    Eigen::Vector4d u = Eigen::Vector4d::Zero();   // [dT tau_x tau_y tau_z]
    QpInfo qp;
    double predicted_max_tilt = 0;                 // inclinaison max sur l'horizon prévu (rad)
};

class MpcController {
public:
    void configure(const lqr::DroneParams& p, const MpcSettings& s);
    // Point d'équilibre visé à partir de la référence et de la perturbation estimée
    MpcTarget target(const Eigen::Matrix<double, lqr::NX, 1>& x_ref, const Eigen::Vector3d& d) const;
    // e0 = x - x_s (cap ramené dans [-pi, pi])
    MpcOutput solve(const Eigen::Matrix<double, lqr::NX, 1>& e0, const MpcTarget& t);
    void reset() { qp_.reset_warm_start(); }

    const MpcSettings& settings() const { return s_; }
    const lqr::DiscreteModel& model() const { return disc_; }
    const lqr::MatQ& Q() const { return Qw_; }
    const lqr::MatR& Rw() const { return Rw_; }
    const lqr::MatA& P_terminal() const { return P_; }
    const lqr::MatK& K_lqr() const { return K_; }

private:
    lqr::DroneParams p_;
    MpcSettings s_;
    lqr::DiscreteModel disc_;
    lqr::MatQ Qw_;
    lqr::MatR Rw_;
    lqr::MatA P_;
    lqr::MatK K_;
    Eigen::MatrixXd Phi_, Gamma_, QbarGamma_, Ftilt_, Gtilt_;  // QbarGamma_ = Gamma^T Qbar Phi
    Eigen::VectorXd scale_;      // mise à l'échelle des variables (conditionnement)
    Eigen::VectorXd row_scale_;  // normalisation des lignes de contrainte
    AdmmQp qp_;
};

}  // namespace mpc
