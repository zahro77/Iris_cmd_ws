// Commande LQR discrète : u[k] = -K x[k]
//
// K minimise  J = sum_k ( x[k]^T Q x[k] + u[k]^T R u[k] )
// sous la dynamique x[k+1] = Ad x[k] + Bd u[k].
//
// P est la solution de l'équation algébrique de Riccati discrète (DARE) :
//   P = Q + Ad^T P Ad - Ad^T P Bd (R + Bd^T P Bd)^-1 Bd^T P Ad
// et  K = (R + Bd^T P Bd)^-1 Bd^T P Ad
//
// Choix de Q et R : règle de Bryson. Q_ii = 1 / (écart maximal acceptable sur x_i)^2,
// R_jj = 1 / (effort maximal acceptable sur u_j)^2.
#pragma once
#include <Eigen/Dense>
#include <complex>
#include <vector>

#include "lqr_controller/drone_model.hpp"

namespace lqr {

struct BrysonLimits {
    // écarts d'état maximaux acceptables
    double v_h = 0.25;      // m/s, vitesse horizontale
    double v_z = 0.3;       // m/s, vitesse verticale
    double angle = 0.25;    // rad, roll / pitch
    double yaw = 0.1;       // rad, cap
    double rate_rp = 1.5;   // rad/s, p / q
    double rate_yaw = 1.0;  // rad/s, r
    double xi = 0.3;        // m, intégrale de la vitesse verticale
    // efforts maximaux acceptables
    double thrust = 6.0;    // N, écart de poussée autour de m g
    double tau_rp = 0.8;    // N.m, couples de roll / pitch
    double tau_yaw = 0.15;  // N.m, couple de lacet
};

MatQ bryson_Q(const BrysonLimits& b);
MatR bryson_R(const BrysonLimits& b);

struct LqrResult {
    MatK K;
    MatA P;
    int iterations = 0;
    bool converged = false;
    std::vector<std::complex<double>> closed_loop_poles;  // valeurs propres de Ad - Bd K
    double max_pole_modulus = 0.0;                        // < 1 => boucle fermée stable
};

LqrResult solve_dlqr(const DiscreteModel& d, const MatQ& Q, const MatR& R,
                     int max_iter = 200000, double tol = 1e-10);

}  // namespace lqr
