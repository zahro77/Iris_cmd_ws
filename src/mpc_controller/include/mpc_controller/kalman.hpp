// Estimateur d'état : filtre de Kalman stationnaire sur le modèle linéarisé du drone,
// augmenté de 3 états de PERTURBATION (MPC "offset-free").
//
//   x = [v_av v_g v_z phi theta psi p q r]      (9 états physiques, repère du cap)
//   d = [d_av d_g d_z]                          (accélérations parasites, m/s^2)
//
//   x[k+1] = Ad x[k] + Bd u[k] + Ed d[k]        d[k+1] = d[k]   (marche aléatoire)
//   y[k]   = x[k] + bruit                       (mesures : vitesse estimée par l'IMU, angles, gyro)
//
// d représente tout ce que le modèle linéaire ignore : erreur de masse ou de kf, défaut d'équilibre,
// vent, inclinaison des rotors... Le MPC s'en sert pour viser le bon point d'équilibre
// (pas d'erreur statique, sans intégrateur ajouté à la main).
//
// Gain de Kalman stationnaire : P solution de la Riccati du filtre
//   P = A P A^T - A P C^T (C P C^T + Rk)^-1 C P A^T + Qk ,   L = P C^T (C P C^T + Rk)^-1
#pragma once
#include <Eigen/Dense>

#include "lqr_controller/drone_model.hpp"

namespace mpc {

constexpr int NXP = 9;   // états physiques
constexpr int ND = 3;    // perturbations
constexpr int NA = NXP + ND;

struct KalmanNoise {
    // écarts-types du bruit de processus (par pas) et de mesure
    double q_v = 0.01, q_angle = 1e-3, q_rate = 0.01, q_d = 0.03;
    double r_v = 0.01, r_angle = 1e-3, r_rate = 0.01;
};

class DisturbanceKalman {
public:
    void configure(const lqr::ContinuousModel& cont, double dt, const KalmanNoise& n);
    void init(const Eigen::Matrix<double, NXP, 1>& y);
    void clear() { init_ = false; }   // repartira des prochaines mesures
    // u_prev : entrée réellement appliquée au pas précédent ; y : mesures du pas courant
    void step(const Eigen::Vector4d& u_prev, const Eigen::Matrix<double, NXP, 1>& y);

    // État prédit "steps" pas plus loin en appliquant u (compensation du retard d'actionnement)
    Eigen::Matrix<double, NXP, 1> predict_ahead(const Eigen::Vector4d& u, int steps) const;

    bool initialized() const { return init_; }
    Eigen::Matrix<double, NXP, 1> x() const { return xa_.head<NXP>(); }
    Eigen::Vector3d d() const { return xa_.tail<ND>(); }
    const Eigen::Matrix<double, NA, NXP>& gain() const { return L_; }
    int riccati_iterations() const { return iters_; }

private:
    Eigen::Matrix<double, NA, NA> A_;
    Eigen::Matrix<double, NA, 4> B_;
    Eigen::Matrix<double, NXP, NA> C_;
    Eigen::Matrix<double, NA, NXP> L_;
    Eigen::Matrix<double, NA, 1> xa_ = Eigen::Matrix<double, NA, 1>::Zero();
    bool init_ = false;
    int iters_ = 0;
};

}  // namespace mpc
