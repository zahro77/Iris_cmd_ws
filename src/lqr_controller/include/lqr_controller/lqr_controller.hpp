// Loi de commande LQR du drone (partagée par le nœud ROS 2 et la vérification hors ligne).
//
//   e = x - x_ref                     (erreur d'état, cap ramené dans [-pi, pi])
//   u = -K e                          u = [dT, tau_x, tau_y, tau_z]
//   T = (m g + dT) / cos(phi) cos(theta)   (compensation de l'inclinaison, hors LQR)
//   forces des rotors = mixer(T, tau),  w_i = sqrt(F_i / kf)
#pragma once
#include <array>
#include <Eigen/Dense>

#include "lqr_controller/drone_model.hpp"
#include "lqr_controller/lqr.hpp"

namespace lqr {

struct Measurement {
    Eigen::Vector3d v_world = Eigen::Vector3d::Zero();  // vitesse estimée (repère monde)
    double phi = 0, theta = 0, psi = 0;                  // angles (IMU)
    double p = 0, q = 0, r = 0;                          // vitesses angulaires (gyro)
};

struct Reference {
    double v_av = 0, v_g = 0, v_z = 0;  // vitesses désirées (repère du cap)
    double psi = 0;                     // cap désiré
    double r = 0;                       // vitesse de lacet désirée
    bool freeze_integral = false;       // pendant Z / S : l'intégrale ne bouge pas
};

struct Command {
    double thrust = 0;                   // N
    Eigen::Vector3d tau = Eigen::Vector3d::Zero();  // N.m
    InputVec u = InputVec::Zero();       // sortie brute du LQR
    StateVec error = StateVec::Zero();   // x - x_ref utilisé
    std::array<double, 4> omega{};       // rad/s
};

class LqrController {
public:
    void configure(const DroneParams& p, const BrysonLimits& b, double dt);
    const LqrResult& result() const { return lqr_; }
    const ContinuousModel& model() const { return cont_; }
    const DiscreteModel& discrete() const { return disc_; }
    const MatQ& Q_matrix() const { return Q_; }
    const MatR& R_matrix() const { return R_; }

    void reset() { xi_ = 0.0; }
    void set_vel_error_clip(double c) { vel_clip_ = c; }

    // En vol : retour d'état complet
    Command compute(const Measurement& m, const Reference& ref, double dt);
    // Au sol (armé) : poussée de ralenti imposée, seule l'attitude est régulée
    Command compute_ground(const Measurement& m, double idle_thrust);

    double xi() const { return xi_; }

private:
    Command finish(const Measurement& m, const StateVec& e, double thrust_override);

    DroneParams p_;
    ContinuousModel cont_;
    DiscreteModel disc_;
    MatQ Q_;
    MatR R_;
    LqrResult lqr_;
    Mixer mixer_;
    double xi_ = 0.0;
    double xi_max_ = 2.0;
    double vel_clip_ = 1.5;
};

}  // namespace lqr
