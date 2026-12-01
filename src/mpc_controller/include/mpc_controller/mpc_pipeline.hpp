// Chaîne complète de commande MPC, appelée à chaque message IMU :
//
//   mesures IMU (+ vitesse intégrée) --> filtre de Kalman (état + perturbation d)
//        --> point d'équilibre visé (x_s, u_s) --> MPC (QP sous contraintes, ADMM)
//        --> u = [dT, tau] --> T = (m g + dT) / cos(phi) cos(theta) --> mixer --> w des rotors
//
// Partagée par le nœud ROS 2 et par la vérification hors ligne (mpc_check).
#pragma once
#include <array>

#include "lqr_controller/lqr_controller.hpp"
#include "mpc_controller/kalman.hpp"
#include "mpc_controller/mpc.hpp"

namespace mpc {

struct PipelineOutput {
    std::array<double, 4> omega{};
    double thrust = 0;
    Eigen::Vector4d u = Eigen::Vector4d::Zero();
    Eigen::Vector3d disturbance = Eigen::Vector3d::Zero();
    MpcOutput mpc;
};

class MpcPipeline {
public:
    // delay_steps : retard d'actionnement compensé (en périodes de commande). Dans Isaac, la
    // commande calculée sur l'IMU du pas k n'agit qu'au pas k+1 -> 1.
    void configure(const lqr::DroneParams& p, const MpcSettings& s, const KalmanNoise& n,
                   double control_dt, int delay_steps = 1);
    // En vol
    PipelineOutput step(const lqr::Measurement& m, const lqr::Reference& ref, double dt);
    // Au sol, armé : poussée de ralenti, attitude seule (gain LQR), estimateurs remis à zéro
    PipelineOutput ground(const lqr::Measurement& m, double idle_thrust);
    void reset();

    const MpcController& controller() const { return mpc_; }
    const DisturbanceKalman& kalman() const { return kf_; }
    double xi() const { return xi_; }

private:
    PipelineOutput finish(const lqr::Measurement& m, const Eigen::Vector4d& u, PipelineOutput out);

    lqr::DroneParams p_;
    MpcController mpc_;
    DisturbanceKalman kf_;
    lqr::LqrController ground_;
    lqr::Mixer mixer_;
    Eigen::Vector4d u_applied_ = Eigen::Vector4d::Zero();
    double xi_ = 0.0;
    int delay_steps_ = 1;
};

}  // namespace mpc
