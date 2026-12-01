// Loi de commande Takagi-Sugeno complète du drone Iris (partagée par le nœud ROS 2 et ts_check).
//
// Trois sous-systèmes TS, chacun avec ses gains LMI (fichiers config/ts_gains_<kind>[_nq].txt) :
//   normal   : x = [v_av - v_ref_av, v_g - v_ref_g, phi, theta, psi - psi_ref, p, q, r - r_ref] -> tau
//   acro     : x = [phi - phi_ref, theta - theta_ref, psi - psi_ref, p, q, r - r_ref]          -> tau
//   vertical : x = [v_z - v_z_ref, xi]                                                           -> dT
// Prémisses (variables d'ordonnancement) : angles mesurés (phi, theta).
// Compensations exactes (hors TS) :
//   T   = m g / (cos phi cos theta) + dT          (anticipation de la poussée)
//   tau = tau_TS + omega x (J omega)               (terme gyroscopique)
#pragma once
#include <Eigen/Dense>
#include <array>
#include <string>

#include "lqr_controller/drone_model.hpp"
#include "ts_controller/ts_gains.hpp"

namespace ts {

enum class Mode { Normal, Acro };

struct Measurement {
    Eigen::Vector3d v_world = Eigen::Vector3d::Zero();   // vitesse estimée (repère monde)
    double phi = 0, theta = 0, psi = 0;
    double p = 0, q = 0, r = 0;
};

struct Reference {
    Mode mode = Mode::Normal;
    double v_av = 0, v_g = 0, v_z = 0;   // vitesses désirées (repère du cap)
    double phi = 0, theta = 0;           // angles désirés (mode acro)
    double psi = 0, r = 0;               // cap et vitesse de lacet désirés
    bool freeze_integral = false;
};

struct Output {
    std::array<double, 4> omega{};
    double thrust = 0;
    Eigen::Vector3d tau = Eigen::Vector3d::Zero();
    double V = 0;                 // fonction de Lyapunov du sous-système d'attitude
    int dominant_model = -1;      // modèle de plus grand poids
    double dominant_weight = 0;
    int active_models = 0;
    bool recovering = false;      // remise à plat par les gains acro (hors de la plage du mode normal)
};

class TsController {
public:
    // dir : dossier des fichiers de gains ; nonquad : variante non quadratique (non-PDC)
    bool configure(const lqr::DroneParams& p, const std::string& dir, bool nonquad, std::string* err);
    void set_single_model(bool on);   // comparaison : un seul modèle (0 deg) = contrôleur linéaire
    void set_vel_error_clip(double c) { vel_clip_ = c; }
    void reset() { xi_ = 0.0; recovering_ = false; }

    Output compute(const Measurement& m, const Reference& ref, double dt);
    Output ground(const Measurement& m, double idle_thrust);

private:
    Output finish(const Measurement& m, double dT, Eigen::Vector3d tau_ts, double thrust_override);

    lqr::DroneParams p_;
    lqr::Mixer mixer_;
    TsGains normal_, acro_, vertical_;
    double xi_ = 0.0, vel_clip_ = 1.0;
    bool recovering_ = false;
};

}  // namespace ts
