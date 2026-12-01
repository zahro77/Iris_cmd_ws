// Modèle du drone Iris pour la commande LQR.
//
// Repère FLU (x avant, y gauche, z haut), comme Isaac Sim et ROS.
//  roll  phi   > 0 : côté gauche monte
//  pitch theta > 0 : nez vers le bas (le drone avance)
//  yaw   psi   > 0 : rotation anti-horaire vue du dessus
//
// Modèle non linéaire (Newton-Euler) :
//   m v'  = R(phi,theta,psi) [0 0 T]^T - [0 0 m g]^T          (translation, repère monde)
//   eta'  = W(phi,theta) omega                                (cinématique des angles d'Euler)
//   J w'  + w x (J w) = tau                                   (rotation, repère body)
//
// Linéarisation autour du vol stationnaire (phi = theta = 0, omega = 0, T = m g, psi quelconque),
// vitesses exprimées dans le repère du CAP (avant / gauche / haut) :
//   v_av' =  g theta      v_g' = -g phi      v_z' = dT / m
//   phi'  =  p            theta' = q          psi' = r
//   p'    =  tau_x / Jx   q'     = tau_y / Jy r'   = tau_z / Jz
//   xi'   =  v_z          (intégrale de l'erreur de vitesse verticale, action intégrale)
//
// État  x = [v_av, v_g, v_z, phi, theta, psi, p, q, r, xi]   (10)
// Entrée u = [dT, tau_x, tau_y, tau_z]                        (4)   avec T = m g + dT
// Sortie y = C x + D u, C = I (tout est mesuré ou estimé à partir de l'IMU), D = 0
#pragma once
#include <Eigen/Dense>
#include <array>

namespace lqr {

constexpr int NX = 10;
constexpr int NU = 4;
using StateVec = Eigen::Matrix<double, NX, 1>;
using InputVec = Eigen::Matrix<double, NU, 1>;
using MatA = Eigen::Matrix<double, NX, NX>;
using MatB = Eigen::Matrix<double, NX, NU>;
using MatC = Eigen::Matrix<double, NX, NX>;
using MatD = Eigen::Matrix<double, NX, NU>;
using MatK = Eigen::Matrix<double, NU, NX>;
using MatQ = Eigen::Matrix<double, NX, NX>;
using MatR = Eigen::Matrix<double, NU, NU>;

// Indices de l'état
enum State { VAV = 0, VG, VZ, PHI, THETA, PSI, P, Q, R, XI };
// Indices de l'entrée
enum Input { DT = 0, TX, TY, TZ };

struct DroneParams {
    double mass = 1.62;                                   // kg (mesuré en vol stationnaire)
    double g = 9.81;                                      // m/s^2
    std::array<double, 3> inertia{0.029125, 0.029125, 0.055225};  // kg m^2 (iris.usd)
    double kf = 8.54858e-6;                               // F = kf w^2
    double km = 1e-6;                                     // M = km w^2
    double max_omega = 1100.0;                            // rad/s
    // Position des rotors dans le repère body (iris.usd)
    std::array<double, 4> rx{0.13798545, -0.12511168, 0.138, -0.1241536};
    std::array<double, 4> ry{-0.20671639, 0.21875414, 0.20257577, -0.2223458};
    // Sens du couple de réaction (identique au Script Node d'Isaac)
    std::array<double, 4> rot_dir{-1.0, -1.0, 1.0, 1.0};
};

// Représentation d'état continue  x' = A x + B u ,  y = C x + D u
struct ContinuousModel {
    MatA A;
    MatB B;
    MatC C;
    MatD D;
};

// Modèle discret (bloqueur d'ordre zéro)  x[k+1] = Ad x[k] + Bd u[k]
struct DiscreteModel {
    MatA Ad;
    MatB Bd;
    double dt;
};

ContinuousModel linearize_hover(const DroneParams& p);
DiscreteModel discretize(const ContinuousModel& m, double dt);

// Dynamique non linéaire complète (pour la vérification hors ligne)
// s = [px py pz vx vy vz phi theta psi p q r] (repère monde pour p et v)
using FullState = Eigen::Matrix<double, 12, 1>;
FullState nonlinear_derivative(const DroneParams& p, const FullState& s, double T,
                               const Eigen::Vector3d& tau);

// Mixer : (poussée totale N, couples N.m) -> forces des 4 rotors (N), avec saturation
// qui préserve les couples (priorité à l'attitude). Puis w = sqrt(F / kf).
class Mixer {
public:
    explicit Mixer(const DroneParams& p = DroneParams());
    void set_params(const DroneParams& p);
    std::array<double, 4> forces(double T, double tx, double ty, double tz) const;
    std::array<double, 4> omegas(double T, double tx, double ty, double tz) const;
    // Poussée et couples réellement produits par des forces données
    Eigen::Vector4d wrench(const std::array<double, 4>& F) const;

private:
    DroneParams p_;
    Eigen::Matrix4d A_;     // allocation : [T tx ty tz]^T = A F
    Eigen::Matrix4d A_inv_;
};

}  // namespace lqr
