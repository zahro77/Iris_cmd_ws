// include/pid_controller/cascade_controller.hpp
#pragma once
#include <array>
#include "pid_controller/pid.hpp"

// Repère body = FLU (x avant, y gauche, z haut), comme Isaac Sim / ROS.
//  roll  > 0 : côté gauche monte (penche à droite)
//  pitch > 0 : nez vers le bas (avance)
//  yaw   > 0 : rotation anti-horaire vue du dessus

struct AttitudeCmd {
    double roll_des;      // rad
    double pitch_des;     // rad
    double yaw_rate_ff;   // rad/s (feed-forward du stick de yaw)
    double yaw_des;       // rad (cap à tenir)
    double thrust;        // N, poussée totale
};

struct ImuData {
    double roll = 0, pitch = 0, yaw = 0;   // rad
    double p = 0, q = 0, r = 0;            // rad/s (repère body)
};

struct DroneParams {
    double kf = 8.54858e-6;               // F = kf * w^2  (w en rad/s)
    double km = 1e-6;                     // M = km * w^2
    double max_omega = 1100.0;            // rad/s
    std::array<double, 3> inertia{0.029125, 0.029125, 0.055225};
    // Position des rotors dans le repère body (lu dans iris.usd)
    std::array<double, 4> rx{0.13798545, -0.12511168, 0.138, -0.1241536};
    std::array<double, 4> ry{-0.20671639, 0.21875414, 0.20257577, -0.2223458};
    // Sens du couple de réaction (identique au script Isaac : rot_dir)
    std::array<double, 4> rot_dir{-1.0, -1.0, 1.0, 1.0};
};

class CascadeController {
public:
    CascadeController();

    void set_params(const DroneParams& p);
    void set_angle_gains(double kp_rp, double kp_yaw, double max_rate_rp, double max_rate_yaw);
    void set_rate_gains(double kp_rp, double ki_rp, double kd_rp,
                        double kp_yaw, double ki_yaw, double kd_yaw);
    void reset();

    // Retourne la vitesse de chaque rotor en rad/s
    std::array<double, 4> compute(const AttitudeCmd& cmd, const ImuData& imu, double dt,
                                  bool freeze_integral);

    // Mixer : (poussée N, couples N.m) -> forces par rotor (N)
    std::array<double, 4> mix(double thrust, double tx, double ty, double tz) const;

private:
    void build_mixer();

    DroneParams prm_;
    double kp_ang_rp_ = 5.0, kp_ang_yaw_ = 2.0;
    double max_rate_rp_ = 3.0, max_rate_yaw_ = 1.5;
    PID pid_rate_roll_, pid_rate_pitch_, pid_rate_yaw_;
    double mix_inv_[4][4];  // inverse de la matrice d'allocation
};
