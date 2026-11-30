// include/pid_controller/pid.hpp
#pragma once
#include <algorithm>

// PID avec :
//  - dérivée sur la MESURE (pas de "kick" quand la consigne change)
//  - filtre passe-bas sur la dérivée
//  - intégrale bornée (anti-windup) + gel de l'intégrale possible
class PID {
public:
    PID(double kp = 0.0, double ki = 0.0, double kd = 0.0,
        double i_limit = 0.0, double out_limit = 1e9, double d_alpha = 1.0);

    void set_gains(double kp, double ki, double kd);
    void set_limits(double i_limit, double out_limit);
    void reset();

    // error = consigne - mesure ; measurement sert à la dérivée
    double update(double error, double measurement, double dt, bool freeze_integral = false);

    double integral_term() const { return ki_ * integral_; }

private:
    double kp_, ki_, kd_;
    double i_limit_, out_limit_;
    double d_alpha_;          // 1.0 = pas de filtre, 0.2 = fort filtrage
    double integral_ = 0.0;
    double prev_meas_ = 0.0;
    double d_filt_ = 0.0;
    bool first_run_ = true;
};
