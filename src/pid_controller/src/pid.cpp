// src/pid.cpp
#include "pid_controller/pid.hpp"
#include <cmath>

PID::PID(double kp, double ki, double kd, double i_limit, double out_limit, double d_alpha)
    : kp_(kp), ki_(ki), kd_(kd), i_limit_(i_limit), out_limit_(out_limit), d_alpha_(d_alpha) {}

void PID::set_gains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PID::set_limits(double i_limit, double out_limit) {
    i_limit_ = i_limit;
    out_limit_ = out_limit;
}

void PID::reset() {
    integral_ = 0.0;
    prev_meas_ = 0.0;
    d_filt_ = 0.0;
    first_run_ = true;
}

double PID::update(double error, double measurement, double dt, bool freeze_integral) {
    if (dt <= 0.0) return 0.0;

    // Intégrale bornée : |ki * integral| <= i_limit
    if (!freeze_integral && ki_ > 1e-9) {
        integral_ += error * dt;
        const double max_int = i_limit_ / ki_;
        integral_ = std::clamp(integral_, -max_int, max_int);
    }
    if (ki_ <= 1e-9) integral_ = 0.0;

    // Dérivée sur la mesure, filtrée
    double d_raw = 0.0;
    if (first_run_) {
        first_run_ = false;
    } else {
        d_raw = -(measurement - prev_meas_) / dt;
    }
    prev_meas_ = measurement;
    d_filt_ += d_alpha_ * (d_raw - d_filt_);

    const double out = kp_ * error + ki_ * integral_ + kd_ * d_filt_;
    return std::clamp(out, -out_limit_, out_limit_);
}
