#include "pid_controller/cascade_controller.hpp"
#include <algorithm>
#include <cmath>

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

CascadeController::CascadeController() {
    // Sortie des PID de vitesse angulaire = accélération angulaire désirée (rad/s^2).
    // Elle est multipliée ensuite par l'inertie -> couple (N.m).
    pid_rate_roll_  = PID(24.0, 2.0, 0.4, 10.0, 200.0, 0.3);
    pid_rate_pitch_ = PID(24.0, 2.0, 0.4, 10.0, 200.0, 0.3);
    pid_rate_yaw_   = PID(4.0, 1.0, 0.0, 5.0, 50.0, 1.0);
    build_mixer();
}

void CascadeController::set_params(const DroneParams& p) {
    prm_ = p;
    build_mixer();
}

void CascadeController::set_angle_gains(double kp_rp, double kp_yaw, double max_rate_rp,
                                        double max_rate_yaw) {
    kp_ang_rp_ = kp_rp;
    kp_ang_yaw_ = kp_yaw;
    max_rate_rp_ = max_rate_rp;
    max_rate_yaw_ = max_rate_yaw;
}

void CascadeController::set_rate_gains(double kp_rp, double ki_rp, double kd_rp,
                                       double kp_yaw, double ki_yaw, double kd_yaw) {
    pid_rate_roll_.set_gains(kp_rp, ki_rp, kd_rp);
    pid_rate_pitch_.set_gains(kp_rp, ki_rp, kd_rp);
    pid_rate_yaw_.set_gains(kp_yaw, ki_yaw, kd_yaw);
}

void CascadeController::reset() {
    pid_rate_roll_.reset();
    pid_rate_pitch_.reset();
    pid_rate_yaw_.reset();
}

// Matrice d'allocation A : [T, tx, ty, tz]^T = A * [F0..F3]^T
//   T  = sum F_i
//   tx = sum  y_i * F_i
//   ty = sum -x_i * F_i
//   tz = sum (km/kf) * rot_dir_i * F_i
// On l'inverse une fois pour toutes (Gauss-Jordan 4x4).
void CascadeController::build_mixer() {
    const double c = prm_.km / prm_.kf;
    double a[4][8];
    for (int i = 0; i < 4; ++i) {
        a[0][i] = 1.0;
        a[1][i] = prm_.ry[i];
        a[2][i] = -prm_.rx[i];
        a[3][i] = c * prm_.rot_dir[i];
    }
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) a[r][4 + k] = (r == k) ? 1.0 : 0.0;

    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r)
            if (std::fabs(a[r][col]) > std::fabs(a[piv][col])) piv = r;
        for (int k = 0; k < 8; ++k) std::swap(a[col][k], a[piv][k]);
        const double d = a[col][col];
        for (int k = 0; k < 8; ++k) a[col][k] /= d;
        for (int r = 0; r < 4; ++r) {
            if (r == col) continue;
            const double f = a[r][col];
            for (int k = 0; k < 8; ++k) a[r][k] -= f * a[col][k];
        }
    }
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) mix_inv_[r][k] = a[r][4 + k];
}

std::array<double, 4> CascadeController::mix(double thrust, double tx, double ty,
                                              double tz) const {
    const double fmax = prm_.kf * prm_.max_omega * prm_.max_omega;
    const double u[4] = {thrust, tx, ty, tz};

    // Partie "poussée" et partie "couples" séparées pour pouvoir prioriser l'attitude
    std::array<double, 4> base{}, diff{};
    for (int i = 0; i < 4; ++i) {
        base[i] = mix_inv_[i][0] * u[0];
        diff[i] = mix_inv_[i][1] * u[1] + mix_inv_[i][2] * u[2] + mix_inv_[i][3] * u[3];
    }

    // Si les couples demandés sont trop grands pour tenir dans [0, fmax], on les réduit.
    const double dmax = *std::max_element(diff.begin(), diff.end());
    const double dmin = *std::min_element(diff.begin(), diff.end());
    if (dmax - dmin > fmax) {
        const double s = fmax / (dmax - dmin);
        for (auto& d : diff) d *= s;
    }

    // Puis on décale la poussée pour garder l'attitude (priorité à la stabilité)
    double shift = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double f = base[i] + diff[i];
        if (f > fmax) shift = std::min(shift, fmax - f);
    }
    for (int i = 0; i < 4; ++i) {
        const double f = base[i] + diff[i] + shift;
        if (f < 0.0) shift = std::max(shift, -(base[i] + diff[i]));
    }

    std::array<double, 4> forces{};
    for (int i = 0; i < 4; ++i) forces[i] = std::clamp(base[i] + diff[i] + shift, 0.0, fmax);
    return forces;
}

std::array<double, 4> CascadeController::compute(const AttitudeCmd& cmd, const ImuData& imu,
                                                 double dt, bool freeze_integral) {
    // ---------- Boucle externe : angle -> vitesse angulaire désirée ----------
    double p_des = kp_ang_rp_ * (cmd.roll_des - imu.roll);
    double q_des = kp_ang_rp_ * (cmd.pitch_des - imu.pitch);
    double r_des = kp_ang_yaw_ * wrap_pi(cmd.yaw_des - imu.yaw) + cmd.yaw_rate_ff;

    p_des = std::clamp(p_des, -max_rate_rp_, max_rate_rp_);
    q_des = std::clamp(q_des, -max_rate_rp_, max_rate_rp_);
    r_des = std::clamp(r_des, -max_rate_yaw_, max_rate_yaw_);

    // ---------- Boucle interne : vitesse angulaire -> couple ----------
    const double ax = pid_rate_roll_.update(p_des - imu.p, imu.p, dt, freeze_integral);
    const double ay = pid_rate_pitch_.update(q_des - imu.q, imu.q, dt, freeze_integral);
    const double az = pid_rate_yaw_.update(r_des - imu.r, imu.r, dt, freeze_integral);

    const double tx = prm_.inertia[0] * ax;
    const double ty = prm_.inertia[1] * ay;
    const double tz = prm_.inertia[2] * az;

    // ---------- Mixer en force puis conversion en vitesse rotor ----------
    const auto forces = mix(cmd.thrust, tx, ty, tz);
    std::array<double, 4> omega{};
    for (int i = 0; i < 4; ++i) omega[i] = std::sqrt(forces[i] / prm_.kf);
    return omega;
}
