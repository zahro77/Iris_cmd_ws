#include "lqr_controller/lqr_controller.hpp"

#include <algorithm>
#include <cmath>

namespace lqr {

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

void LqrController::configure(const DroneParams& p, const BrysonLimits& b, double dt) {
    p_ = p;
    cont_ = linearize_hover(p);
    disc_ = discretize(cont_, dt);
    Q_ = bryson_Q(b);
    R_ = bryson_R(b);
    lqr_ = solve_dlqr(disc_, Q_, R_);
    mixer_.set_params(p);
}

Command LqrController::compute(const Measurement& m, const Reference& ref, double dt) {
    // Vitesse dans le repère du cap (le modèle linéaire est écrit dans ce repère)
    const double c = std::cos(m.psi), s = std::sin(m.psi);
    const double v_av = c * m.v_world.x() + s * m.v_world.y();
    const double v_g = -s * m.v_world.x() + c * m.v_world.y();
    const double v_z = m.v_world.z();

    // Action intégrale sur la vitesse verticale (gelée pendant que le pilote monte / descend)
    if (!ref.freeze_integral) {
        xi_ = std::clamp(xi_ + (v_z - ref.v_z) * dt, -xi_max_, xi_max_);
    }

    StateVec e;
    e(VAV) = std::clamp(v_av - ref.v_av, -vel_clip_, vel_clip_);
    e(VG) = std::clamp(v_g - ref.v_g, -vel_clip_, vel_clip_);
    e(VZ) = std::clamp(v_z - ref.v_z, -vel_clip_, vel_clip_);
    e(PHI) = m.phi;
    e(THETA) = m.theta;
    e(PSI) = wrap_pi(m.psi - ref.psi);
    e(P) = m.p;
    e(Q) = m.q;
    e(R) = m.r - ref.r;
    e(XI) = xi_;
    return finish(m, e, -1.0);
}

Command LqrController::compute_ground(const Measurement& m, double idle_thrust) {
    xi_ = 0.0;
    StateVec e = StateVec::Zero();
    e(PHI) = m.phi;
    e(THETA) = m.theta;
    e(P) = m.p;
    e(Q) = m.q;
    e(R) = m.r;
    return finish(m, e, idle_thrust);
}

Command LqrController::finish(const Measurement& m, const StateVec& e, double thrust_override) {
    Command cmd;
    cmd.error = e;
    cmd.u = -lqr_.K * e;  // retour d'état u = -K x

    const double tilt_cos = std::max(0.5, std::cos(m.phi) * std::cos(m.theta));
    cmd.thrust = thrust_override >= 0.0
                     ? thrust_override
                     : std::max(0.0, (p_.mass * p_.g + cmd.u(DT)) / tilt_cos);
    cmd.tau = Eigen::Vector3d(cmd.u(TX), cmd.u(TY), cmd.u(TZ));
    cmd.omega = mixer_.omegas(cmd.thrust, cmd.tau.x(), cmd.tau.y(), cmd.tau.z());
    return cmd;
}

}  // namespace lqr
