#include "mpc_controller/mpc_pipeline.hpp"

#include <algorithm>
#include <cmath>

namespace mpc {

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

void MpcPipeline::configure(const lqr::DroneParams& p, const MpcSettings& s, const KalmanNoise& n,
                            double control_dt, int delay_steps) {
    p_ = p;
    delay_steps_ = std::max(0, delay_steps);
    mpc_.configure(p, s);
    kf_.configure(lqr::linearize_hover(p), control_dt, n);
    ground_.configure(p, lqr::BrysonLimits(), control_dt);
    mixer_.set_params(p);
    reset();
}

void MpcPipeline::reset() {
    kf_.clear();
    mpc_.reset();
    u_applied_.setZero();
    xi_ = 0.0;
}

PipelineOutput MpcPipeline::step(const lqr::Measurement& m, const lqr::Reference& ref, double dt) {
    // ---- Mesures dans le repère du cap ----
    const double c = std::cos(m.psi), s = std::sin(m.psi);
    Eigen::Matrix<double, NXP, 1> y;
    y << c * m.v_world.x() + s * m.v_world.y(), -s * m.v_world.x() + c * m.v_world.y(),
        m.v_world.z(), m.phi, m.theta, m.psi, m.p, m.q, m.r;

    // ---- Estimateur : filtre de Kalman (état + perturbations) ----
    kf_.step(u_applied_, y);
    // Compensation du retard : on optimise à partir de l'état où sera le drone quand la commande agira
    const Eigen::Matrix<double, NXP, 1> xh = kf_.predict_ahead(u_applied_, delay_steps_);

    // ---- Intégrale de la vitesse verticale (même état xi que le LQR) ----
    if (!ref.freeze_integral) xi_ = std::clamp(xi_ + (xh(lqr::VZ) - ref.v_z) * dt, -2.0, 2.0);

    Eigen::Matrix<double, lqr::NX, 1> x, x_ref = Eigen::Matrix<double, lqr::NX, 1>::Zero();
    x << xh, xi_;
    x_ref(lqr::VAV) = ref.v_av;
    x_ref(lqr::VG) = ref.v_g;
    x_ref(lqr::VZ) = ref.v_z;
    x_ref(lqr::PSI) = ref.psi;
    x_ref(lqr::R) = ref.r;

    // ---- Point d'équilibre visé, puis MPC sur l'écart ----
    const MpcTarget t = mpc_.target(x_ref, kf_.d());
    Eigen::Matrix<double, lqr::NX, 1> e0 = x - t.x_s;
    e0(lqr::PSI) = wrap_pi(e0(lqr::PSI));
    e0(lqr::XI) = xi_;

    PipelineOutput out;
    out.mpc = mpc_.solve(e0, t);
    out.disturbance = kf_.d();
    return finish(m, out.mpc.u, out);
}

PipelineOutput MpcPipeline::ground(const lqr::Measurement& m, double idle_thrust) {
    reset();
    const lqr::Command g = ground_.compute_ground(m, idle_thrust);
    PipelineOutput out;
    out.thrust = g.thrust;
    out.omega = g.omega;
    out.u = g.u;
    return out;
}

PipelineOutput MpcPipeline::finish(const lqr::Measurement& m, const Eigen::Vector4d& u,
                                   PipelineOutput out) {
    const double tilt_cos = std::max(0.5, std::cos(m.phi) * std::cos(m.theta));
    out.u = u;
    out.thrust = std::max(0.0, (p_.mass * p_.g + u(lqr::DT)) / tilt_cos);
    const auto F = mixer_.forces(out.thrust, u(lqr::TX), u(lqr::TY), u(lqr::TZ));
    for (int i = 0; i < 4; ++i) out.omega[i] = std::sqrt(F[i] / p_.kf);
    // Ce que les rotors produisent vraiment (après saturation) -> entrée du filtre au pas suivant
    const Eigen::Vector4d w = mixer_.wrench(F);
    u_applied_ << w(0) * tilt_cos - p_.mass * p_.g, w(1), w(2), w(3);
    return out;
}

}  // namespace mpc
