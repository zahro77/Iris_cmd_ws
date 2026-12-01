#include "ts_controller/ts_controller.hpp"

#include <algorithm>
#include <cmath>

namespace ts {

static double wrap_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

bool TsController::configure(const lqr::DroneParams& p, const std::string& dir, bool nonquad,
                              std::string* err) {
    p_ = p;
    mixer_.set_params(p);
    const std::string suf = nonquad ? "_nq.txt" : ".txt";
    if (!normal_.load(dir + "/ts_gains_normal" + suf, err)) return false;
    if (!acro_.load(dir + "/ts_gains_acro" + suf, err)) return false;
    if (!vertical_.load(dir + "/ts_gains_vertical" + suf, err)) return false;
    if (normal_.n() != 8 || acro_.n() != 6 || vertical_.n() != 2) {
        if (err) *err = "dimensions des gains inattendues";
        return false;
    }
    xi_ = 0.0;
    return true;
}

void TsController::set_single_model(bool on) {
    normal_.set_single_model(on);
    acro_.set_single_model(on);
    vertical_.set_single_model(on);
}

Output TsController::compute(const Measurement& m, const Reference& ref, double dt) {
    const double c = std::cos(m.psi), s = std::sin(m.psi);
    const double v_av = c * m.v_world.x() + s * m.v_world.y();
    const double v_g = -s * m.v_world.x() + c * m.v_world.y();
    const double v_z = m.v_world.z();
    const double e_psi = wrap_pi(m.psi - ref.psi);

    // ---- Attitude / horizontal ----
    Eigen::Vector3d tau;
    double V = 0;
    std::vector<Weight> w;
    // Récupération : la grille du mode normal ne couvre que +-30 deg. En bord de plage
    // (sortie de manœuvre acro, grosse perturbation), le drone est d'abord remis à plat par les gains
    // acro (prouvés jusqu'à +-60 deg) ; le mode normal reprend dès qu'il est revenu dans sa zone.
    // Hystérésis : entrée au-delà de 95 % de la plage (28,5 deg), sortie sous 60 % (18 deg).
    const double tilt = std::max(std::abs(m.phi), std::abs(m.theta));
    if (ref.mode != Mode::Normal) recovering_ = false;
    else if (tilt > 0.95 * normal_.max_rad()) recovering_ = true;
    else if (tilt < 0.60 * normal_.max_rad()) recovering_ = false;
    const bool recover = recovering_;
    if (ref.mode == Mode::Acro || recover) {
        // en récupération, on vise un petit angle de freinage (au lieu de 0) : le drone continue de
        // ralentir pendant la remise à plat, et la reprise par le mode normal se fait sans à-coup
        double phr = ref.phi, thr = ref.theta;
        if (recover) {
            const double lim = 15.0 * M_PI / 180.0, kb = 2.0;
            thr = std::clamp(std::atan(kb * (ref.v_av - v_av) / p_.g), -lim, lim);
            phr = std::clamp(-std::atan(kb * (ref.v_g - v_g) / p_.g), -lim, lim);
        }
        Eigen::VectorXd x(6);
        x << m.phi - phr, m.theta - thr, e_psi, m.p, m.q, m.r - ref.r;
        w = acro_.weights(m.phi, m.theta);
        tau = acro_.control(w, x, &V);
    } else {
        Eigen::VectorXd x(8);
        x << std::clamp(v_av - ref.v_av, -vel_clip_, vel_clip_),
            std::clamp(v_g - ref.v_g, -vel_clip_, vel_clip_), m.phi, m.theta, e_psi, m.p, m.q,
            m.r - ref.r;
        w = normal_.weights(m.phi, m.theta);
        tau = normal_.control(w, x, &V);
    }

    // ---- Vertical (action intégrale xi gelée pendant Z / S) ----
    if (!ref.freeze_integral) xi_ = std::clamp(xi_ + (v_z - ref.v_z) * dt, -2.0, 2.0);
    Eigen::VectorXd xv(2);
    xv << std::clamp(v_z - ref.v_z, -vel_clip_, vel_clip_), xi_;
    const double dT = vertical_.control(vertical_.weights(m.phi, m.theta), xv)(0);

    Output o = finish(m, dT, tau, -1.0);
    o.V = V;
    o.recovering = recover;
    o.active_models = static_cast<int>(w.size());
    for (const auto& wk : w)
        if (wk.h > o.dominant_weight) {
            o.dominant_weight = wk.h;
            o.dominant_model = wk.k;
        }
    return o;
}

Output TsController::ground(const Measurement& m, double idle_thrust) {
    xi_ = 0.0;
    Eigen::VectorXd x(6);
    x << m.phi, m.theta, 0.0, m.p, m.q, m.r;
    const Eigen::Vector3d tau = acro_.control(acro_.weights(m.phi, m.theta), x);
    return finish(m, 0.0, tau, idle_thrust);
}

Output TsController::finish(const Measurement& m, double dT, Eigen::Vector3d tau_ts,
                            double thrust_override) {
    Output o;
    // anticipation exacte de la poussée (cos borné : au-delà de ~65 deg, la poussée max ne suffit plus)
    const double tilt_cos = std::max(0.25, std::cos(m.phi) * std::cos(m.theta));
    o.thrust = thrust_override >= 0.0 ? thrust_override : std::max(0.0, p_.mass * p_.g / tilt_cos + dT);
    // compensation exacte du terme gyroscopique : J w' = tau - w x (J w)
    const Eigen::Vector3d w(m.p, m.q, m.r);
    const Eigen::Vector3d Jv(p_.inertia[0], p_.inertia[1], p_.inertia[2]);
    o.tau = tau_ts + w.cross(Jv.cwiseProduct(w));
    o.omega = mixer_.omegas(o.thrust, o.tau.x(), o.tau.y(), o.tau.z());
    return o;
}

}  // namespace ts
