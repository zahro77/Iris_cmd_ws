// Vérification hors ligne du contrôleur Takagi-Sugeno (sans Isaac Sim).
// Simule le modèle NON LINÉAIRE complet (Newton-Euler, terme gyroscopique, RK4 600 Hz, mixer saturé,
// retard d'actionnement d'une période comme dans Isaac) commandé à 60 Hz, et compare :
//   TS (441 modèles, gains LMI)  vs  un seul modèle linéaire (point 0 deg, même synthèse)
// usage : ros2 run ts_controller ts_check [dossier_gains] [--nq]
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>

#include "ts_controller/ts_controller.hpp"

using lqr::FullState;
using StickFn = std::function<ts::Reference(double, const FullState&)>;

struct Sim {
    double max_tilt = 0, max_rate = 0, alt_loss = 0, v_end = 0, tilt_end = 0;
    double peak_theta = 0, peak_phi = 0;
    int lyap_up = 0, lyap_n = 0;
    double att_err_sq = 0, yaw_err_sq = 0;   // erreurs de suivi pendant la phase acro
    int acro_n = 0;
    bool diverged = false;
    FullState s;
};

static Sim simulate(ts::TsController& c, const lqr::DroneParams& p, FullState s, double dur,
                    const StickFn& stick, bool check_lyap = false) {
    const double dt = 1.0 / 60.0;
    const int sub = 10;
    lqr::Mixer mixer(p);
    std::array<double, 4> w_applied{};
    for (int i = 0; i < 4; ++i) w_applied[i] = std::sqrt(p.mass * p.g / 4 / p.kf);
    Sim r;
    const double z0 = s(2);
    double V_prev = -1;
    for (double t = 0; t < dur; t += dt) {
        ts::Measurement m;
        m.v_world = s.segment<3>(3);
        m.phi = s(6); m.theta = s(7); m.psi = s(8);
        m.p = s(9); m.q = s(10); m.r = s(11);
        const ts::Reference ref = stick(t, s);
        const ts::Output o = c.compute(m, ref, dt);
        if (ref.mode == ts::Mode::Acro && t > 0.5) {   // après la montée de la consigne
            r.att_err_sq += std::pow(s(6) - ref.phi, 2) + std::pow(s(7) - ref.theta, 2);
            r.yaw_err_sq += std::pow(s(11) - ref.r, 2);
            r.acro_n++;
        }
        if (check_lyap && ref.mode == ts::Mode::Normal && ref.v_av == 0 && ref.v_g == 0) {
            if (V_prev >= 0) {
                r.lyap_n++;
                if (o.V > V_prev * (1 + 1e-6) + 1e-9) r.lyap_up++;
            }
            V_prev = o.V;
        } else {
            V_prev = -1;
        }
        // retard d'une période : on applique la commande du pas précédent
        std::array<double, 4> F;
        for (int i = 0; i < 4; ++i) F[i] = p.kf * w_applied[i] * w_applied[i];
        w_applied = o.omega;
        const Eigen::Vector4d wr = mixer.wrench(F);
        const Eigen::Vector3d tau(wr(1), wr(2), wr(3));
        const double h = dt / sub;
        for (int k = 0; k < sub; ++k) {
            const FullState k1 = lqr::nonlinear_derivative(p, s, wr(0), tau);
            const FullState k2 = lqr::nonlinear_derivative(p, s + 0.5 * h * k1, wr(0), tau);
            const FullState k3 = lqr::nonlinear_derivative(p, s + 0.5 * h * k2, wr(0), tau);
            const FullState k4 = lqr::nonlinear_derivative(p, s + h * k3, wr(0), tau);
            s += h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);
        }
        if (!s.allFinite() || std::abs(s(6)) > 1.5 || std::abs(s(7)) > 1.5) {
            r.diverged = true;
            break;
        }
        r.max_tilt = std::max({r.max_tilt, std::abs(s(6)), std::abs(s(7))});
        r.peak_theta = std::max(r.peak_theta, std::abs(s(7)));
        r.peak_phi = std::max(r.peak_phi, std::abs(s(6)));
        r.max_rate = std::max(r.max_rate, s.segment<3>(9).norm());
        r.alt_loss = std::max(r.alt_loss, z0 - s(2));
    }
    r.s = s;
    r.v_end = s.segment<3>(3).norm();
    r.tilt_end = std::max(std::abs(s(6)), std::abs(s(7)));
    return r;
}

static double deg(double r) { return r * 180.0 / M_PI; }

int main(int argc, char** argv) {
    std::string dir = ament_index_cpp::get_package_share_directory("ts_controller") + "/config";
    bool nq = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--nq") nq = true;
        else dir = a;
    }
    lqr::DroneParams p;
    ts::TsController ts_ctrl, lin_ctrl;
    std::string err;
    if (!ts_ctrl.configure(p, dir, nq, &err) || !lin_ctrl.configure(p, dir, nq, &err)) {
        std::printf("Erreur : %s\n", err.c_str());
        return 1;
    }
    lin_ctrl.set_single_model(true);
    std::printf("=== Vérification TS (%s), modèle non linéaire complet, retard 1 période ===\n",
                nq ? "non quadratique, non-PDC" : "quadratique, PDC");

    auto run_both = [&](const char* name, FullState s0, double dur, const StickFn& f, bool lyap) {
        ts_ctrl.reset();
        lin_ctrl.reset();
        const Sim a = simulate(ts_ctrl, p, s0, dur, f, lyap);
        const Sim b = simulate(lin_ctrl, p, s0, dur, f, false);
        auto line = [](const char* who, const Sim& r) {
            if (r.diverged) {
                std::printf("   %-15s DIVERGE (perte de contrôle)\n", who);
                return;
            }
            std::printf("   %-15s inclinaison max %5.1f°  vitesse ang. max %4.1f rad/s  perte d'altitude %5.2f m"
                        "  fin : |v| %.3f m/s, inclinaison %.2f°\n",
                        who, deg(r.max_tilt), r.max_rate, r.alt_loss, r.v_end, deg(r.tilt_end));
            if (r.acro_n > 0)
                std::printf("   %-15s suivi acro : erreur d'attitude RMS %.2f°, erreur de vitesse de lacet RMS %.3f rad/s\n",
                            "", deg(std::sqrt(r.att_err_sq / r.acro_n)), std::sqrt(r.yaw_err_sq / r.acro_n));
        };
        std::printf("%s\n", name);
        line("TS (441)", a);
        line("1 modèle (0°)", b);
        if (lyap && a.lyap_n > 0)
            std::printf("   Lyapunov TS : V(x) a augmenté sur %d pas sur %d (%.1f %%)\n", a.lyap_up, a.lyap_n,
                        100.0 * a.lyap_up / a.lyap_n);
        return a;
    };

    FullState s0 = FullState::Zero();
    s0(2) = 12.0;
    auto hover = [](double, const FullState&) { return ts::Reference{}; };

    {   // 1. récupération d'une grande perturbation
        FullState s = s0;
        s(6) = 40 * M_PI / 180;
        s(7) = -30 * M_PI / 180;
        s(3) = 1.5;
        s(9) = 2.0;
        run_both("1. Perturbation : roulis 40°, tangage -30°, vx 1,5 m/s, p 2 rad/s -> retour au stationnaire (6 s)",
                 s, 6.0, hover, true);
    }
    for (double a_deg : {30.0, 45.0, 55.0}) {   // 2-4. échelons acro en tangage, tenus 1 s, puis relâchés
        const double a = a_deg * M_PI / 180;
        auto acro = [a](double t, const FullState&) {
            ts::Reference r;
            if (t < 1.0) {
                r.mode = ts::Mode::Acro;
                r.theta = a;
            }
            return r;
        };
        char name[160];
        std::snprintf(name, sizeof name, "%d. Acro : tangage %.0f° tenu 1 s puis relâché (stationnaire)",
                      a_deg == 30.0 ? 2 : a_deg == 45.0 ? 3 : 4, a_deg);
        const Sim r = run_both(name, s0, 6.0, acro, false);
        if (!r.diverged) std::printf("   TS : angle atteint %.1f° (consigne %.0f°)\n", deg(r.peak_theta), a_deg);
    }
    {   // 5. acro combiné roulis + tangage 45°
        auto acro = [](double t, const FullState&) {
            ts::Reference r;
            if (t < 1.0) {
                r.mode = ts::Mode::Acro;
                r.theta = 45 * M_PI / 180;
                r.phi = -45 * M_PI / 180;
            }
            return r;
        };
        run_both("5. Acro : roulis -45° + tangage 45° tenus 1 s puis relâchés", s0, 6.0, acro, false);
    }
    {   // 6b. acro combiné +-50 deg pendant une rotation de lacet (couplage cinématique fort)
        auto acro = [](double t, const FullState& st) {
            ts::Reference r;
            if (t < 2.0) {
                r.mode = ts::Mode::Acro;
                r.theta = 40 * M_PI / 180;
                r.phi = -40 * M_PI / 180;
                r.r = 1.0;
                r.psi = st(8);
            }
            return r;
        };
        run_both("5b. Acro : roulis -40° + tangage 40° (54° réels) tenus 2 s avec lacet à 1 rad/s, puis relâchés",
                 s0, 6.0, acro, false);
    }
    {   // 6. freinage depuis 4 m/s
        FullState s = s0;
        s(3) = 4.0;
        run_both("6. Mode normal : freinage depuis 4 m/s (touches relâchées)", s, 6.0, hover, true);
    }
    return 0;
}
