// Vérification hors ligne du MPC (sans Isaac Sim) :
//  1. affiche le modèle de prédiction, Q, R, le coût terminal P, le gain de Kalman ;
//  2. simule le modèle NON LINÉAIRE (Newton-Euler, RK4 600 Hz, mixer saturé) commandé par la chaîne
//     complète Kalman + MPC à 60 Hz, sur plusieurs scénarios, dont du vent et une erreur de masse ;
//  3. mesure le temps de calcul du QP.
// usage : ros2 run mpc_controller mpc_check
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>

#include "mpc_controller/mpc_pipeline.hpp"

using namespace mpc;
using lqr::FullState;

static const Eigen::IOFormat FMT(4, 0, "  ", "\n", "  [", "]");
static void print(const char* name, const Eigen::MatrixXd& M) {
    std::cout << "\n" << name << " (" << M.rows() << "x" << M.cols() << ") =\n" << M.format(FMT) << "\n";
}

struct Sim {
    double max_tilt = 0, max_pred_tilt = 0, solve_ms = 0, max_solve_ms = 0;
    int qp_iter = 0, steps = 0, qp_fail = 0;
    FullState s;
    Eigen::Vector3d d_est = Eigen::Vector3d::Zero();
};

using StickFn = std::function<lqr::Reference(double, const FullState&)>;

static Sim simulate(MpcPipeline& pl, const lqr::DroneParams& real, FullState s, double dur,
                    const StickFn& stick, const Eigen::Vector3d& wind_acc = Eigen::Vector3d::Zero()) {
    const double dt = 1.0 / 60.0;
    const int sub = 10;
    lqr::Mixer mixer(real);
    Sim r;
    for (double t = 0; t < dur; t += dt) {
        lqr::Measurement m;
        m.v_world = s.segment<3>(3);
        m.phi = s(6); m.theta = s(7); m.psi = s(8);
        m.p = s(9); m.q = s(10); m.r = s(11);
        const auto t0 = std::chrono::steady_clock::now();
        const PipelineOutput o = pl.step(m, stick(t, s), dt);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        r.solve_ms += ms;
        r.max_solve_ms = std::max(r.max_solve_ms, ms);
        r.qp_iter += o.mpc.qp.iterations;
        r.qp_fail += o.mpc.qp.converged ? 0 : 1;
        r.steps++;
        r.max_pred_tilt = std::max(r.max_pred_tilt, o.mpc.predicted_max_tilt);
        std::array<double, 4> F;
        for (int i = 0; i < 4; ++i) F[i] = real.kf * o.omega[i] * o.omega[i];
        const Eigen::Vector4d wr = mixer.wrench(F);
        const Eigen::Vector3d tau(wr(1), wr(2), wr(3));
        const double h = dt / sub;
        auto f = [&](const FullState& x) {
            FullState dx = lqr::nonlinear_derivative(real, x, wr(0), tau);
            dx.segment<3>(3) += wind_acc;  // force extérieure (vent), inconnue du contrôleur
            return dx;
        };
        for (int k = 0; k < sub; ++k) {
            const FullState k1 = f(s), k2 = f(s + 0.5 * h * k1), k3 = f(s + 0.5 * h * k2), k4 = f(s + h * k3);
            s += h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);
        }
        r.max_tilt = std::max({r.max_tilt, std::abs(s(6)), std::abs(s(7))});
        r.d_est = o.disturbance;
    }
    r.s = s;
    return r;
}

int main() {
    lqr::DroneParams p;
    MpcSettings ms;               // réglages finaux (identiques à config/mpc_params.yaml)
    ms.weights.v_h = 0.15;
    ms.weights.angle = 0.3;
    ms.tilt_max = 0.45 - 0.04;    // max_tilt - tilt_margin
    KalmanNoise kn;
    MpcPipeline pl;
    pl.configure(p, ms, kn, 1.0 / 60.0);
    const auto& c = pl.controller();

    std::printf("=== MPC : même modèle que le LQR, prédiction au pas Ts = %.3f s, horizon N = %d (%.2f s) ===\n",
                ms.dt, ms.horizon, ms.dt * ms.horizon);
    print("Ad (Ts)", c.model().Ad);
    print("Bd (Ts)", c.model().Bd);
    print("Q (Bryson)", c.Q());
    print("R (Bryson)", c.Rw());
    print("P terminal (Riccati)", c.P_terminal());
    print("K du LQR équivalent (sans contraintes, même Q, R, Ts)", c.K_lqr());
    print("Gain de Kalman L (états + perturbations x mesures)", pl.kalman().gain());
    std::printf("Riccati du filtre : %d itérations\n", pl.kalman().riccati_iterations());
    std::printf("Contraintes : inclinaison <= %.2f rad (%.0f°), %.1f N <= T <= %.1f N, |tau_xy| <= %.1f, |tau_z| <= %.2f N.m\n",
                ms.tilt_max, ms.tilt_max * 180 / M_PI, ms.thrust_min, ms.thrust_max, ms.tau_rp_max, ms.tau_yaw_max);

    auto hover = [](double, const FullState&) { return lqr::Reference{}; };
    auto report = [](const char* name, const Sim& r) {
        std::printf("   QP : %.1f itérations ADMM en moyenne, %.3f ms en moyenne (max %.2f ms), %d non convergés sur %d\n",
                    double(r.qp_iter) / r.steps, r.solve_ms / r.steps, r.max_solve_ms, r.qp_fail, r.steps);
        (void)name;
    };

    std::printf("\n=== Simulation non linéaire (RK4 600 Hz, Kalman + MPC 60 Hz, mixer saturé) ===\n");
    {
        FullState s = FullState::Zero(); s(2) = 2; s(3) = 0.5; s(6) = 5 * M_PI / 180; s(9) = 0.5;
        pl.reset();
        const Sim r = simulate(pl, p, s, 6, hover);
        std::printf("1. Perturbation (roll 5°, vx 0,5 m/s) -> après 6 s : |v| = %.4f m/s, dérive x = %.3f m, inclinaison max %.1f°\n",
                    r.s.segment<3>(3).norm(), r.s(0), r.max_tilt * 180 / M_PI);
        report("", r);
    }
    {
        FullState s = FullState::Zero(); s(2) = 2;
        double x_rel = 0, v_rel = 0;
        auto stick = [&](double t, const FullState& st) {
            lqr::Reference ref;
            if (t < 1.2) ref.v_av = 2.0; else if (x_rel == 0) { x_rel = st(0); v_rel = st(3); }
            return ref;
        };
        pl.reset();
        const Sim r = simulate(pl, p, s, 6, stick);
        std::printf("2. Avant 1,2 s (2 m/s) puis relâché -> vitesse au relâché %.2f m/s, arrêt en %.2f m, v finale %.4f m/s, "
                    "inclinaison max %.1f° (contrainte %.0f°)\n",
                    v_rel, r.s(0) - x_rel, r.s.segment<3>(3).norm(), r.max_tilt * 180 / M_PI, ms.tilt_max * 180 / M_PI);
        report("", r);
    }
    {
        FullState s = FullState::Zero(); s(2) = 2;
        auto stick = [&](double, const FullState&) { lqr::Reference ref; ref.v_av = 2.0; ref.v_g = 2.0; return ref; };
        pl.reset();
        const Sim r = simulate(pl, p, s, 4, stick);
        std::printf("3. Diagonale à fond 4 s -> v = (%.2f, %.2f) m/s, inclinaison max %.1f° (prévue par le MPC %.1f°, contrainte %.0f°)\n",
                    r.s(3), r.s(4), r.max_tilt * 180 / M_PI, r.max_pred_tilt * 180 / M_PI, ms.tilt_max * 180 / M_PI);
    }
    {
        FullState s = FullState::Zero(); s(2) = 2;
        double z_rel = 0;
        auto stick = [&](double t, const FullState& st) {
            lqr::Reference ref;
            if (t < 1.5) { ref.v_z = 1.5; ref.freeze_integral = true; } else if (z_rel == 0) z_rel = st(2);
            return ref;
        };
        pl.reset();
        const Sim r = simulate(pl, p, s, 6, stick);
        std::printf("4. Montée 1,5 s puis relâché -> dépassement %.3f m, vz finale %.4f m/s\n", r.s(2) - z_rel, r.s(5));
    }
    {
        FullState s = FullState::Zero(); s(2) = 2;
        auto stick = [&](double t, const FullState& st) {
            lqr::Reference ref; ref.psi = t < 2 ? st(8) : 2.0; ref.r = t < 2 ? 1.0 : 0.0; return ref;
        };
        pl.reset();
        const Sim r = simulate(pl, p, s, 5, stick);
        std::printf("5. Yaw 2 s à 1 rad/s -> cap final %.3f rad (consigne 2,0)\n", r.s(8));
    }
    {
        MpcPipeline wrong;
        lqr::DroneParams pw = p; pw.mass = 1.50;
        wrong.configure(pw, ms, kn, 1.0 / 60.0);
        FullState s = FullState::Zero(); s(2) = 2;
        const Sim r = simulate(wrong, p, s, 10, hover);
        std::printf("6. Masse sous-estimée de 7 %% -> après 10 s : z = %.3f m (départ 2,0), vz = %.4f m/s, d_z estimée = %.3f m/s²\n",
                    r.s(2), r.s(5), r.d_est(2));
    }
    {
        FullState s = FullState::Zero(); s(2) = 2;
        const Eigen::Vector3d wind(1.0 / p.mass, 0.5 / p.mass, 0);  // poussée de 1 N vers x, 0,5 N vers y
        pl.reset();
        const Sim r = simulate(pl, p, s, 10, hover, wind);
        std::printf("7. Vent constant (1 N en x, 0,5 N en y) -> après 10 s : v = (%.4f, %.4f) m/s, déplacement (%.2f, %.2f) m, "
                    "perturbation estimée (%.3f, %.3f) m/s² (vraie %.3f, %.3f)\n",
                    r.s(3), r.s(4), r.s(0), r.s(1), r.d_est(0), r.d_est(1), wind(0), wind(1));
    }
    return 0;
}
