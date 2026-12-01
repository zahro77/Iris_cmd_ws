// Vérification hors ligne du LQR (sans Isaac Sim) :
//  1. affiche A, B, C, D, Ad, Bd, Q, R, K et les pôles en boucle fermée ;
//  2. simule le modèle NON LINÉAIRE (Newton-Euler, RK4 à 600 Hz, mixer avec saturation)
//     commandé par le LQR à 60 Hz, sur plusieurs scénarios.
// usage : ros2 run lqr_controller lqr_check
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>

#include "lqr_controller/lqr_controller.hpp"

using namespace lqr;

static const Eigen::IOFormat FMT(4, 0, "  ", "\n", "  [", "]");

static void print(const char* name, const Eigen::MatrixXd& M) {
    std::cout << "\n" << name << " (" << M.rows() << "x" << M.cols() << ") =\n"
              << M.format(FMT) << "\n";
}

struct SimResult {
    double max_tilt = 0, max_rate = 0;
    Eigen::Vector3d pos_end, vel_end;
    double yaw_end = 0;
};

// Simule `dur` secondes ; stick(t) donne la référence ; le modèle réel peut avoir une autre masse
static SimResult simulate(LqrController& ctrl, const DroneParams& real, FullState s, double dur,
                          const std::function<Reference(double, const FullState&)>& stick,
                          FILE* log = nullptr) {
    const double dt = 1.0 / 60.0;
    const int sub = 10;
    Mixer mixer(real);
    SimResult r;
    Command cmd;
    for (double t = 0; t < dur; t += dt) {
        Measurement m;
        m.v_world = s.segment<3>(3);
        m.phi = s(6); m.theta = s(7); m.psi = s(8);
        m.p = s(9); m.q = s(10); m.r = s(11);
        cmd = ctrl.compute(m, stick(t, s), dt);
        // Ce que les rotors produisent vraiment (après saturation du mixer)
        std::array<double, 4> F;
        for (int i = 0; i < 4; ++i) F[i] = real.kf * cmd.omega[i] * cmd.omega[i];
        const Eigen::Vector4d wr = mixer.wrench(F);
        const Eigen::Vector3d tau(wr(1), wr(2), wr(3));
        const double h = dt / sub;
        for (int k = 0; k < sub; ++k) {  // RK4
            const FullState k1 = nonlinear_derivative(real, s, wr(0), tau);
            const FullState k2 = nonlinear_derivative(real, s + 0.5 * h * k1, wr(0), tau);
            const FullState k3 = nonlinear_derivative(real, s + 0.5 * h * k2, wr(0), tau);
            const FullState k4 = nonlinear_derivative(real, s + h * k3, wr(0), tau);
            s += h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);
        }
        r.max_tilt = std::max({r.max_tilt, std::abs(s(6)), std::abs(s(7))});
        r.max_rate = std::max(r.max_rate, s.segment<3>(9).norm());
        if (log) std::fprintf(log, "%.3f %.3f %.3f %.3f %.3f %.3f\n", t, s(0), s(2), s(3), s(7), cmd.thrust);
    }
    r.pos_end = s.segment<3>(0);
    r.vel_end = s.segment<3>(3);
    r.yaw_end = s(8);
    return r;
}

int main() {
    DroneParams p;
    BrysonLimits b;
    LqrController ctrl;
    ctrl.configure(p, b, 1.0 / 60.0);
    const auto& res = ctrl.result();

    std::cout << "=== Modèle linéarisé au stationnaire : x' = A x + B u, y = C x + D u ===\n"
              << "x = [v_av v_g v_z phi theta psi p q r xi] ; u = [dT tau_x tau_y tau_z]\n";
    print("A", ctrl.model().A);
    print("B", ctrl.model().B);
    print("C", ctrl.model().C);
    print("D", ctrl.model().D);
    print("Ad (dt = 1/60 s)", ctrl.discrete().Ad);
    print("Bd", ctrl.discrete().Bd);
    print("Q (Bryson)", ctrl.Q_matrix());
    print("R (Bryson)", ctrl.R_matrix());
    print("K", res.K);
    std::printf("\nRiccati : %s en %d itérations\n", res.converged ? "convergé" : "NON convergé",
                res.iterations);
    std::printf("Pôles en boucle fermée (|lambda|, discret) :");
    for (const auto& l : res.closed_loop_poles) std::printf(" %.4f", std::abs(l));
    std::printf("\n|lambda| max = %.5f -> %s\n", res.max_pole_modulus,
                res.max_pole_modulus < 1.0 ? "STABLE" : "INSTABLE");

    auto hover = [](double, const FullState&) { return Reference{}; };

    std::printf("\n=== Simulation non linéaire (RK4 600 Hz, LQR 60 Hz, mixer saturé) ===\n");
    {   // 1. Perturbation
        ctrl.reset();
        FullState s = FullState::Zero();
        s(2) = 2.0; s(3) = 0.5; s(6) = 5.0 * M_PI / 180; s(9) = 0.5;
        const auto r = simulate(ctrl, p, s, 6.0, hover);
        std::printf("1. Perturbation (roll 5°, vx 0,5 m/s, p 0,5 rad/s) -> après 6 s : |v| = %.4f m/s, "
                    "dérive x = %.3f m, inclinaison max = %.1f°\n",
                    r.vel_end.norm(), r.pos_end.x(), r.max_tilt * 180 / M_PI);
    }
    {   // 2. Avant 1,2 s puis relâché
        ctrl.reset();
        FullState s = FullState::Zero(); s(2) = 2.0;
        double x_rel = 0, v_rel = 0;
        auto stick = [&](double t, const FullState& st) {
            Reference ref;
            if (t < 1.2) ref.v_av = 2.0;
            else if (x_rel == 0) { x_rel = st(0); v_rel = st(3); }
            return ref;
        };
        const auto r = simulate(ctrl, p, s, 6.0, stick);
        std::printf("2. Avant 1,2 s (2 m/s) puis relâché -> vitesse au relâché %.2f m/s, "
                    "distance d'arrêt %.2f m, vitesse finale %.4f m/s, inclinaison max %.1f°\n",
                    v_rel, r.pos_end.x() - x_rel, r.vel_end.norm(), r.max_tilt * 180 / M_PI);
    }
    {   // 3. Montée 1,5 s puis relâché
        ctrl.reset();
        FullState s = FullState::Zero(); s(2) = 2.0;
        double z_rel = 0;
        auto stick = [&](double t, const FullState& st) {
            Reference ref;
            if (t < 1.5) { ref.v_z = 1.5; ref.freeze_integral = true; }
            else if (z_rel == 0) z_rel = st(2);
            return ref;
        };
        const auto r = simulate(ctrl, p, s, 6.0, stick);
        std::printf("3. Montée 1,5 s puis relâché -> dépassement %.2f m, vz finale %.4f m/s\n",
                    r.pos_end.z() - z_rel, r.vel_end.z());
    }
    {   // 4. Yaw 2 s à 1 rad/s puis tenue du cap
        ctrl.reset();
        FullState s = FullState::Zero(); s(2) = 2.0;
        auto stick = [&](double t, const FullState& st) {
            Reference ref;
            ref.psi = t < 2.0 ? st(8) : 2.0;
            ref.r = t < 2.0 ? 1.0 : 0.0;
            return ref;
        };
        const auto r = simulate(ctrl, p, s, 5.0, stick);
        std::printf("4. Yaw 2 s à 1 rad/s -> cap final %.3f rad (consigne 2,0)\n", r.yaw_end);
    }
    {   // 5. Erreur de masse : le contrôleur croit 1,50 kg, le drone pèse 1,62 kg
        LqrController wrong;
        DroneParams pw = p; pw.mass = 1.50;
        wrong.configure(pw, b, 1.0 / 60.0);
        FullState s = FullState::Zero(); s(2) = 2.0;
        const auto r = simulate(wrong, p, s, 10.0, hover);
        std::printf("5. Masse sous-estimée de 7 %% -> après 10 s : z = %.3f m (départ 2,0), "
                    "vz = %.4f m/s, xi = %.3f\n", r.pos_end.z(), r.vel_end.z(), wrong.xi());
    }
    return res.max_pole_modulus < 1.0 ? 0 : 1;
}
