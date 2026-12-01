#include "lqr_controller/drone_model.hpp"

#include <algorithm>
#include <cmath>
#include <unsupported/Eigen/MatrixFunctions>

namespace lqr {

ContinuousModel linearize_hover(const DroneParams& p) {
    ContinuousModel m;
    m.A.setZero();
    m.B.setZero();

    // Translation : la poussée inclinée donne une accélération horizontale g * angle
    m.A(VAV, THETA) = p.g;     // v_av' =  g theta   (nez bas -> avance)
    m.A(VG, PHI) = -p.g;       // v_g'  = -g phi     (roll positif -> va à droite)
    // Cinématique des angles (W = I au stationnaire)
    m.A(PHI, P) = 1.0;
    m.A(THETA, Q) = 1.0;
    m.A(PSI, R) = 1.0;
    // Intégrale de la vitesse verticale (action intégrale)
    m.A(XI, VZ) = 1.0;

    // Entrées
    m.B(VZ, DT) = 1.0 / p.mass;           // v_z' = dT / m
    m.B(P, TX) = 1.0 / p.inertia[0];      // p' = tau_x / Jx
    m.B(Q, TY) = 1.0 / p.inertia[1];      // q' = tau_y / Jy
    m.B(R, TZ) = 1.0 / p.inertia[2];      // r' = tau_z / Jz

    // Sorties : tous les états sont disponibles (IMU + estimateur), pas de transfert direct
    m.C.setIdentity();
    m.D.setZero();
    return m;
}

DiscreteModel discretize(const ContinuousModel& m, double dt) {
    // Bloqueur d'ordre zéro : exp([[A B];[0 0]] dt) = [[Ad Bd];[0 I]]
    Eigen::Matrix<double, NX + NU, NX + NU> M;
    M.setZero();
    M.topLeftCorner<NX, NX>() = m.A * dt;
    M.topRightCorner<NX, NU>() = m.B * dt;
    const Eigen::Matrix<double, NX + NU, NX + NU> E = M.exp();
    DiscreteModel d;
    d.Ad = E.topLeftCorner<NX, NX>();
    d.Bd = E.topRightCorner<NX, NU>();
    d.dt = dt;
    return d;
}

FullState nonlinear_derivative(const DroneParams& p, const FullState& s, double T,
                               const Eigen::Vector3d& tau) {
    const double phi = s(6), th = s(7), psi = s(8);
    const Eigen::Vector3d w(s(9), s(10), s(11));
    const Eigen::Matrix3d Rot = (Eigen::AngleAxisd(psi, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(th, Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(phi, Eigen::Vector3d::UnitX()))
                                    .toRotationMatrix();
    FullState ds;
    ds.segment<3>(0) = s.segment<3>(3);
    ds.segment<3>(3) = Rot * Eigen::Vector3d(0, 0, T) / p.mass - Eigen::Vector3d(0, 0, p.g);
    // Cinématique des angles d'Euler ZYX : eta' = W(phi, theta) w
    Eigen::Matrix3d W;
    W << 1, std::sin(phi) * std::tan(th), std::cos(phi) * std::tan(th),
         0, std::cos(phi), -std::sin(phi),
         0, std::sin(phi) / std::cos(th), std::cos(phi) / std::cos(th);
    ds.segment<3>(6) = W * w;
    // Équation d'Euler : J w' = tau - w x (J w)
    const Eigen::Vector3d J(p.inertia[0], p.inertia[1], p.inertia[2]);
    const Eigen::Vector3d Jw = J.cwiseProduct(w);
    ds.segment<3>(9) = (tau - w.cross(Jw)).cwiseQuotient(J);
    return ds;
}

Mixer::Mixer(const DroneParams& p) { set_params(p); }

void Mixer::set_params(const DroneParams& p) {
    p_ = p;
    const double c = p.km / p.kf;
    for (int i = 0; i < 4; ++i) {
        A_(0, i) = 1.0;               // T    = sum F_i
        A_(1, i) = p.ry[i];           // tau_x = sum  y_i F_i
        A_(2, i) = -p.rx[i];          // tau_y = sum -x_i F_i
        A_(3, i) = c * p.rot_dir[i];  // tau_z = sum c s_i F_i
    }
    A_inv_ = A_.inverse();
}

std::array<double, 4> Mixer::forces(double T, double tx, double ty, double tz) const {
    const double fmax = p_.kf * p_.max_omega * p_.max_omega;
    const Eigen::Vector4d base = A_inv_.col(0) * T;
    Eigen::Vector4d diff = A_inv_.col(1) * tx + A_inv_.col(2) * ty + A_inv_.col(3) * tz;

    // Couples trop grands pour tenir dans [0, fmax] : on les réduit
    const double span = diff.maxCoeff() - diff.minCoeff();
    if (span > fmax) diff *= fmax / span;

    // Puis on décale la poussée pour garder les couples (priorité à l'attitude)
    double shift = 0.0;
    for (int i = 0; i < 4; ++i) shift = std::min(shift, fmax - (base(i) + diff(i)));
    for (int i = 0; i < 4; ++i) shift = std::max(shift, -(base(i) + diff(i)));

    std::array<double, 4> F{};
    for (int i = 0; i < 4; ++i) F[i] = std::clamp(base(i) + diff(i) + shift, 0.0, fmax);
    return F;
}

std::array<double, 4> Mixer::omegas(double T, double tx, double ty, double tz) const {
    const auto F = forces(T, tx, ty, tz);
    std::array<double, 4> w{};
    for (int i = 0; i < 4; ++i) w[i] = std::sqrt(F[i] / p_.kf);
    return w;
}

Eigen::Vector4d Mixer::wrench(const std::array<double, 4>& F) const {
    return A_ * Eigen::Vector4d(F[0], F[1], F[2], F[3]);
}

}  // namespace lqr
