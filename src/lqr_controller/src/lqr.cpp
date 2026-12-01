#include "lqr_controller/lqr.hpp"

#include <Eigen/Eigenvalues>
#include <cmath>

namespace lqr {

MatQ bryson_Q(const BrysonLimits& b) {
    StateVec d;
    d << b.v_h, b.v_h, b.v_z, b.angle, b.angle, b.yaw, b.rate_rp, b.rate_rp, b.rate_yaw, b.xi;
    MatQ Q = MatQ::Zero();
    for (int i = 0; i < NX; ++i) Q(i, i) = 1.0 / (d(i) * d(i));
    return Q;
}

MatR bryson_R(const BrysonLimits& b) {
    InputVec d;
    d << b.thrust, b.tau_rp, b.tau_rp, b.tau_yaw;
    MatR R = MatR::Zero();
    for (int i = 0; i < NU; ++i) R(i, i) = 1.0 / (d(i) * d(i));
    return R;
}

LqrResult solve_dlqr(const DiscreteModel& d, const MatQ& Q, const MatR& R, int max_iter,
                     double tol) {
    const MatA& A = d.Ad;
    const MatB& B = d.Bd;
    LqrResult res;
    MatA P = Q;
    // Itération de Riccati (programmation dynamique à horizon croissant) jusqu'au point fixe
    for (int it = 1; it <= max_iter; ++it) {
        const MatR S = R + B.transpose() * P * B;
        const MatK K = S.ldlt().solve(B.transpose() * P * A);
        MatA Pn = Q + A.transpose() * P * (A - B * K);
        Pn = 0.5 * (Pn + Pn.transpose());  // garde P symétrique malgré les arrondis
        const double delta = (Pn - P).cwiseAbs().maxCoeff();
        P = Pn;
        res.iterations = it;
        if (delta <= tol * std::max(1.0, P.cwiseAbs().maxCoeff())) {
            res.converged = true;
            break;
        }
    }
    const MatR S = R + B.transpose() * P * B;
    res.K = S.ldlt().solve(B.transpose() * P * A);
    res.P = P;

    Eigen::EigenSolver<MatA> es(A - B * res.K);
    res.max_pole_modulus = 0.0;
    for (int i = 0; i < NX; ++i) {
        const auto l = es.eigenvalues()(i);
        res.closed_loop_poles.push_back(l);
        res.max_pole_modulus = std::max(res.max_pole_modulus, std::abs(l));
    }
    return res;
}

}  // namespace lqr
