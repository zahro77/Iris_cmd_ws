// Solveur de programmation quadratique (QP) par ADMM, version dense.
//
//   min_z  1/2 z^T H z + f^T z     sous   l <= G z <= u
//
// C'est l'algorithme d'OSQP (Stellato et al., 2020), écrit avec Eigen pour ne dépendre d'aucune
// bibliothèque externe. À chaque itération :
//   (H + sigma I + rho G^T G) x~ = sigma x - f + G^T (rho z - y)      (factorisé une fois : LLT)
//   z~ = G x~
//   x  = alpha x~ + (1 - alpha) x
//   z+ = proj_[l,u]( alpha z~ + (1 - alpha) z + y / rho )
//   y  = y + rho ( alpha z~ + (1 - alpha) z - z+ )
// Arrêt quand les résidus primal |G x - z| et dual |H x + f + G^T y| sont petits.
// Démarrage à chaud (warm start) : on repart de la solution du pas précédent.
#pragma once
#include <Eigen/Dense>

namespace mpc {

struct AdmmSettings {
    double rho = 1.0;        // pénalité du lagrangien augmenté
    double sigma = 1e-6;     // régularisation
    double alpha = 1.6;      // sur-relaxation
    double eps_abs = 1e-4;
    double eps_rel = 1e-4;
    int max_iter = 1000;
};

struct QpInfo {
    int iterations = 0;
    bool converged = false;
    double primal_residual = 0;
    double dual_residual = 0;
};

class AdmmQp {
public:
    // H (n x n) et G (m x n) fixes : la factorisation est faite ici, une seule fois.
    void setup(const Eigen::MatrixXd& H, const Eigen::MatrixXd& G, const AdmmSettings& s);
    // f, l, u changent à chaque pas. Renvoie la solution z (n).
    const Eigen::VectorXd& solve(const Eigen::VectorXd& f, const Eigen::VectorXd& l,
                                 const Eigen::VectorXd& u, QpInfo* info = nullptr);
    void reset_warm_start();
    bool ready() const { return n_ > 0; }

private:
    Eigen::MatrixXd H_, G_;
    Eigen::LLT<Eigen::MatrixXd> kkt_;
    AdmmSettings s_;
    Eigen::VectorXd x_, z_, y_;
    int n_ = 0, m_ = 0;
};

}  // namespace mpc
