// Gains Takagi-Sugeno calculés hors ligne par LMI (ts_design/lmi_design.py) et loi de commande floue.
//
// Grille d'angles (phi_i, theta_j), pas de 6 deg, de -60 à +60 deg : N x N modèles locaux.
// Fonctions d'appartenance triangulaires -> interpolation bilinéaire, au plus 4 modèles actifs :
//   h_ij(phi, theta) = mu_i(phi) mu_j(theta),  sum h = 1.
//
// Loi PDC (Lyapunov quadratique, X commun)   : u = - sum_k h_k K_k x,          K_k = F_k X^-1
// Loi non-PDC (Lyapunov non quadratique)       : u = - (sum h_k F_k)(sum h_k X_k)^-1 x
//   et fonction de Lyapunov V(x) = x^T (sum h_k X_k)^-1 x (publiée pour le diagnostic).
#pragma once
#include <Eigen/Dense>
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace ts {

struct Weight {
    int k;      // indice du modèle = i * N + j
    double h;   // poids d'appartenance
};

class TsGains {
public:
    bool load(const std::string& path, std::string* err = nullptr);
    bool loaded() const { return !F_.empty(); }

    // Poids des modèles actifs (<= 4) pour les angles mesurés
    std::vector<Weight> weights(double phi, double theta) const;
    // u = -gain(h) * x ; renvoie aussi V(x) si demandé
    Eigen::VectorXd control(const std::vector<Weight>& w, const Eigen::VectorXd& x, double* V = nullptr) const;
    // Force l'utilisation du seul modèle central (0 deg) : contrôleur linéaire unique, pour comparaison
    void set_single_model(bool on) { single_ = on; }

    int n() const { return n_; }
    int m() const { return m_; }
    int grid_size() const { return N_; }
    double step_rad() const { return step_; }
    double max_rad() const { return max_; }
    bool nonquadratic() const { return nonquad_; }
    const std::string& kind() const { return kind_; }

private:
    std::vector<std::pair<int, double>> tri(double a) const;

    std::string kind_;
    bool nonquad_ = false, single_ = false;
    int N_ = 0, n_ = 0, m_ = 0;
    double step_ = 0, max_ = 0;
    std::vector<Eigen::MatrixXd> F_, X_, K_;  // K_ = F X^-1 (PDC)
    std::vector<Eigen::MatrixXd> Xinv_;
};

}  // namespace ts
