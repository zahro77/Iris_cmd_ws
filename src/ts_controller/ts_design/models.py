"""Modèles linéaires locaux du drone Iris pour la commande Takagi-Sugeno (TS).

Le modèle non linéaire de Newton-Euler (le même que lqr_controller/drone_model.cpp) est écrit sous forme
« à coefficients dépendant de l'état » (forme secteur / quasi-LPV) :  dx/dt = A(phi, theta) x + B(phi, theta) u,
puis évalué sur une grille d'angles (phi_i, theta_j), pas de 6 degrés, de -60 à +60 degrés.
Chaque point de grille donne un modèle linéaire local (A_ij, B_ij) ; le modèle TS est la somme pondérée
   dx/dt = sum_ij h_ij(phi, theta) (A_ij x + B_ij u)
avec des fonctions d'appartenance triangulaires (interpolation bilinéaire). Tous les modèles locaux partagent
l'équilibre x = 0 (pas de terme affine), condition nécessaire aux conditions LMI de stabilité.

Hypothèses de commande (identiques côté C++) :
  * poussée avec anticipation exacte : T = m g / (cos phi cos theta) + dT
  * couples avec compensation exacte du terme gyroscopique : tau = tau_TS + omega x (J omega)
Avec ces deux compensations, les seules non-linéarités restantes dépendent des angles (phi, theta) :
  v_av' = g tan(theta)                    = [g tan(theta)/theta] * theta
  v_g'  = -g tan(phi)/cos(theta)          = [-g tan(phi)/(phi cos(theta))] * phi
  v_z'  = dT cos(phi) cos(theta) / m
  [phi' theta' psi']^T = W(phi, theta) [p q r]^T     (cinématique ZYX)
  [p' q' r']^T = J^-1 tau_TS
(les couplages de dT sur v_av et v_g sont négligés : dT reste petit devant m g.)

Trois sous-systèmes sont construits (découplés par les compensations) :
  * 'normal'   : x = [v_av, v_g, phi, theta, psi, p, q, r]   u = [tau_x, tau_y, tau_z]   (mode normal)
  * 'acro'     : x = [phi, theta, psi, p, q, r]              u = [tau_x, tau_y, tau_z]   (mode acrobatique)
  * 'vertical' : x = [v_z, xi]                               u = [dT]
"""
import numpy as np
from scipy.linalg import expm

MASS, G = 1.62, 9.81
J = np.array([0.029125, 0.029125, 0.055225])
DT = 1.0 / 60.0
STEP_DEG = 6.0
MAX_DEG = 60.0
# Plage de la grille par sous-système : l'acro couvre +-60 deg (441 modèles) ; le mode normal, qui ne
# commande jamais plus de ~26 deg, couvre +-30 deg (121 modèles) -> LMI 4 fois plus petites (mémoire).
MAX_DEG_BY_KIND = {'acro': 60.0, 'normal': 30.0, 'vertical': 60.0}
GRID = np.radians(np.arange(-MAX_DEG, MAX_DEG + 1e-9, STEP_DEG))  # 21 points
N = len(GRID)


def grid(kind):
    mx = MAX_DEG_BY_KIND[kind]
    return np.radians(np.arange(-mx, mx + 1e-9, STEP_DEG))

STATES = {
    'normal': ['v_av', 'v_g', 'phi', 'theta', 'psi', 'p', 'q', 'r'],
    'acro': ['phi', 'theta', 'psi', 'p', 'q', 'r'],
    'vertical': ['v_z', 'xi'],
}
INPUTS = {'normal': ['tau_x', 'tau_y', 'tau_z'], 'acro': ['tau_x', 'tau_y', 'tau_z'], 'vertical': ['dT']}


def _sinc_tan(a):
    """tan(a)/a, prolongé par continuité en 0."""
    return 1.0 + a * a / 3.0 if abs(a) < 1e-6 else np.tan(a) / a


def kinematics(phi, theta):
    """W(phi, theta) : [phi' theta' psi']^T = W [p q r]^T (angles d'Euler ZYX)."""
    sp, cp, tt, ct = np.sin(phi), np.cos(phi), np.tan(theta), np.cos(theta)
    return np.array([[1.0, sp * tt, cp * tt],
                     [0.0, cp, -sp],
                     [0.0, sp / ct, cp / ct]])


def continuous_model(kind, phi, theta):
    """(A, B) continus du sous-système `kind` au point (phi, theta)."""
    W = kinematics(phi, theta)
    Jinv = np.diag(1.0 / J)
    if kind == 'acro':
        A = np.zeros((6, 6))
        B = np.zeros((6, 3))
        A[0:3, 3:6] = W
        B[3:6, :] = Jinv
        return A, B
    if kind == 'normal':
        A = np.zeros((8, 8))
        B = np.zeros((8, 3))
        A[0, 3] = G * _sinc_tan(theta)                    # v_av' = g tan(theta)
        A[1, 2] = -G * _sinc_tan(phi) / np.cos(theta)     # v_g'  = -g tan(phi) / cos(theta)
        A[2:5, 5:8] = W
        B[5:8, :] = Jinv
        return A, B
    if kind == 'vertical':
        A = np.array([[0.0, 0.0], [1.0, 0.0]])            # xi' = v_z
        B = np.array([[np.cos(phi) * np.cos(theta) / MASS], [0.0]])
        return A, B
    raise ValueError(kind)


def zoh(A, B, dt=DT):
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A * dt, B * dt
    E = expm(M)
    return E[:n, :n], E[:n, n:]


def local_models(kind, dt=DT):
    """Liste des modèles locaux discrets, indexés par (i, j) -> k = i * n + j, i sur phi, j sur theta."""
    models = []
    g = grid(kind)
    for i, phi in enumerate(g):
        for j, theta in enumerate(g):
            Ac, Bc = continuous_model(kind, phi, theta)
            Ad, Bd = zoh(Ac, Bc, dt)
            models.append({'i': i, 'j': j, 'phi': phi, 'theta': theta, 'Ac': Ac, 'Bc': Bc, 'A': Ad, 'B': Bd})
    return models


def tri_membership(a):
    """Fonctions d'appartenance triangulaires sur la grille : renvoie [(indice, poids), ...] (2 au plus)."""
    a = float(np.clip(a, GRID[0], GRID[-1]))
    s = (a - GRID[0]) / np.radians(STEP_DEG)
    i0 = int(min(np.floor(s), N - 2))
    w1 = s - i0
    return [(i0, 1.0 - w1), (i0 + 1, w1)]


def weights(phi, theta):
    """Poids h_k des (au plus) 4 modèles actifs : produit des appartenances (interpolation bilinéaire)."""
    out = []
    for i, wi in tri_membership(phi):
        for j, wj in tri_membership(theta):
            if wi * wj > 0:
                out.append((i * N + j, wi * wj))
    return out


def neighbour_pairs():
    """Paires (k, l) de modèles pouvant être actifs EN MÊME TEMPS (même cellule de la grille)."""
    pairs = set()
    for ci in range(N - 1):
        for cj in range(N - 1):
            cell = [(ci + a) * N + (cj + b) for a in (0, 1) for b in (0, 1)]
            for k in cell:
                for l in cell:
                    pairs.add((min(k, l), max(k, l)))
    return sorted(pairs)


# --------------------------------------------------------------------------------------------
# Vérifications
# --------------------------------------------------------------------------------------------
def nonlinear_rhs(kind, x, u, phi_theta_from_state=True):
    """Dynamique non linéaire (avec compensations) du sous-système, pour vérifier la forme secteur."""
    if kind == 'acro':
        phi, theta = x[0], x[1]
        W = kinematics(phi, theta)
        return np.concatenate([W @ x[3:6], u / J])
    if kind == 'normal':
        phi, theta = x[2], x[3]
        W = kinematics(phi, theta)
        return np.concatenate([[G * np.tan(theta), -G * np.tan(phi) / np.cos(theta)], W @ x[5:8], u / J])
    if kind == 'vertical':
        raise ValueError('vertical : dépend des angles, non des états')
    raise ValueError(kind)


def self_test():
    rng = np.random.default_rng(0)
    # 1. la forme secteur reproduit exactement le non linéaire au point de grille
    err = 0.0
    for kind in ('normal', 'acro'):
        for _ in range(200):
            i, j = rng.integers(0, N, 2)
            phi, theta = GRID[i], GRID[j]
            n = len(STATES[kind])
            x = rng.normal(size=n) * 0.5
            if kind == 'normal':
                x[2], x[3] = phi, theta
            else:
                x[0], x[1] = phi, theta
            u = rng.normal(size=3) * 0.3
            Ac, Bc = continuous_model(kind, phi, theta)
            err = max(err, np.abs(Ac @ x + Bc @ u - nonlinear_rhs(kind, x, u)).max())
    # 2. au point 0 deg, on retrouve le modèle du LQR (mêmes blocs)
    Ac0, Bc0 = continuous_model('normal', 0.0, 0.0)
    ok0 = np.isclose(Ac0[0, 3], G) and np.isclose(Ac0[1, 2], -G) and np.allclose(Ac0[2:5, 5:8], np.eye(3))
    # 3. appartenances : somme = 1, au plus 4 actives, modèle central dominant sur +-3 deg
    s_err = max(abs(sum(w for _, w in weights(a, b)) - 1)
                for a in np.radians(np.linspace(-65, 65, 53)) for b in np.radians(np.linspace(-65, 65, 41)))
    dom = all(max(weights(np.radians(d), 0.0), key=lambda kw: kw[1])[0] == (10 + round(d / 6)) * N + 10
              for d in np.linspace(-2.9, 2.9, 7))
    return err, ok0, s_err, dom


if __name__ == '__main__':
    err, ok0, s_err, dom = self_test()
    print(f'grille : {N} x {N} = {N * N} modèles locaux, de {-MAX_DEG:.0f} à {MAX_DEG:.0f} deg, pas {STEP_DEG:.0f} deg')
    print(f'forme secteur vs non linéaire aux points de grille : erreur max {err:.2e}')
    print(f'modèle à 0 deg identique au LQR : {ok0}')
    print(f'somme des appartenances = 1 : erreur max {s_err:.1e} ; modèle central dominant sur +-3 deg : {dom}')
    print(f'paires de modèles simultanément actifs : {len(neighbour_pairs())} (au lieu de {N * N * (N * N + 1) // 2})')
