#!/usr/bin/env python3
"""Synthèse des gains Takagi-Sugeno par LMI (CVXPY), hors ligne.

Modèle TS discret :  x+ = sum_k h_k (A_k x + B_k u)   (models.py, 441 modèles, grille 6 deg, +-60 deg)

1) Lyapunov QUADRATIQUE + loi PDC (Tanaka & Wang 2001), coût garanti :
     V(x) = x^T X^-1 x,  u = -sum_l h_l F_l X^-1 x  (K_l = F_l X^-1)
     Upsilon_kl = [[ X ,            (A_k X - B_k F_l)^T , X Q^1/2 , F_l^T R^1/2 ],
                   [ A_k X - B_k F_l , X                ,   0     ,   0         ],
                   [ Q^1/2 X ,          0                ,   I     ,   0         ],
                   [ R^1/2 F_l ,        0                ,   0     ,   I         ]]  > 0
     conditions : Upsilon_kk > 0 pour tout k ; Upsilon_kl + Upsilon_lk > 0 pour les paires (k, l)
     pouvant être actives ensemble (même cellule de la grille : appartenances locales).
     Alors V(x+) - V(x) <= -(x^T Q x + u^T R u) : stabilité et coût garanti J <= x0^T X^-1 x0.
     Objectif : min trace(M) avec [[M, I], [I, X]] >= 0  (borne du coût pour toute condition initiale).

2) Lyapunov NON QUADRATIQUE (fonction de Lyapunov floue, Guerra & Vermeiren 2004 ; Chadli), loi non-PDC :
     V(x) = x^T (sum_k h_k X_k)^-1 x,   u = -(sum_l h_l F_l)(sum_l h_l X_l)^-1 x
     Upsilon_kl^s = [[ X_l , (A_k X_l - B_k F_l)^T , X_l Q^1/2 , F_l^T R^1/2 ],
                     [ .   , X_s                   , 0         , 0           ], ... ] > 0
     pour (k, l) actifs ensemble et s parmi les modèles que les appartenances peuvent atteindre au pas suivant
     (à 60 Hz l'angle varie de moins de 6 deg par pas : cellule courante et cellules voisines).
     Contient le cas quadratique (X_k = X) : jamais plus conservatif.

Sorties : ../config/ts_gains_<kind>.txt (format lu par le C++) et un résumé.
usage : python3 lmi_design.py [normal|acro|vertical|all] [--nonquad] [--solver SCS|CLARABEL]
"""
import argparse
import os
import time

import numpy as np

import models as M

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.join(HERE, '..', 'config')

# Poids (règle de Bryson, cohérents avec le LQR / MPC) : écart ou effort max acceptable
BRYSON = {
    'normal': ([0.25, 0.25, 0.25, 0.25, 0.1, 1.5, 1.5, 1.0], [0.8, 0.8, 0.15]),
    'acro': ([0.15, 0.15, 0.1, 2.0, 2.0, 1.0], [0.8, 0.8, 0.15]),
    'vertical': ([0.3, 0.3], [6.0]),
}


def weights_qr(kind):
    xs, us = BRYSON[kind]
    return np.diag(1.0 / np.array(xs)), np.diag(1.0 / np.array(us))  # Q^1/2, R^1/2


def cell_models(ci, cj, n):
    return [(ci + a) * n + (cj + b) for a in (0, 1) for b in (0, 1)]


def reachable(ci, cj, n, radius=1):
    """Modèles des cellules à distance <= radius (appartenances possibles au pas suivant)."""
    out = set()
    for a in range(max(0, ci - radius), min(n - 1, ci + radius + 1)):
        for b in range(max(0, cj - radius), min(n - 1, cj + radius + 1)):
            out.update(cell_models(a, b, n))
    return sorted(out)


def design(kind, nonquad=False, solver='SCS', verbose=False):
    import cvxpy as cp

    mods_phys = M.local_models(kind)
    n, m = mods_phys[0]['B'].shape
    # Mise à l'échelle de Bryson : x = Dx xs, u = Du us  ->  Q = R = I dans les variables normalisées
    xs_max, us_max = BRYSON[kind]
    Dx, Du = np.diag(xs_max), np.diag(us_max)
    Dxi = np.linalg.inv(Dx)
    mods = [dict(md, A=Dxi @ md['A'] @ Dx, B=Dxi @ md['B'] @ Du) for md in mods_phys]
    # coût par unité de temps (Q dt, R dt) : même gain optimal, X d'ordre 1 (bon conditionnement)
    Qh, Rh = np.sqrt(M.DT) * np.eye(n), np.sqrt(M.DT) * np.eye(m)
    K = len(mods)
    NG = len(M.grid(kind))
    t0 = time.time()

    if nonquad:
        X = [cp.Variable((n, n), symmetric=True) for _ in range(K)]
    else:
        Xc = cp.Variable((n, n), symmetric=True)
        X = [Xc] * K
    F = [cp.Variable((m, n)) for _ in range(K)]
    Mv = cp.Variable((n, n), symmetric=True)
    eps = 1e-6
    margin = 1e-4

    def ups(k, l, s):
        """Bloc Upsilon_kl^s (s = modèle de Lyapunov au pas suivant ; quadratique : X_s = X)."""
        A, B = mods[k]['A'], mods[k]['B']
        Xl, Xs = X[l], X[s]
        G = A @ Xl - B @ F[l]
        Z = lambda r, c: np.zeros((r, c))  # noqa: E731
        return cp.bmat([
            [Xl, G.T, Xl @ Qh, F[l].T @ Rh],
            [G, Xs, Z(n, n), Z(n, m)],
            [Qh @ Xl, Z(n, n), np.eye(n), Z(n, m)],
            [Rh @ F[l], Z(m, n), Z(m, n), np.eye(m)],
        ])

    cons = []
    if nonquad:
        cons += [X[k] >> eps * np.eye(n) for k in range(K)]
    else:
        cons += [Xc >> eps * np.eye(n)]
    cons += [cp.bmat([[Mv, np.eye(n)], [np.eye(n), X[NG * (NG // 2) + NG // 2]]]) >> 0]

    count = 0
    seen = set()
    for ci in range(NG - 1):
        for cj in range(NG - 1):
            cell = cell_models(ci, cj, NG)
            nxt = reachable(ci, cj, NG) if nonquad else [None]
            for a, k in enumerate(cell):
                for l in cell[a:]:
                    for s in nxt:
                        key = (k, l, s)
                        if key in seen:
                            continue
                        seen.add(key)
                        sk = s if nonquad else k
                        if k == l:
                            U = ups(k, k, sk)
                        else:
                            U = ups(k, l, sk) + ups(l, k, sk)
                        U = 0.5 * (U + U.T)
                        # marge stricte : la preuve reste valable malgré la précision finie du solveur
                        cons.append(U >> margin * np.eye(U.shape[0]))
                        count += 1
    prob = cp.Problem(cp.Minimize(cp.trace(Mv)), cons)
    t_build = time.time() - t0
    opts = {}
    if solver == 'CLARABEL':
        # tolérances desserrées (défaut 1e-8, inatteignable sur ce problème) ; la validité est
        # contrôlée ensuite par la vérification indépendante des LMI (marge stricte)
        opts = dict(tol_gap_abs=1e-5, tol_gap_rel=1e-5, tol_feas=1e-7, tol_ktratio=1e-5, max_iter=300,
                    reduced_tol_gap_abs=1e-3, reduced_tol_gap_rel=1e-3, reduced_tol_feas=1e-5,
                    reduced_tol_ktratio=1e-3)
        if os.environ.get('TS_NO_CHORDAL'):
            opts['chordal_decomposition_enable'] = False   # moins de mémoire sur les gros problèmes
    prob.solve(solver=getattr(cp, solver), verbose=verbose, **opts)
    t_solve = time.time() - t0 - t_build

    res = {'kind': kind, 'nonquad': nonquad, 'status': prob.status, 'cost_bound': prob.value,
           'n_lmi': count, 't_build': t_build, 't_solve': t_solve, 'n': n, 'm': m, 'NG': NG,
           'max_deg': M.MAX_DEG_BY_KIND[kind]}
    # Vérification indépendante : plus petite valeur propre de chaque LMI avec les valeurs trouvées
    if prob.status in ('optimal', 'optimal_inaccurate'):
        mins = []
        for c in cons:
            v = c.args[0].value
            if v is not None:
                v = np.asarray(v, dtype=float)
                mins.append(np.linalg.eigvalsh(0.5 * (v + v.T)).min())
        res['lmi_min_eig'] = float(min(mins))
    if prob.status not in ('optimal', 'optimal_inaccurate'):
        return res, None
    # retour aux unités physiques : X = Dx Xs Dx, F = Du Fs Dx  (K = F X^-1 = Du Ks Dx^-1)
    Xv = [Dx @ np.array(x.value) @ Dx for x in X]
    Fv = [Du @ np.array(f.value) @ Dx for f in F]
    res['X'], res['F'] = Xv, Fv
    res['K'] = [Fv[k] @ np.linalg.inv(Xv[k]) for k in range(K)]
    return res, mods_phys


def check(res, mods):
    """Vérification a posteriori : rayon spectral de A_k - B_k K_l pour les paires co-actives."""
    K = res['K']
    NG = res['NG']
    worst = 0.0
    for ci in range(NG - 1):
        for cj in range(NG - 1):
            cell = cell_models(ci, cj, NG)
            for k in cell:
                for l in cell:
                    rho = max(abs(np.linalg.eigvals(mods[k]['A'] - mods[k]['B'] @ K[l])))
                    worst = max(worst, rho)
    return worst


def write_gains(res, path):
    """Format texte lu par ts_controller (C++)."""
    n, m = res['n'], res['m']
    with open(path, 'w') as f:
        f.write(f"# Gains Takagi-Sugeno ({res['kind']}), {'non quadratique (non-PDC)' if res['nonquad'] else 'quadratique (PDC)'}\n")
        f.write('# kind nonquad N step_deg max_deg n m\n')
        f.write(f"{res['kind']} {int(res['nonquad'])} {res['NG']} {M.STEP_DEG} {res['max_deg']} {n} {m}\n")
        f.write('# pour chaque modele k = i*N + j : i j, puis F (m x n), puis X (n x n), ligne par ligne\n')
        for k in range(res['NG'] ** 2):
            i, j = divmod(k, res['NG'])
            f.write(f'{i} {j}\n')
            for row in res['F'][k]:
                f.write(' '.join(f'{v:.10e}' for v in row) + '\n')
            for row in res['X'][k]:
                f.write(' '.join(f'{v:.10e}' for v in row) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('kind', nargs='?', default='all')
    ap.add_argument('--nonquad', action='store_true')
    ap.add_argument('--solver', default='SCS')
    ap.add_argument('--verbose', action='store_true')
    a = ap.parse_args()
    kinds = ['vertical', 'acro', 'normal'] if a.kind == 'all' else [a.kind]
    os.makedirs(OUT_DIR, exist_ok=True)
    for kind in kinds:
        res, mods = design(kind, a.nonquad, a.solver, a.verbose)
        print(f"[{kind}] {'non quadratique' if a.nonquad else 'quadratique'} : {res['status']}, "
              f"{res['n_lmi']} LMI, construction {res['t_build']:.1f} s, résolution {res['t_solve']:.1f} s, "
              f"borne de coût {res['cost_bound']}")
        if mods is None:
            continue
        print(f"   vérification : plus petite valeur propre sur toutes les LMI = {res['lmi_min_eig']:.2e}"
              f" ({'toutes définies positives' if res['lmi_min_eig'] > -1e-6 else 'VIOLATION'})")
        rho = check(res, mods)
        print(f"   rayon spectral max des paires co-actives |eig(A_k - B_k K_l)| = {rho:.4f}"
              f" ({'< 1, stable' if rho < 1 else '>= 1 !'})")
        k0 = res['NG'] * (res['NG'] // 2) + res['NG'] // 2
        np.set_printoptions(precision=3, suppress=True, linewidth=150)
        print(f"   K au point 0 deg :\n{res['K'][k0]}")
        suffix = '_nq' if a.nonquad else ''
        path = os.path.join(OUT_DIR, f'ts_gains_{kind}{suffix}.txt')
        write_gains(res, path)
        print(f'   écrit : {os.path.relpath(path)}')


if __name__ == '__main__':
    main()
