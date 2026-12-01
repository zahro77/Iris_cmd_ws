"""Figures du rapport technique : schémas bloc (matplotlib) et graphiques.

Chaque fonction écrit un PNG haute résolution et renvoie son chemin.
"""
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch  # noqa: E402

plt.rcParams['mathtext.fontset'] = 'cm'
plt.rcParams['font.family'] = 'DejaVu Sans'

INK = '#1f2933'
EDGE = '#52606d'
SIM = '#e4e7eb'      # fond des blocs "simulation"
CTRL = '#ffffff'     # blocs du contrôleur
ACC = '#d9e8fb'      # bloc mis en avant
EST = '#e6f4ea'      # blocs d'estimation
DPI = 220


# ----------------------------------------------------------------------------------------------
# Primitives de dessin
# ----------------------------------------------------------------------------------------------
def _fig(w, h):
    fig = plt.figure(figsize=(w, h))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w * 10)
    ax.set_ylim(0, h * 10)
    ax.axis('off')
    return fig, ax


def box(ax, x, y, w, h, title, lines=(), fill=CTRL, title_size=10.5, line_size=9.2, bold=True):
    """Bloc centré en (x, y), largeur w, hauteur h."""
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h,
                                boxstyle='round,pad=0.02,rounding_size=1.2',
                                fc=fill, ec=EDGE, lw=1.2))
    n = len(lines)
    total = 1 + n
    step = 3.3
    y0 = y + (total - 1) * step / 2
    ax.text(x, y0, title, ha='center', va='center', fontsize=title_size, color=INK,
            fontweight='bold' if bold else 'normal')
    for i, ln in enumerate(lines):
        ax.text(x, y0 - (i + 1) * step, ln, ha='center', va='center', fontsize=line_size, color=INK)
    return (x, y, w, h)


def arrow(ax, p0, p1, label=None, lpos=0.5, loff=(0, 1.6), color=EDGE, size=9.2, ha='center'):
    ax.annotate('', xy=p1, xytext=p0,
                arrowprops=dict(arrowstyle='-|>', color=color, lw=1.3, shrinkA=0, shrinkB=0,
                                mutation_scale=12))
    if label:
        lx = p0[0] + (p1[0] - p0[0]) * lpos + loff[0]
        ly = p0[1] + (p1[1] - p0[1]) * lpos + loff[1]
        ax.text(lx, ly, label, ha=ha, va='center', fontsize=size, color=INK)


def poly(ax, pts, label=None, lidx=0, loff=(0, 1.6), size=9.2, ha='center'):
    """Ligne brisée terminée par une flèche."""
    for a, b in zip(pts[:-2], pts[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=EDGE, lw=1.3)
    arrow(ax, pts[-2], pts[-1])
    if label:
        a, b = pts[lidx], pts[lidx + 1]
        ax.text((a[0] + b[0]) / 2 + loff[0], (a[1] + b[1]) / 2 + loff[1], label,
                ha=ha, va='center', fontsize=size, color=INK)


def summer(ax, x, y, signs=('+', '-'), r=2.0):
    """Sommateur ; signs = (signe de l'entrée gauche, signe de l'entrée basse)."""
    ax.add_patch(Circle((x, y), r, fc='white', ec=EDGE, lw=1.3))
    ax.text(x, y, 'Σ', ha='center', va='center', fontsize=10, color=INK)
    ax.text(x - r - 0.9, y + 1.7, signs[0], ha='center', va='center', fontsize=10, color=INK)
    ax.text(x + 1.7, y - r - 1.0, signs[1], ha='center', va='center', fontsize=10, color=INK)


def legend_note(ax, x, y, text, size=8.6):
    ax.text(x, y, text, ha='left', va='center', fontsize=size, color='#52606d', style='italic')


def save(fig, out):
    fig.savefig(out, dpi=DPI, bbox_inches='tight', pad_inches=0.05)
    plt.close(fig)
    return out


# ----------------------------------------------------------------------------------------------
# Schémas bloc
# ----------------------------------------------------------------------------------------------
def fig_architecture(out):
    fig, ax = _fig(10.5, 3.6)
    box(ax, 13, 25, 20, 11, 'Télécommande', ['drone_teleop.py', 'fenêtre Tk, 50 Hz'])
    box(ax, 52, 25, 28, 14, 'Contrôleur (au choix)', ['pid_controller', 'lqr_controller',
                                                     'mpc_controller'], fill=ACC)
    box(ax, 92, 25, 22, 14, 'Isaac Sim', ['Action Graph', 'Script Node : forces kf·ω²',
                                          'capteur IMU'], fill=SIM)
    box(ax, 92, 5.5, 22, 8, 'Outils de test', ['seq_test, tune_test'])
    arrow(ax, (23, 27.5), (38, 27.5), '/cmd_vel  (sticks)')
    arrow(ax, (23, 22.5), (38, 22.5), '/drone/arm', loff=(0, -1.8))
    arrow(ax, (66, 28.5), (81, 28.5), '/quadrotor/rotors_cmd')
    arrow(ax, (81, 21.5), (66, 21.5), '/imu  (seule mesure)', loff=(0, -1.8))
    arrow(ax, (92, 18), (92, 9.5), '/odom', loff=(4.0, 0))
    poly(ax, [(52, 18), (52, 5.5), (81, 5.5)], '/drone/state', lidx=1, loff=(0, 1.6))
    legend_note(ax, 1, 3, "/odom (vérité terrain) ne revient jamais vers le contrôleur")
    return save(fig, out)


def fig_pid(out):
    fig, ax = _fig(10.8, 4.8)
    box(ax, 8, 37, 13, 10, 'Sticks', ['clavier'])
    box(ax, 27, 37, 19, 15, 'Boucle vitesse (P)', [r'$a=3\,(v_{ref}-v)$', r'$\theta_d=\arctan(a/g)$',
                                                   'limité à 26°'])
    box(ax, 50, 37, 17, 15, "Boucle d'angle (P)", [r'$p_d=7\,(\varphi_d-\varphi)$', 'max 6 rad/s'])
    box(ax, 73, 37, 20, 15, 'Vitesse angulaire (PID)', [r'$\alpha=PID(p_d-p)$', r'$\tau=J\,\alpha$'],
        fill=ACC)
    box(ax, 96, 37, 15, 15, 'Mixer', [r'$F=A_{mix}^{-1}(T,\tau)$', r'$\omega=\sqrt{F/k_f}$'])
    box(ax, 27, 14, 19, 13, 'Boucle verticale (PI)', [r'$a_z=5e+1{,}5\int e$',
                                                     r'$T=m(g+a_z)/\cos\varphi\cos\theta$'])
    box(ax, 96, 14, 15, 10, 'Drone', ['Isaac Sim'], fill=SIM)
    box(ax, 76, 14, 15, 10, 'IMU', [r'$q,\omega,f$'], fill=SIM)
    box(ax, 54, 14, 17, 10, 'Vitesse intégrée', ['estimateur'], fill=EST)
    arrow(ax, (14.5, 37), (17.5, 37), r'$v_{ref}$', loff=(0, 2.2))
    arrow(ax, (36.5, 37), (41.5, 37), r'$\varphi_d,\theta_d$', loff=(0, 2.4))
    arrow(ax, (58.5, 37), (63, 37), r'$p_d,q_d$', loff=(0, 2.4))
    arrow(ax, (83, 37), (88.5, 37), r'$\tau$', loff=(0, 2.2))
    arrow(ax, (96, 29.5), (96, 19))
    arrow(ax, (88.5, 14), (83.5, 14))
    arrow(ax, (68.5, 14), (62.5, 14))
    poly(ax, [(8, 32), (8, 14), (17.5, 14)], 'gaz', lidx=0, loff=(-2.6, 0))
    poly(ax, [(54, 19), (54, 23), (27, 23), (27, 29.5)], r'$v$', lidx=1, loff=(-6, 1.6))
    poly(ax, [(73, 19), (73, 25), (52, 25), (52, 29.5)], r'$\varphi,\theta,\psi$', lidx=1, loff=(0, 1.6))
    poly(ax, [(79, 19), (79, 29.5)], r'$p,q,r$', lidx=0, loff=(3.8, 0))
    poly(ax, [(27, 7.5), (27, 4.5), (106, 4.5), (106, 37), (103.5, 37)], r'poussée $T$', lidx=1,
         loff=(0, 1.6))
    legend_note(ax, 1, 1.2, "Cascade : vitesse → angle → vitesse angulaire → couple ; lacet : cap tenu par une boucle P + PID de vitesse de lacet")
    return save(fig, out)


def fig_lqr(out):
    fig, ax = _fig(10.8, 5.0)
    # chaîne directe
    box(ax, 9, 38, 15, 10, 'Sticks', ['clavier'])
    box(ax, 30, 38, 19, 12, 'Référence', [r'$x_{ref}$ : $v_{ref}$, $\psi_{ref}$, $r_{ref}$'])
    summer(ax, 47, 38)
    box(ax, 61, 38, 13, 10, r'$-K$', ['gain LQR 4×10'], fill=ACC, title_size=12)
    box(ax, 83, 38, 21, 14, 'Poussée + mixer',
        [r'$T=(mg+\delta T)/\cos\varphi\cos\theta$', r'$F=A_{mix}^{-1}(T,\tau)$',
         r'$\omega_i=\sqrt{F_i/k_f}$'])
    box(ax, 98.5, 14, 13, 12, 'Drone', ['Isaac Sim'], fill=SIM)
    arrow(ax, (16.5, 38), (20.5, 38))
    arrow(ax, (39.5, 38), (45, 38), r'$x_{ref}$', loff=(0, 2.2))
    arrow(ax, (49, 38), (54.5, 38), r'$e$', loff=(0, 2.2))
    arrow(ax, (67.5, 38), (72.5, 38), r'$u$', loff=(0, 2.2))
    poly(ax, [(93.5, 38), (98.5, 38), (98.5, 20)], r'$\omega_{0..3}$', lidx=1, loff=(4.5, 0))
    # retour
    box(ax, 78, 14, 17, 11, 'IMU', [r'$q$, $\omega$, $f$'], fill=SIM)
    box(ax, 52, 14, 23, 13, 'Estimation de vitesse',
        [r'$v_b \leftarrow R_{k-1}^T v + dt\,(f-R^Tg)$', r'$v = R\,v_b$'], fill=EST)
    box(ax, 25, 14, 23, 13, "Vecteur d'état x",
        [r'$v_{av}, v_g, v_z$ (repère du cap)', r'$\varphi,\theta,\psi$ ; $p,q,r$',
         r'$\xi=\int (v_z-v_{z,ref})\,dt$'])
    arrow(ax, (92, 14), (86.5, 14))
    arrow(ax, (69.5, 14), (63.5, 14), r'$v$', loff=(0, 2.0))
    arrow(ax, (40.5, 14), (36.5, 14))
    poly(ax, [(25, 20.5), (25, 27), (47, 27), (47, 36)], r'$x$', lidx=1, loff=(0, 1.8))
    poly(ax, [(78, 19.5), (78, 24), (32, 24), (32, 20.5)], r'$\varphi,\theta,\psi,p,q,r$',
         lidx=1, loff=(0, 1.6))
    legend_note(ax, 1, 3, "e = x − x_ref (cap ramené dans [−π, π], erreurs de vitesse écrêtées à ±1,5 m/s) ;"
                          " u = [δT, τx, τy, τz] = −K·e")
    return save(fig, out)


def fig_mpc(out):
    fig, ax = _fig(11.0, 6.2)
    box(ax, 12, 52, 13, 9, 'Sticks', ['clavier'])
    box(ax, 32, 52, 19, 10, 'Référence', [r'$v_{ref},\ \psi_{ref},\ r_{ref}$'])
    box(ax, 32, 33, 21, 14, "Cible d'équilibre",
        [r'$\theta_s=-\hat d_{av}/g$', r'$\varphi_s=\hat d_g/g$', r'$\delta T_s=-m\hat d_z$'])
    summer(ax, 53, 33)
    box(ax, 72, 33, 25, 18, 'MPC : QP condensé',
        [r'$\min\ \frac{1}{2}\tilde U^T H \tilde U+f^T\tilde U$', r'$l\leq G\tilde U\leq u$',
         'horizon 20 × 0,05 s', 'solveur ADMM'], fill=ACC)
    box(ax, 99, 33, 16, 13, 'Mixer', [r'$T=\frac{mg+\delta T}{\cos\varphi\cos\theta}$',
                                       r'$\omega_i=\sqrt{F_i/k_f}$'])
    box(ax, 99, 10, 15, 10, 'Drone', ['Isaac Sim'], fill=SIM)
    box(ax, 78, 10, 15, 10, 'IMU', [r'$q,\omega,f$'], fill=SIM)
    box(ax, 57, 10, 18, 11, 'Vitesse intégrée', ['(comme PID / LQR)'], fill=EST)
    box(ax, 30, 10, 21, 13, 'Filtre de Kalman', [r'état $\hat x$ (9)', r'perturbations $\hat d$ (3)'],
        fill=EST)
    box(ax, 53, 21, 20, 7, 'Compensation du retard', [r'$\hat x$ propagé 1 pas'], fill=EST,
        title_size=9.2, line_size=8.6)
    arrow(ax, (18.5, 52), (22.5, 52))
    arrow(ax, (32, 47), (32, 40), r'$x_{ref}$', loff=(3.6, 0))
    arrow(ax, (42.5, 33), (51, 33), r'$x_s,\ u_s$', loff=(0, 2.2))
    arrow(ax, (55, 33), (59.5, 33), r'$e_0$', loff=(0, 2.2))
    arrow(ax, (84.5, 33), (91, 33), r'$u_s+\tilde u_0$', loff=(0, 2.4))
    arrow(ax, (99, 26.5), (99, 15))
    arrow(ax, (91.5, 10), (85.5, 10))
    arrow(ax, (70.5, 10), (66, 10))
    arrow(ax, (48, 10), (40.5, 10), r'$y$', loff=(0, 2.0))
    arrow(ax, (30, 16.5), (30, 26), r'$\hat d$', loff=(-2.6, 0))
    poly(ax, [(37, 16.5), (37, 21), (43, 21)], r'$\hat x$', lidx=0, loff=(-2.2, 0))
    arrow(ax, (53, 24.5), (53, 31), r'$\hat x_{k+1|k}$', loff=(5.2, 0))
    poly(ax, [(104, 39.5), (104, 60), (3, 60), (3, 8), (19.5, 8)],
         r'$u$ appliquée (après saturation du mixer) : entrée du filtre au pas suivant', lidx=1,
         loff=(0, 1.6), size=8.6)
    legend_note(ax, 1, 2, "e0 = x̂ − x_s ;  ũ = u − u_s ;  seule la première commande ũ0 est appliquée (horizon glissant, 60 Hz)")
    return save(fig, out)


def fig_estimation(out):
    fig, ax = _fig(11.0, 5.6)
    box(ax, 9, 44, 15, 13, 'IMU', [r'quaternion $q$', r'gyro $\omega$', r'accél. $f$'], fill=SIM)
    box(ax, 32, 44, 22, 13, 'Intégration (repère body)',
        [r'$v_b=R_{k-1}^Tv_{k-1}+dt\,(f_k-R_k^Tg)$', r'$v_k=R_k\,v_b$'], fill=EST)
    box(ax, 57, 44, 19, 13, 'Repère du cap',
        [r'$v_{av}=\cos\psi\,v_x+\sin\psi\,v_y$', r'$v_g=-\sin\psi\,v_x+\cos\psi\,v_y$'])
    box(ax, 82, 44, 19, 13, 'Mesure y (9)', [r'$[v_{av},v_g,v_z,$', r'$\varphi,\theta,\psi,p,q,r]$'])
    arrow(ax, (16.5, 47), (21, 47), r'$f$', loff=(0, 1.8))
    arrow(ax, (43, 44), (47.5, 44), r'$v$', loff=(0, 1.8))
    arrow(ax, (66.5, 44), (72.5, 44))
    poly(ax, [(9, 37.5), (9, 33), (95, 33), (95, 44), (91.5, 44)],
         r'angles $\varphi,\theta,\psi$ (quaternion) et gyro $p,q,r$', lidx=1, loff=(-12, 1.6))
    # filtre de Kalman
    ax.add_patch(FancyBboxPatch((3, 2), 95, 26, boxstyle='round,pad=0.02,rounding_size=1.5',
                                fc='none', ec='#9aa5b1', lw=1.0, ls='--'))
    ax.text(52, 25.8, 'Filtre de Kalman stationnaire à état augmenté (60 Hz)', fontsize=9.5,
            color='#52606d', fontweight='bold')
    summer(ax, 82, 15, signs=('+', '-'))
    box(ax, 63, 15, 15, 8, 'Gain L', [r'$12\times 9$'], fill=ACC)
    summer(ax, 45, 15, signs=('+', '+'))
    box(ax, 27, 15, 21, 11, 'Prédiction',
        [r'$\hat x^-=A_a\hat x+B_a u$', r'$\hat d^-=\hat d$'])
    box(ax, 10, 15, 11, 8, r'$z^{-1}$', ['retard'], title_size=11)
    poly(ax, [(82, 37.5), (82, 17)], r'$y$', lidx=0, loff=(2.5, 0))
    arrow(ax, (80, 15), (70.5, 15), 'innovation', loff=(0, 2.0))
    arrow(ax, (55.5, 15), (47, 15))
    arrow(ax, (37.5, 15), (43, 15), r'$\hat x^-$', loff=(0, 2.0))
    poly(ax, [(27, 9.5), (27, 6), (82, 6), (82, 13)], r'$C_a\hat x^-$', lidx=1, loff=(0, 1.6))
    poly(ax, [(45, 17), (45, 22.5), (10, 22.5), (10, 19)], r'$\hat x^+=\hat x^-+L\,(y-C_a\hat x^-)$',
         lidx=1, loff=(0, 1.6))
    arrow(ax, (15.5, 15), (16.5, 15))
    ax.text(27, 23.8, '', fontsize=8)
    poly(ax, [(5, 7.5), (20, 7.5), (20, 9.5)], r'$u$ appliquée', lidx=0, loff=(0, -1.8), size=8.6)
    arrow(ax, (36, 22.5), (36, 30.5))
    ax.text(37.5, 29.2, r'$\hat x,\ \hat d$ vers la cible et le MPC', ha='left', va='center',
            fontsize=9.2, color=INK)
    return save(fig, out)


def fig_lqr_design(out):
    fig, ax = _fig(10.8, 2.8)
    box(ax, 10, 14, 17, 14, 'Modèle linéarisé', [r'$\dot x=Ax+Bu$', r'$y=Cx+Du$'])
    box(ax, 32, 14, 17, 14, 'Discrétisation', ['bloqueur ordre 0', r'$(A_d,B_d)=e^{M\,dt}$'])
    box(ax, 32, 22.5, 0.1, 0.1, '', [])
    box(ax, 54, 14, 19, 14, 'Riccati (DARE)', [r'$P\leftarrow Q+A_d^TP(A_d-B_dK)$', 'jusqu\'au point fixe'],
        fill=ACC)
    box(ax, 76, 14, 15, 14, 'Gain', [r'$K=(R+B_d^TPB_d)^{-1}$', r'$\times B_d^TPA_d$'])
    box(ax, 96, 14, 15, 14, 'Vérification', [r'$|\lambda(A_d-B_dK)|<1$', 'stable ?'])
    box(ax, 54, 2.5, 30, 4.5, r'Q, R : règle de Bryson   $Q_{ii}=1/x_{i,max}^2$,  $R_{jj}=1/u_{j,max}^2$',
        [], bold=False, title_size=9.2)
    arrow(ax, (18.5, 14), (23.5, 14))
    arrow(ax, (40.5, 14), (44.5, 14))
    arrow(ax, (63.5, 14), (68.5, 14), r'$P$', loff=(0, 2.0))
    arrow(ax, (83.5, 14), (88.5, 14), r'$K$', loff=(0, 2.0))
    arrow(ax, (54, 4.8), (54, 7))
    return save(fig, out)


def fig_admm(out):
    fig, ax = _fig(10.8, 3.9)
    box(ax, 12, 20, 20, 13, 'Une fois (réglages)', [r'$H,\ G$ construits', r'Cholesky de', r'$H+\sigma I+\rho G^TG$'])
    box(ax, 40, 29, 24, 9, '1. Système linéaire', [r'$\tilde x=(H+\sigma I+\rho G^TG)^{-1}(\sigma x-f+G^T(\rho z-y))$'],
        fill=ACC, line_size=8.6)
    box(ax, 72, 29, 22, 9, '2. Relaxation', [r'$x\leftarrow\alpha\tilde x+(1-\alpha)x$'])
    box(ax, 72, 11, 22, 9, '3. Projection', [r'$z\leftarrow\Pi_{[l,u]}(\alpha G\tilde x+(1-\alpha)z+y/\rho)$'],
        line_size=8.6)
    box(ax, 40, 11, 24, 9, '4. Multiplicateurs', [r'$y\leftarrow y+\rho(\alpha G\tilde x+(1-\alpha)z_{old}-z)$'],
        line_size=8.6)
    box(ax, 98, 20, 13, 13, 'Arrêt', ['résidus', r'$\|Gx-z\|$', r'$\|Hx+f+G^Ty\|$'])
    arrow(ax, (22, 24), (28, 27))
    arrow(ax, (52, 29), (61, 29))
    arrow(ax, (83, 29), (83, 20.5), loff=(0, 0))
    poly(ax, [(83, 29), (88, 29), (88, 24), (91.5, 24)], None)
    arrow(ax, (72, 24.5), (72, 15.5))
    arrow(ax, (61, 11), (52, 11))
    arrow(ax, (40, 15.5), (40, 24.5), 'itération suivante', loff=(-7.0, 0))
    legend_note(ax, 1, 2.2, "ρ = 1, σ = 1e-6, α = 1,6 ; démarrage à chaud sur la solution du pas précédent ; ≤ 1000 itérations")
    return save(fig, out)


# ----------------------------------------------------------------------------------------------
# Graphiques
# ----------------------------------------------------------------------------------------------
def _model_np(m=1.62, g=9.81, J=(0.029125, 0.029125, 0.055225)):
    A = np.zeros((10, 10))
    B = np.zeros((10, 4))
    A[0, 4] = g
    A[1, 3] = -g
    A[3, 6] = A[4, 7] = A[5, 8] = 1
    A[9, 2] = 1
    B[2, 0] = 1 / m
    B[6, 1] = 1 / J[0]
    B[7, 2] = 1 / J[1]
    B[8, 3] = 1 / J[2]
    return A, B


def _zoh(A, B, dt):
    from scipy.linalg import expm
    M = np.zeros((14, 14))
    M[:10, :10] = A * dt
    M[:10, 10:] = B * dt
    E = expm(M)
    return E[:10, :10], E[:10, 10:]


def _bryson(vh, vz, ang, yaw, rrp, ry, xi, th, trp, ty):
    Q = np.diag(1 / np.array([vh, vh, vz, ang, ang, yaw, rrp, rrp, ry, xi]) ** 2)
    R = np.diag(1 / np.array([th, trp, trp, ty]) ** 2)
    return Q, R


def fig_riccati(out):
    A, B = _model_np()
    Ad, Bd = _zoh(A, B, 1 / 60)
    Q, R = _bryson(0.25, 0.3, 0.25, 0.1, 1.5, 1.0, 0.3, 6.0, 0.8, 0.15)
    P = Q.copy()
    deltas = []
    for _ in range(700):
        K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        Pn = Q + Ad.T @ P @ (Ad - Bd @ K)
        Pn = 0.5 * (Pn + Pn.T)
        deltas.append(np.abs(Pn - P).max() / max(1, np.abs(Pn).max()))
        P = Pn
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    lam = np.linalg.eigvals(Ad - Bd @ K)
    lam_ol = np.linalg.eigvals(Ad)

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10.5, 3.6), gridspec_kw={'width_ratios': [1.4, 1]})
    a1.semilogy(np.arange(1, len(deltas) + 1), deltas, color='#2563eb', lw=1.6)
    a1.axhline(1e-10, color='#9aa5b1', ls='--', lw=1)
    it_conv = next((i + 1 for i, d in enumerate(deltas) if d < 1e-10), len(deltas))
    a1.axvline(it_conv, color='#e11d48', ls=':', lw=1.2)
    a1.text(it_conv + 8, 1e-3, f'convergé en {it_conv} itérations', color='#e11d48', fontsize=9)
    a1.set_xlabel('itération de Riccati')
    a1.set_ylabel(r'$\max|P_{k+1}-P_k|\ /\ \max|P|$')
    a1.set_title('Convergence de la Riccati discrète (LQR retenu)', fontsize=10)
    a1.grid(alpha=0.3)
    th = np.linspace(0, 2 * np.pi, 300)
    a2.plot(np.cos(th), np.sin(th), color='#9aa5b1', lw=1)
    a2.plot(lam_ol.real, lam_ol.imag, 'x', color='#9aa5b1', ms=9, mew=1.6, label='boucle ouverte (λ = 1)')
    a2.plot(lam.real, lam.imag, 'o', color='#2563eb', ms=6, label='boucle fermée')
    a2.set_xlim(0.6, 1.08)
    a2.set_ylim(-0.24, 0.24)
    a2.set_aspect('equal')
    a2.set_title(f'Pôles discrets  (|λ| max = {np.abs(lam).max():.3f})', fontsize=10)
    a2.legend(fontsize=8, loc='lower left')
    a2.grid(alpha=0.3)
    a2.set_xlabel('Re λ')
    a2.set_ylabel('Im λ')
    fig.tight_layout()
    fig.savefig(out, dpi=DPI)
    plt.close(fig)
    return out, it_conv, float(np.abs(lam).max())


def _tilt_series(path):
    rows = [r for r in csv.reader(open(path)) if r[0] == 'state']
    t = np.array([float(r[1]) for r in rows])
    roll = np.array([float(r[5]) for r in rows])
    pitch = np.array([float(r[6]) for r in rows])
    tilt = np.degrees(np.maximum(np.abs(roll), np.abs(pitch)))
    i = int(np.argmax(tilt))
    m = (t > t[i] - 1.5) & (t < t[i] + 4.5)
    return t[m] - t[i] + 1.5, tilt[m]


def fig_tilt_compare(out, lqr_csv, mpc_csv):
    fig, ax = plt.subplots(figsize=(10.5, 3.3))
    for path, name, col in ((lqr_csv, 'LQR (aucune limite)', '#e11d48'),
                            (mpc_csv, 'MPC (contrainte 26°)', '#2563eb')):
        if os.path.exists(path):
            t, tilt = _tilt_series(path)
            ax.plot(t, tilt, color=col, lw=1.6, label=f'{name} : max {tilt.max():.1f}°')
    ax.axhline(26, color='#52606d', ls='--', lw=1)
    ax.text(5.4, 27, 'limite 26°', fontsize=9, color='#52606d')
    ax.set_xlabel('temps (s), fenêtre centrée sur la manœuvre en diagonale')
    ax.set_ylabel('inclinaison max(|φ|, |θ|) (°)')
    ax.set_title("Isaac Sim : inclinaison mesurée par l'IMU pendant une diagonale à fond puis relâchée", fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=DPI)
    plt.close(fig)
    return out
