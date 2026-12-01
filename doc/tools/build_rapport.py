#!/usr/bin/env python3
"""Génère doc/rapport_technique_LQR_MPC.pdf : rapport technique des contrôleurs LQR et MPC.

usage :  python3 doc/tools/build_rapport.py
Dépendances : reportlab, matplotlib, numpy, scipy (aucun LaTeX nécessaire).
Toutes les valeurs numériques (matrices, gains, pôles) sont recalculées ici à partir du modèle,
avec les mêmes paramètres que le code C++ (lqr_params.yaml, mpc_params.yaml).
"""
import hashlib
import os
import sys
import tempfile

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from reportlab.lib import colors  # noqa: E402
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY  # noqa: E402
from reportlab.lib.pagesizes import A4  # noqa: E402
from reportlab.lib.styles import ParagraphStyle  # noqa: E402
from reportlab.lib.units import cm  # noqa: E402
from reportlab.pdfbase import pdfmetrics  # noqa: E402
from reportlab.pdfbase.ttfonts import TTFont  # noqa: E402
from reportlab.platypus import (Flowable, Image, KeepTogether, PageBreak, Paragraph,  # noqa: E402
                                SimpleDocTemplate, Spacer, Table, TableStyle)
from reportlab.platypus.tableofcontents import TableOfContents  # noqa: E402
from scipy.linalg import expm  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
import figures as F  # noqa: E402

OUT = os.path.join(ROOT, 'doc', 'rapport_technique_LQR_MPC.pdf')
TMP = tempfile.mkdtemp(prefix='rapport_')

# ================================================================================================
# Polices et styles
# ================================================================================================
FD = '/usr/share/fonts/truetype/dejavu/'
pdfmetrics.registerFont(TTFont('DV', FD + 'DejaVuSans.ttf'))
pdfmetrics.registerFont(TTFont('DV-B', FD + 'DejaVuSans-Bold.ttf'))
pdfmetrics.registerFont(TTFont('DV-I', FD + 'DejaVuSans-Oblique.ttf'))
pdfmetrics.registerFont(TTFont('DV-BI', FD + 'DejaVuSans-BoldOblique.ttf'))
pdfmetrics.registerFont(TTFont('DVM', FD + 'DejaVuSansMono.ttf'))
pdfmetrics.registerFontFamily('DV', normal='DV', bold='DV-B', italic='DV-I', boldItalic='DV-BI')

INK = colors.HexColor('#1f2933')
MUTED = colors.HexColor('#52606d')
ACCENT = colors.HexColor('#1d4ed8')
RULE = colors.HexColor('#cbd2d9')
TINT = colors.HexColor('#f3f5f7')

S = {
    'title': ParagraphStyle('title', fontName='DV-B', fontSize=22, leading=28, textColor=INK,
                            alignment=TA_CENTER, spaceAfter=10),
    'subtitle': ParagraphStyle('subtitle', fontName='DV', fontSize=12.5, leading=17, textColor=MUTED,
                               alignment=TA_CENTER),
    'h1': ParagraphStyle('h1', fontName='DV-B', fontSize=16, leading=21, textColor=ACCENT,
                         spaceBefore=6, spaceAfter=8),
    'h2': ParagraphStyle('h2', fontName='DV-B', fontSize=12.3, leading=16, textColor=INK,
                         spaceBefore=10, spaceAfter=5),
    'h3': ParagraphStyle('h3', fontName='DV-B', fontSize=10.5, leading=14, textColor=INK,
                         spaceBefore=6, spaceAfter=3),
    'body': ParagraphStyle('body', fontName='DV', fontSize=9.6, leading=13.6, textColor=INK,
                           alignment=TA_JUSTIFY, spaceAfter=5),
    'bullet': ParagraphStyle('bullet', fontName='DV', fontSize=9.6, leading=13.4, textColor=INK,
                             leftIndent=14, bulletIndent=4, spaceAfter=2),
    'caption': ParagraphStyle('caption', fontName='DV-I', fontSize=8.6, leading=11.5, textColor=MUTED,
                              alignment=TA_CENTER, spaceBefore=2, spaceAfter=10),
    'cell': ParagraphStyle('cell', fontName='DV', fontSize=8.5, leading=11, textColor=INK),
    'cellb': ParagraphStyle('cellb', fontName='DV-B', fontSize=8.5, leading=11, textColor=INK),
    'code': ParagraphStyle('code', fontName='DVM', fontSize=7.9, leading=10.4, textColor=INK),
    'toc1': ParagraphStyle('toc1', fontName='DV-B', fontSize=10.5, leading=16, leftIndent=0),
    'toc2': ParagraphStyle('toc2', fontName='DV', fontSize=9.5, leading=13, leftIndent=16),
    'note': ParagraphStyle('note', fontName='DV', fontSize=9.0, leading=12.5, textColor=INK,
                           backColor=colors.HexColor('#eef4ff'), borderPadding=(6, 8, 6, 8),
                           borderColor=colors.HexColor('#bfd3f5'), borderWidth=0.6,
                           spaceBefore=6, spaceAfter=10),
}
TEXT_W = A4[0] - 4 * cm

plt.rcParams['mathtext.fontset'] = 'cm'


# ================================================================================================
# Briques de mise en page
# ================================================================================================
def P(text, style='body'):
    return Paragraph(text, S[style])


def bullets(items):
    return [Paragraph(t, S['bullet'], bulletText='•') for t in items]


def eq(tex, size=13.0, max_w=None):
    """Équation rendue par le moteur mathématique de matplotlib (syntaxe LaTeX)."""
    key = hashlib.md5(f'{tex}|{size}'.encode()).hexdigest()
    path = os.path.join(TMP, f'eq_{key}.png')
    if not os.path.exists(path):
        fig = plt.figure(figsize=(0.01, 0.01))
        fig.text(0, 0, f'${tex}$', fontsize=size, color='#1f2933')
        fig.savefig(path, dpi=300, bbox_inches='tight', pad_inches=0.03, transparent=True)
        plt.close(fig)
    from PIL import Image as PILImage
    w, h = PILImage.open(path).size
    wpt, hpt = w / 300 * 72, h / 300 * 72
    limit = max_w or TEXT_W
    if wpt > limit:
        hpt *= limit / wpt
        wpt = limit
    img = Image(path, width=wpt, height=hpt)
    img.hAlign = 'CENTER'
    return KeepTogether([Spacer(1, 3), img, Spacer(1, 5)])


def fig(path, width=TEXT_W, caption=None):
    from PIL import Image as PILImage
    w, h = PILImage.open(path).size
    img = Image(path, width=width, height=width * h / w)
    img.hAlign = 'CENTER'
    items = [img]
    if caption:
        items.append(P(caption, 'caption'))
    return KeepTogether(items)


def table(rows, widths, header=True, font=8.5, zebra=True):
    data = []
    for i, r in enumerate(rows):
        st = S['cellb'] if (header and i == 0) else S['cell']
        data.append([c if isinstance(c, Flowable) else Paragraph(str(c), st) for c in r])
    t = Table(data, colWidths=widths, repeatRows=1 if header else 0)
    style = [('VALIGN', (0, 0), (-1, -1), 'MIDDLE'),
             ('LINEBELOW', (0, 0), (-1, 0), 0.8, MUTED),
             ('LINEBELOW', (0, -1), (-1, -1), 0.5, RULE),
             ('TOPPADDING', (0, 0), (-1, -1), 3), ('BOTTOMPADDING', (0, 0), (-1, -1), 3),
             ('LEFTPADDING', (0, 0), (-1, -1), 5), ('RIGHTPADDING', (0, 0), (-1, -1), 5)]
    if header:
        style.append(('BACKGROUND', (0, 0), (-1, 0), colors.HexColor('#e4e7eb')))
    if zebra:
        for i in range(2 if header else 1, len(data), 2):
            style.append(('BACKGROUND', (0, i), (-1, i), TINT))
    t.setStyle(TableStyle(style))
    return KeepTogether([t, Spacer(1, 8)])


def code(text):
    lines = text.strip('\n').split('\n')
    paras = [Paragraph(ln.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
                       .replace(' ', '&nbsp;') or '&nbsp;', S['code']) for ln in lines]
    t = Table([[paras]], colWidths=[TEXT_W])
    t.setStyle(TableStyle([('BACKGROUND', (0, 0), (-1, -1), TINT),
                           ('BOX', (0, 0), (-1, -1), 0.5, RULE),
                           ('LEFTPADDING', (0, 0), (-1, -1), 8), ('TOPPADDING', (0, 0), (-1, -1), 6),
                           ('BOTTOMPADDING', (0, 0), (-1, -1), 6)]))
    return KeepTogether([t, Spacer(1, 8)])


def fmt(v):
    if abs(v) < 1e-12:
        return '0'
    a = abs(v)
    if a >= 100:
        return f'{v:.1f}'
    if a >= 1:
        return f'{v:.3g}' if a < 10 else f'{v:.4g}'
    if a >= 1e-3:
        return f'{v:.4f}'.rstrip('0').rstrip('.')
    return f'{v:.2e}'


class Matrix(Flowable):
    """Matrice affichée avec crochets : « nom = [ ... ] »."""

    def __init__(self, name, M, colw=None, rowh=12.5, size=7.6, rowlabels=None, collabels=None):
        super().__init__()
        self.name, self.M = name, np.atleast_2d(M)
        self.size, self.rowh = size, rowh
        self.rowlabels, self.collabels = rowlabels, collabels
        n = self.M.shape[1]
        self.colw = colw or min(44, (TEXT_W - 90) / n)
        self.namew = pdfmetrics.stringWidth(name, 'DV-B', 10) + 14
        self.rlw = 34 if rowlabels else 0
        self.top = 12 if collabels else 0

    def wrap(self, aw, ah):
        self.width = self.namew + self.rlw + self.M.shape[1] * self.colw + 16
        self.height = self.M.shape[0] * self.rowh + 8 + self.top
        return self.width, self.height

    def draw(self):
        c = self.canv
        r, n = self.M.shape
        h = r * self.rowh + 4
        x0 = self.namew + self.rlw
        c.setFont('DV-B', 10)
        c.setFillColor(INK)
        c.drawString(0, h / 2 - 3, self.name)
        c.setStrokeColor(INK)
        c.setLineWidth(0.9)
        x1 = x0 + n * self.colw + 6
        for x, d in ((x0, 4), (x1, -4)):
            c.line(x, 0, x, h)
            c.line(x, 0, x + d, 0)
            c.line(x, h, x + d, h)
        c.setFont('DV', self.size)
        for i in range(r):
            y = h - (i + 0.5) * self.rowh - 2.5
            if self.rowlabels:
                c.setFillColor(MUTED)
                c.drawRightString(x0 - 4, y, self.rowlabels[i])
                c.setFillColor(INK)
            for j in range(n):
                v = self.M[i, j]
                c.setFillColor(INK if abs(v) > 1e-12 else colors.HexColor('#9aa5b1'))
                c.drawCentredString(x0 + 3 + (j + 0.5) * self.colw, y, fmt(v))
        if self.collabels:
            c.setFillColor(MUTED)
            c.setFont('DV', self.size - 0.3)
            for j, lab in enumerate(self.collabels):
                c.drawCentredString(x0 + 3 + (j + 0.5) * self.colw, h + 4, lab)


def mat(name, M, **kw):
    m = Matrix(name, M, **kw)
    m.hAlign = 'CENTER'
    return KeepTogether([Spacer(1, 3), m, Spacer(1, 8)])


# ================================================================================================
# Calculs numériques (identiques au code C++)
# ================================================================================================
MASS, G = 1.62, 9.81
J = (0.029125, 0.029125, 0.055225)
KF, KM = 8.54858e-6, 1e-6
XL = ['v_av', 'v_g', 'v_z', 'φ', 'θ', 'ψ', 'p', 'q', 'r', 'ξ']
UL = ['δT', 'τx', 'τy', 'τz']


def model():
    A = np.zeros((10, 10))
    B = np.zeros((10, 4))
    A[0, 4], A[1, 3] = G, -G
    A[3, 6] = A[4, 7] = A[5, 8] = 1
    A[9, 2] = 1
    B[2, 0], B[6, 1], B[7, 2], B[8, 3] = 1 / MASS, 1 / J[0], 1 / J[1], 1 / J[2]
    return A, B


def zoh(A, B, dt):
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A * dt, B * dt
    E = expm(M)
    return E[:n, :n], E[:n, n:]


def bryson(vh, vz=0.3, ang=0.25, yaw=0.1, rrp=1.5, ry=1.0, xi=0.3, th=6.0, trp=0.8, ty=0.15):
    Q = np.diag(1 / np.array([vh, vh, vz, ang, ang, yaw, rrp, rrp, ry, xi]) ** 2)
    R = np.diag(1 / np.array([th, trp, trp, ty]) ** 2)
    return Q, R


def dlqr(Ad, Bd, Q, R, tol=1e-10):
    P = Q.copy()
    for it in range(1, 200001):
        K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        Pn = Q + Ad.T @ P @ (Ad - Bd @ K)
        Pn = 0.5 * (Pn + Pn.T)
        d = np.abs(Pn - P).max()
        P = Pn
        if d <= tol * max(1, np.abs(P).max()):
            break
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K, P, it


def kalman_gain(dt=1 / 60):
    A, B = model()
    Ac = np.zeros((12, 12))
    Bc = np.zeros((12, 4))
    Ac[:9, :9] = A[:9, :9]
    Bc[:9] = B[:9]
    Ac[0, 9] = Ac[1, 10] = Ac[2, 11] = 1
    Aa, Ba = zoh(Ac, Bc, dt)
    C = np.zeros((9, 12))
    C[:, :9] = np.eye(9)
    q = np.array([0.01] * 3 + [1e-3] * 3 + [0.01] * 3 + [0.03] * 3)
    r = np.array([0.01] * 3 + [1e-3] * 3 + [0.01] * 3)
    Qk, Rk = np.diag(q ** 2), np.diag(r ** 2)
    P = Qk.copy()
    for it in range(1, 100001):
        S_ = C @ P @ C.T + Rk
        K = P @ C.T @ np.linalg.inv(S_)
        Pn = Aa @ (P - K @ C @ P) @ Aa.T + Qk
        Pn = 0.5 * (Pn + Pn.T)
        d = np.abs(Pn - P).max()
        P = Pn
        if d < 1e-14 + 1e-10 * np.abs(P).max():
            break
    L = P @ C.T @ np.linalg.inv(C @ P @ C.T + Rk)
    return Aa, Ba, L, it


A, B = model()
Ad60, Bd60 = zoh(A, B, 1 / 60)
Q_lqr, R_lqr = bryson(0.25, ang=0.25)
K_lqr, P_lqr, IT_lqr = dlqr(Ad60, Bd60, Q_lqr, R_lqr)
POLES_lqr = np.linalg.eigvals(Ad60 - Bd60 @ K_lqr)
Ad05, Bd05 = zoh(A, B, 0.05)
Q_mpc, R_mpc = bryson(0.15, ang=0.3)
K_mpc, P_mpc, IT_mpc = dlqr(Ad05, Bd05, Q_mpc, R_mpc)
Aa, Ba, L_kf, IT_kf = kalman_gain()
CTRB_RANK = np.linalg.matrix_rank(np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(10)]))


# ================================================================================================
# Figures
# ================================================================================================
def fp(name):
    return os.path.join(TMP, name + '.png')


F.fig_architecture(fp('arch'))
F.fig_lqr(fp('lqr'))
F.fig_mpc(fp('mpc'))
F.fig_estimation(fp('est'))
F.fig_lqr_design(fp('design'))
F.fig_admm(fp('admm'))
_, IT_PLOT, LAMMAX = F.fig_riccati(fp('riccati'))
F.fig_tilt_compare(fp('tilt'), os.path.join(ROOT, 'logs', 'lqr_v.csv'), os.path.join(ROOT, 'logs', 'mpc_v.csv'))
HAS_TILT = os.path.exists(os.path.join(ROOT, 'logs', 'lqr_v.csv'))


# ================================================================================================
# Document
# ================================================================================================
class Doc(SimpleDocTemplate):
    def afterFlowable(self, f):
        if isinstance(f, Paragraph):
            st = f.style.name
            if st in ('h1', 'h2'):
                lvl = 0 if st == 'h1' else 1
                key = f'k{id(f)}'
                self.canv.bookmarkPage(key)
                self.canv.addOutlineEntry(f.getPlainText(), key, level=lvl)
                self.notify('TOCEntry', (lvl, f.getPlainText(), self.page, key))


def on_page(c, d):
    if d.page == 1:
        return
    c.saveState()
    c.setFont('DV', 7.8)
    c.setFillColor(MUTED)
    c.drawString(2 * cm, A4[1] - 1.2 * cm, 'Drone Iris sous Isaac Sim — contrôleurs LQR et MPC, IMU seule')
    c.drawRightString(A4[0] - 2 * cm, A4[1] - 1.2 * cm, 'Rapport technique')
    c.setStrokeColor(RULE)
    c.line(2 * cm, A4[1] - 1.35 * cm, A4[0] - 2 * cm, A4[1] - 1.35 * cm)
    c.drawCentredString(A4[0] / 2, 1.1 * cm, str(d.page))
    c.restoreState()


story = []
H1 = lambda t: story.append(P(t, 'h1'))  # noqa: E731
H2 = lambda t: story.append(P(t, 'h2'))  # noqa: E731
H3 = lambda t: story.append(P(t, 'h3'))  # noqa: E731
T = lambda t: story.append(P(t))  # noqa: E731
E = lambda t, s=13.0: story.append(eq(t, s))  # noqa: E731
NOTE = lambda t: story.append(P(t, 'note'))  # noqa: E731

# ---------------------------------------------------------------- page de titre
story += [Spacer(1, 5 * cm),
          P('Commande d’un drone Iris sous Isaac Sim', 'title'),
          P('Contrôleurs LQR et MPC à partir de la seule IMU', 'title'),
          Spacer(1, 0.6 * cm),
          P('Modèle de Newton-Euler, linéarisation, représentation d’état, choix de Q et R, '
            'équation de Riccati, filtre de Kalman à perturbations, optimisation sous contraintes '
            'par ADMM, schémas bloc et validation', 'subtitle'),
          Spacer(1, 1.2 * cm),
          P('Paquets ROS 2 : <b>lqr_controller</b>, <b>mpc_controller</b> (dépôt iris_cmd_ws)', 'subtitle'),
          Spacer(1, 0.3 * cm),
          P('Ubuntu 22.04 · ROS 2 Humble · NVIDIA Isaac Sim 4.5 · C++17 / Eigen 3.4', 'subtitle'),
          PageBreak()]

toc = TableOfContents()
toc.levelStyles = [S['toc1'], S['toc2']]
story += [P('Sommaire', 'h1'), toc, PageBreak()]

# ---------------------------------------------------------------- 1. Introduction
H1('1. Objectif et architecture')
T('Le drone Iris (modèle 3D de Pegasus Simulator) est simulé dans Isaac Sim. Il est piloté au clavier '
  'comme avec une radiocommande : une touche enfoncée commande une vitesse, toutes les touches relâchées '
  'ramènent le drone à plat, à vitesse nulle, en vol stationnaire. <b>La seule mesure utilisée par la '
  'commande est l’IMU</b> (orientation, gyroscope, accéléromètre). L’odométrie d’Isaac (<i>/odom</i>) '
  'n’est utilisée que par les outils de test, comme vérité terrain.')
T('Trois contrôleurs interchangeables partagent la même interface ROS 2 : un PID en cascade '
  '(<i>pid_controller</i>), un <b>LQR</b> (<i>lqr_controller</i>) et un <b>MPC</b> (<i>mpc_controller</i>). '
  'Ce document détaille les deux derniers : le modèle physique commun, sa linéarisation, la représentation '
  'd’état, puis la synthèse et la validation de chaque contrôleur, ainsi que l’estimateur de Kalman du MPC.')
story.append(fig(fp('arch'), caption='Figure 1 — Architecture : télécommande, contrôleur, simulation. '
                                     'Le contrôleur ne reçoit que /imu et les sticks.'))
story.append(table([
    ['Topic', 'Type', 'Sens', 'Contenu'],
    ['/imu', 'sensor_msgs/Imu', 'Isaac → contrôleur', 'quaternion, vitesse angulaire, accélération (60 Hz)'],
    ['/cmd_vel', 'geometry_msgs/Twist', 'télécommande → contrôleur', 'sticks dans [−1, 1] : avant, gauche, gaz, lacet'],
    ['/drone/arm', 'std_msgs/Bool', 'télécommande → contrôleur', 'armer / désarmer'],
    ['/quadrotor/rotors_cmd', 'Float64MultiArray', 'contrôleur → Isaac', 'vitesses ω₀…ω₃ des rotors (rad/s)'],
    ['/drone/state', 'Float64MultiArray', 'contrôleur → outils', 'vitesse estimée, angles, poussée, en vol'],
    ['/mpc/diagnostics', 'Float64MultiArray', 'MPC → outils', 'temps QP, itérations, inclinaison prévue, perturbations'],
    ['/odom', 'nav_msgs/Odometry', 'Isaac → outils de test', 'vérité terrain, jamais utilisée par la commande'],
], [3.3 * cm, 3.3 * cm, 3.6 * cm, 6.8 * cm]))

# ---------------------------------------------------------------- 2. Modèle
story.append(PageBreak())
H1('2. Modèle physique : équations de Newton-Euler')
H2('2.1 Repères, conventions et paramètres')
T('Repère <b>FLU</b> (x vers l’avant, y vers la gauche, z vers le haut), identique à Isaac Sim et ROS. '
  'L’attitude est décrite par les angles d’Euler ZYX : roulis φ (φ &gt; 0 : côté gauche vers le haut), '
  'tangage θ (θ &gt; 0 : nez vers le bas, le drone avance), lacet ψ (ψ &gt; 0 : rotation anti-horaire vue '
  'du dessus). La matrice de rotation du repère drone vers le repère monde est :')
E(r'R(\varphi,\theta,\psi)=R_z(\psi)\,R_y(\theta)\,R_x(\varphi)')
story.append(table([
    ['Grandeur', 'Symbole', 'Valeur', 'Origine'],
    ['masse totale', 'm', '1,62 kg', 'mesurée : poussée médiane en vol stationnaire ÷ g'],
    ['gravité', 'g', '9,81 m/s²', 'Isaac Sim'],
    ['inertie', 'Jx, Jy, Jz', '0,029125 · 0,029125 · 0,055225 kg·m²', 'iris.usd'],
    ['coefficient de poussée', 'k_f', '8,54858·10⁻⁶ N/(rad/s)²', 'Pegasus Simulator'],
    ['coefficient de couple', 'k_m', '1·10⁻⁶ N·m/(rad/s)²', 'Pegasus Simulator'],
    ['vitesse max d’un rotor', 'ω_max', '1100 rad/s (F_max = 10,3 N)', 'paramètre max_omega'],
], [3.8 * cm, 2.0 * cm, 5.6 * cm, 5.6 * cm]))

H2('2.2 Forces et couples des rotors')
T('Chaque rotor i, situé en (x<sub>i</sub>, y<sub>i</sub>) dans le repère drone et tournant à ω<sub>i</sub>, '
  'produit une poussée le long de l’axe z du drone et un couple de réaction autour de z dont le signe '
  's<sub>i</sub> = ±1 dépend du sens de rotation de l’hélice :')
E(r'F_i=k_f\,\omega_i^2\qquad\qquad M_i=k_m\,\omega_i^2\,s_i')
T('La poussée totale T et les trois couples τ appliqués au drone sont (avec c = k<sub>m</sub>/k<sub>f</sub> = 0,117 m) :')
E(r'T=\sum_{i=0}^{3}F_i\qquad \tau_x=\sum_i y_i\,F_i\qquad \tau_y=-\sum_i x_i\,F_i\qquad \tau_z=\sum_i c\,s_i\,F_i')
story.append(table([
    ['Rotor', 'Position', 'x (m)', 'y (m)', 's (couple de réaction)'],
    ['rotor0', 'avant droit', '+0,138', '−0,207', '−1'],
    ['rotor1', 'arrière gauche', '−0,125', '+0,219', '−1'],
    ['rotor2', 'avant gauche', '+0,138', '+0,203', '+1'],
    ['rotor3', 'arrière droit', '−0,124', '−0,222', '+1'],
], [2.6 * cm, 3.4 * cm, 2.4 * cm, 2.4 * cm, 6.2 * cm]))
T('Dans Isaac Sim, le <i>Script Node</i> de l’Action Graph applique F<sub>i</sub> sur chaque corps '
  '<i>rotor{i}</i> et la somme des M<sub>i</sub> sur le corps du drone. Les couples de roulis et de tangage '
  'naissent physiquement du fait que les poussées s’appliquent en des points différents.')

H2('2.3 Translation : loi de Newton')
T('Dans le repère monde, le drone est soumis à son poids et à la poussée T portée par son axe z :')
E(r'm\,\dot{\mathbf{v}}=R(\varphi,\theta,\psi)\left[\,0\;\;0\;\;T\,\right]^T-\left[\,0\;\;0\;\;mg\,\right]^T\qquad\qquad \dot{\mathbf{p}}=\mathbf{v}')
T('En développant la troisième colonne de R :')
E(r'\dot v_x=\dfrac{T}{m}(\cos\varphi\sin\theta\cos\psi+\sin\varphi\sin\psi)\qquad \dot v_y=\dfrac{T}{m}(\cos\varphi\sin\theta\sin\psi-\sin\varphi\cos\psi)\qquad \dot v_z=\dfrac{T}{m}\cos\varphi\cos\theta-g', 11.5)

H2('2.4 Rotation : équations d’Euler et cinématique des angles')
T('Dans le repère drone, avec ω = [p, q, r]<super>T</super> la vitesse angulaire mesurée par le gyroscope et '
  'J = diag(J<sub>x</sub>, J<sub>y</sub>, J<sub>z</sub>) :')
E(r'J\,\dot{\omega}+\omega\times J\omega=\tau')
T('Les dérivées des angles d’Euler ZYX s’obtiennent à partir de ω :')
E(r'\dot\varphi=p+(q\sin\varphi+r\cos\varphi)\tan\theta\qquad \dot\theta=q\cos\varphi-r\sin\varphi\qquad \dot\psi=\dfrac{q\sin\varphi+r\cos\varphi}{\cos\theta}')
T('Ces 12 équations (position, vitesse, angles, vitesses angulaires) forment le modèle non linéaire complet. '
  'Il est implémenté dans <i>nonlinear_derivative()</i> (lqr_controller/src/drone_model.cpp) et sert à la '
  'vérification hors ligne des deux contrôleurs (intégration RK4 à 600 Hz).')

# ---------------------------------------------------------------- 3. Linéarisation
story.append(PageBreak())
H1('3. Linéarisation et représentation d’état')
H2('3.1 Point d’équilibre et repère du cap')
T('On linéarise autour du <b>vol stationnaire</b> : φ = θ = 0, ω = 0, v = 0, T = m·g, et ψ <b>quelconque</b>. '
  'Pour que le modèle linéaire ne dépende pas du cap, les vitesses horizontales sont exprimées dans le '
  '<b>repère du cap</b> (avant / gauche), c’est-à-dire le repère monde tourné de ψ :')
E(r'v_{av}=\cos\psi\,v_x+\sin\psi\,v_y\qquad\qquad v_g=-\sin\psi\,v_x+\cos\psi\,v_y')
H2('3.2 Développement au premier ordre')
T('On pose T = m·g + δT et on ne garde que les termes du premier ordre en (φ, θ, p, q, r, δT, τ) : '
  'sin a ≈ a, cos a ≈ 1, produits d’écarts négligés. Le terme gyroscopique ω × Jω est d’ordre 2 et '
  'disparaît, la matrice de cinématique des angles devient l’identité. Exemple pour l’avant, dans le repère du cap :')
E(r'\dot v_{av}=\dfrac{mg+\delta T}{m}\,\cos\varphi\,\sin\theta\;\approx\;g\,\theta')
T('Le même calcul donne l’ensemble du modèle linéarisé :')
E(r'\dot v_{av}=g\,\theta\qquad \dot v_g=-g\,\varphi\qquad \dot v_z=\dfrac{\delta T}{m}\qquad \dot\varphi=p\qquad \dot\theta=q\qquad \dot\psi=r')
E(r'\dot p=\dfrac{\tau_x}{J_x}\qquad \dot q=\dfrac{\tau_y}{J_y}\qquad \dot r=\dfrac{\tau_z}{J_z}\qquad \dot\xi=v_z')
T('Le dernier état ξ est une <b>action intégrale</b> ajoutée sur la vitesse verticale. Dans la loi de commande, '
  'ξ intègre l’erreur v<sub>z</sub> − v<sub>z,ref</sub> : il compense une erreur de masse ou de k<sub>f</sub> '
  'qui, sinon, ferait monter ou descendre le drone lentement. Il est gelé pendant que le pilote appuie sur Z ou S.')

H2('3.3 Représentation d’état')
E(r'\dot x=A\,x+B\,u\qquad\qquad y=C\,x+D\,u\qquad\qquad u=-K\,x')
E(r'x=\left[\,v_{av}\;\;v_g\;\;v_z\;\;\varphi\;\;\theta\;\;\psi\;\;p\;\;q\;\;r\;\;\xi\,\right]^T\;\in\mathbb{R}^{10}\qquad u=\left[\,\delta T\;\;\tau_x\;\;\tau_y\;\;\tau_z\,\right]^T\in\mathbb{R}^{4}', 12)
story.append(mat('A =', A, colw=34, rowlabels=XL, collabels=XL))
story.append(mat('B =', B, colw=44, rowlabels=XL, collabels=UL))
T('Valeurs : g = 9,81 ; 1/m = 0,6173 ; 1/J<sub>x</sub> = 1/J<sub>y</sub> = 34,33 ; 1/J<sub>z</sub> = 18,11. '
  '<b>C = I<sub>10</sub>, D = 0</b> : tous les états sont disponibles à partir de l’IMU seule — φ, θ, ψ par '
  'l’orientation, p, q, r par le gyroscope, les vitesses par l’estimateur (section 4), ξ calculé par le '
  'contrôleur. Il n’y a aucun transfert direct de l’entrée vers la sortie.')
H2('3.4 Structure, commandabilité')
T('Le système se découple en quatre chaînes d’intégrateurs dont la dernière dérivée est commandée directement :')
story += bullets([
    'avant : v<sub>av</sub> ← θ ← q ← τ<sub>y</sub> (ordre 3) ;',
    'latéral : v<sub>g</sub> ← φ ← p ← τ<sub>x</sub> (ordre 3) ;',
    'vertical : ξ ← v<sub>z</sub> ← δT (ordre 2) ;',
    'lacet : ψ ← r ← τ<sub>z</sub> (ordre 2).'])
T(f'Chaque chaîne est commandable, donc (A, B) l’est : la matrice de commandabilité '
  f'[B, AB, …, A<super>9</super>B] est de rang {CTRB_RANK} = n. Le LQR et le MPC sont néanmoins calculés sur le '
  'système complet 10 × 4, ce qui permettrait de prendre en compte des couplages si le modèle en contenait.')
H2('3.5 Discrétisation exacte (bloqueur d’ordre zéro)')
T('La commande est calculée à chaque message IMU, donc à pas fixe. Avec u constante sur un pas Δt, la solution '
  'exacte de ẋ = Ax + Bu donne x<sub>k+1</sub> = A<sub>d</sub> x<sub>k</sub> + B<sub>d</sub> u<sub>k</sub>, '
  'calculée par une seule exponentielle de matrice (<i>discretize()</i>, Eigen MatrixFunctions) :')
E(r'\exp\!\left(\left[\begin{array}{cc}A & B\\ 0 & 0\end{array}\right]\Delta t\right)=\left[\begin{array}{cc}A_d & B_d\\ 0 & I\end{array}\right]\qquad A_d=e^{A\Delta t},\quad B_d=\int_0^{\Delta t}e^{A s}\,ds\,B'
  .replace(r'\left[\begin{array}{cc}A & B\\ 0 & 0\end{array}\right]', r'M').replace(r'\left[\begin{array}{cc}A_d & B_d\\ 0 & I\end{array}\right]', r'\left(A_d,\,B_d\right)'))
T('où M est la matrice bloc [[A, B], [0, 0]]. Pour Δt = 1/60 s (cadence de l’IMU, utilisée par le LQR) :')
story.append(mat('A_d =', Ad60, colw=36, rowlabels=XL, collabels=XL, size=7.0))
story.append(mat('B_d =', Bd60, colw=52, rowlabels=XL, collabels=UL, size=7.2))

# ---------------------------------------------------------------- 4. Estimation de vitesse
story.append(PageBreak())
H1('4. Mesures : ce que l’IMU fournit et l’estimation de vitesse')
T('L’IMU fournit directement φ, θ, ψ (quaternion), p, q, r (gyroscope) et l’accélération spécifique f '
  '(accéléromètre, gravité incluse). Les vitesses ne sont pas mesurées : elles sont <b>estimées par intégration '
  'de l’accéléromètre</b>, avec la même méthode pour le PID, le LQR et le MPC.')
H2('4.1 Accéléromètre réel')
T('Un accéléromètre mesure la force spécifique, c’est-à-dire l’accélération moins la gravité, dans son propre repère '
  '(au repos il lit +9,81 m/s² vers le haut) :')
E(r'f=R^T(a-g_{vec})\qquad\Rightarrow\qquad a=R\,f+g_{vec}\qquad v_k=v_{k-1}+a_k\,\Delta t,\qquad g_{vec}=\left[0\;\;0\;\;-g\right]^T')
H2('4.2 Particularité de l’IMU d’Isaac Sim')
T('L’IMU d’Isaac ne calcule pas f comme un capteur réel : elle dérive la vitesse <b>exprimée dans le repère du '
  'drone</b> d’un pas au suivant, puis ajoute la gravité. Il lui manque donc le terme de transport ω × v. '
  'Avec la formule classique, l’erreur verticale atteignait 12 m/s sur un vol de 52 s et le drone montait seul. '
  'Le contrôleur inverse exactement le calcul d’Isaac (paramètre <i>isaac_imu_fix</i>) :')
E(r'f_k=\dfrac{v^b_k-v^b_{k-1}}{\Delta t}+R_k^T\left[0\;\;0\;\;g\right]^T\qquad\Rightarrow\qquad v^b_k=R_{k-1}^T v_{k-1}+\Delta t\,(f_k-R_k^T\left[0\;\;0\;\;g\right]^T),\qquad v_k=R_k\,v^b_k', 11.5)
story.append(table([
    ['Méthode (rejouée sur un vol piloté de 52 s)', 'erreur finale v_x', 'v_y', 'v_z'],
    ['intégration classique (capteur réel)', '1,40 m/s', '0,31 m/s', '12,4 m/s'],
    ['correction approchée + ω × v', '0,13 m/s', '0,04 m/s', '0,10 m/s'],
    ['intégration dans le repère du drone (retenue)', '0,06 m/s', '0,02 m/s', '0,004 m/s'],
], [8.0 * cm, 3.0 * cm, 3.0 * cm, 3.0 * cm]))
T('La vitesse est ensuite bornée (±3,5 m/s horizontale, ±3 m/s verticale) pour qu’un choc non vu par l’IMU '
  'ne la fasse pas diverger, et remise à zéro tant que le drone est posé.')

# ---------------------------------------------------------------- 5. LQR
story.append(PageBreak())
H1('5. Contrôleur LQR')
H2('5.1 Principe')
T('Le régulateur linéaire quadratique (LQR) cherche le retour d’état u = −K x qui minimise un compromis entre '
  'l’écart de l’état à sa consigne et l’effort de commande, sur un horizon infini :')
E(r'J=\sum_{k=0}^{\infty}\left(x_k^T\,Q\,x_k+u_k^T\,R\,u_k\right)\qquad\mathrm{sous}\qquad x_{k+1}=A_d\,x_k+B_d\,u_k')
T('Q (10 × 10, symétrique positive) pénalise les écarts d’état, R (4 × 4, définie positive) pénalise les efforts. '
  'Un unique gain K remplace toute la cascade de PID : chaque entrée dépend de tous les états à la fois.')
H2('5.2 Solution : équation algébrique de Riccati discrète (DARE)')
T('La solution optimale est un retour d’état linéaire. Le coût optimal à partir de x vaut x<super>T</super>P x, '
  'où P est la solution symétrique positive de l’équation de Riccati discrète :')
E(r'P=Q+A_d^T P A_d-A_d^T P B_d\,(R+B_d^T P B_d)^{-1}B_d^T P A_d')
E(r'K=(R+B_d^T P B_d)^{-1}\,B_d^T P A_d')
H3('Résolution par itération (solve_dlqr, lqr_controller/src/lqr.cpp)')
T('La DARE est résolue par <b>programmation dynamique</b> : on part de P<sub>0</sub> = Q (coût d’un horizon '
  'de longueur nulle) et on ajoute un pas d’horizon à chaque itération, jusqu’au point fixe. Chaque itération '
  'est exactement l’optimisation d’un pas supplémentaire :')
story.append(code('''
P = Q
répéter jusqu'à 200 000 fois :
    S  = R + Bdᵀ P Bd                          # 4 x 4
    K  = S⁻¹ (Bdᵀ P Ad)                         # résolu par factorisation LDLᵀ, pas d'inversion
    Pn = Q + Adᵀ P (Ad - Bd K)                  # forme équivalente de la Riccati
    Pn = (Pn + Pnᵀ) / 2                         # symétrie conservée malgré les arrondis
    si max|Pn - P| <= 1e-10 · max(1, max|P|) :  arrêt (convergé)
    P = Pn
K = (R + Bdᵀ P Bd)⁻¹ Bdᵀ P Ad
vérification : valeurs propres de (Ad - Bd K), toutes de module < 1
'''))
T(f'Avec les réglages retenus, la Riccati converge en <b>{IT_lqr} itérations</b> (quelques millisecondes au '
  f'démarrage du nœud, et à chaque <i>ros2 param set</i>). La figure 3 montre la convergence et les pôles en '
  f'boucle fermée : tous sont strictement dans le cercle unité (|λ|<sub>max</sub> = {LAMMAX:.4f}), donc la '
  f'boucle fermée est <b>stable</b>. En boucle ouverte, tous les pôles valent 1 (intégrateurs purs).')
story.append(fig(fp('design'), caption='Figure 2 — Synthèse hors ligne du gain : modèle, discrétisation, '
                                       'Riccati, gain, vérification de stabilité.'))
story.append(fig(fp('riccati'), caption='Figure 3 — Convergence de l’itération de Riccati et pôles discrets en '
                                        'boucle fermée du LQR retenu (recalculés par ce script).'))

H2('5.3 Choix de Q et R : règle de Bryson')
T('Chaque poids est l’inverse du carré de l’écart (ou de l’effort) <b>maximal acceptable</b>. Cette règle '
  'normalise des grandeurs d’unités différentes (m/s, rad, N, N·m) et donne un sens physique à chaque réglage :')
E(r'Q_{ii}=\dfrac{1}{x_{i,max}^{2}}\qquad\qquad R_{jj}=\dfrac{1}{u_{j,max}^{2}}')
story.append(table([
    ['Grandeur', 'Écart / effort max', 'Poids', 'Paramètre', 'Justification'],
    ['v_av, v_g', '0,25 m/s', 'Q = 16', 'bryson.v_h', 'tenue de la vitesse = freinage'],
    ['v_z', '0,3 m/s', 'Q = 11,1', 'bryson.v_z', 'tenue d’altitude'],
    ['φ, θ', '0,25 rad', 'Q = 16', 'bryson.angle', 'inclinaison tolérée pour freiner'],
    ['ψ', '0,1 rad', 'Q = 100', 'bryson.yaw', 'cap tenu à ~6°'],
    ['p, q', '1,5 rad/s', 'Q = 0,44', 'bryson.rate_rp', 'amortissement du basculement'],
    ['r', '1 rad/s', 'Q = 1', 'bryson.rate_yaw', ''],
    ['ξ', '0,3 m', 'Q = 11,1', 'bryson.xi', 'erreur de masse rattrapée'],
    ['δT', '6 N', 'R = 0,028', 'bryson.thrust', '≈ 40 % du poids'],
    ['τx, τy', '0,8 N·m', 'R = 1,56', 'bryson.tau_rp', 'bien en dessous de la capacité (~3 N·m)'],
    ['τz', '0,15 N·m', 'R = 44,4', 'bryson.tau_yaw', 'le lacet a peu d’autorité'],
], [2.2 * cm, 2.9 * cm, 2.0 * cm, 2.9 * cm, 7.0 * cm]))
T('Point de départ : v<sub>h</sub> = 0,5 m/s et angle = 0,15 rad, drone stable mais mou. Les deux poids '
  'horizontaux ont ensuite été réglés dans Isaac (section 5.6). Gain obtenu :')
story.append(mat('K =', K_lqr, colw=40, rowlabels=UL, collabels=XL, size=7.6))
T('La structure de K reflète le découplage : la poussée ne dépend que de (v<sub>z</sub>, ξ), τ<sub>y</sub> '
  'de (v<sub>av</sub>, θ, q), τ<sub>x</sub> de (v<sub>g</sub>, φ, p), τ<sub>z</sub> de (ψ, r). '
  'Par exemple τ<sub>y</sub> = −2,5·v<sub>av</sub> − 6,5·θ − 0,74·q (écarts à la consigne) : un PD sur '
  'l’angle plus un terme de vitesse, calculés optimalement en une seule fois.')

story.append(PageBreak())
H2('5.4 Loi de commande complète')
story.append(fig(fp('lqr'), caption='Figure 4 — Schéma bloc du LQR. Retour d’état complet, l’état étant '
                                    'reconstruit à partir de la seule IMU.'))
T('À chaque message IMU (60 Hz), le nœud <i>lqr_controller_node</i> exécute :')
story += bullets([
    '<b>Référence</b> issue des sticks : v<sub>av,ref</sub> = 2·s<sub>av</sub>, v<sub>g,ref</sub> = 2·s<sub>g</sub> m/s, '
    'v<sub>z,ref</sub> = 1,5·s<sub>gaz</sub>, r<sub>ref</sub> = s<sub>lacet</sub> rad/s ; ψ<sub>ref</sub> suit ψ pendant '
    'Q/D puis est figé. Tout relâché : x<sub>ref</sub> = 0, vol stationnaire.',
    '<b>Erreur</b> e = x − x<sub>ref</sub>, cap ramené dans [−π, π], erreurs de vitesse écrêtées à ±1,5 m/s '
    '(limite l’inclinaison commandée lors des grands écarts).',
    '<b>Retour d’état</b> u = −K·e.',
    '<b>Compensation de l’inclinaison</b> (non linéaire, hors LQR) : T = (m·g + δT) / max(0,5 ; cos φ·cos θ), '
    'pour que la composante verticale de la poussée reste celle demandée.',
    '<b>Mixer</b> : forces des rotors F = A<sub>mix</sub><super>−1</super>·[T, τ<sub>x</sub>, τ<sub>y</sub>, τ<sub>z</sub>]<super>T</super>, '
    'saturées en préservant les couples (priorité à l’attitude), puis ω<sub>i</sub> = √(F<sub>i</sub>/k<sub>f</sub>).'])
E(r'\left[T\;\;\tau_x\;\;\tau_y\;\;\tau_z\right]^T=A_{mix}\,F,\qquad A_{mix}=\left[\,\mathbf{1}^T;\;\;y_i;\;\;-x_i;\;\;c\,s_i\,\right]\qquad\Rightarrow\qquad F=A_{mix}^{-1}\left[T\;\;\tau\right]^T')

H2('5.5 Organisation du code')
story.append(table([
    ['Fichier (lqr_controller/)', 'Rôle', 'Fonctions principales'],
    ['include/…/drone_model.hpp, src/drone_model.cpp', 'paramètres, modèle linéarisé, discrétisation, '
     'dynamique non linéaire, mixer', 'linearize_hover(), discretize(), nonlinear_derivative(), Mixer'],
    ['include/…/lqr.hpp, src/lqr.cpp', 'règle de Bryson, Riccati, gain, pôles', 'bryson_Q(), bryson_R(), solve_dlqr()'],
    ['include/…/lqr_controller.hpp, src/lqr_controller.cpp', 'loi de commande u = −K e, intégrale ξ, '
     'compensation, mixer', 'LqrController::configure(), compute(), compute_ground()'],
    ['src/lqr_controller_node.cpp', 'nœud ROS 2 : IMU, estimation de vitesse, sticks, armement', 'imu_callback()'],
    ['src/lqr_check.cpp', 'vérification hors ligne : matrices, pôles, simulation non linéaire', 'main()'],
    ['config/lqr_params.yaml', 'masse, poids de Bryson, pilotage', '—'],
], [5.4 * cm, 6.2 * cm, 5.4 * cm]))

H2('5.6 Validation')
H3('Hors ligne : lqr_check (modèle non linéaire complet, RK4 600 Hz)')
story.append(table([
    ['Scénario', 'Résultat'],
    ['Perturbation : roulis 5°, v_x 0,5 m/s', 'retour à vitesse nulle, inclinaison max 8,9°'],
    ['Avant à 2 m/s pendant 1,2 s puis relâché', 'arrêt en 0,56 m, inclinaison max 31°'],
    ['Montée 1,5 s puis relâché', 'dépassement inférieur à 1 cm'],
    ['Lacet 2 s à 1 rad/s', 'cap final 2,000 rad'],
    ['Masse sous-estimée de 7 % (1,50 au lieu de 1,62 kg)', '6,6 cm d’affaissement puis tenue grâce à ξ'],
], [8.5 * cm, 8.5 * cm]))
H3('Dans Isaac Sim : banc tune_test.py (vérité terrain /odom)')
T('Le banc envoie des créneaux de stick de 1,2 s (avant, arrière, gauche, droite), relâche, attend 4 s et mesure la '
  'distance d’arrêt, l’inclinaison maximale, le rebond et l’écart entre vitesse estimée et vitesse réelle. '
  'Réglage des poids horizontaux :')
story.append(table([
    ['v_h (m/s)', 'angle (rad)', 'Arrêt depuis 2 m/s', 'Durée de l’arrêt', 'Inclinaison max', 'Oscillations'],
    ['0,5', '0,15', '1,00 m', '2 à 4 s', '18°', '0'],
    ['0,3', '0,2', '0,67 m', '1 à 4 s', '29°', '0'],
    ['<b>0,25</b>', '<b>0,25</b>', '<b>0,57 m</b>', '<b>0,7 s</b>', '<b>34°</b>', '<b>0</b>'],
    ['0,15', '0,3', '0,47 m', '0,4 s', '45°', '1 (rebond 0,11 m/s)'],
], [2.2 * cm, 2.2 * cm, 3.2 * cm, 3.0 * cm, 3.0 * cm, 3.4 * cm]))
T('L’arrêt prévu hors ligne (0,56 m) et mesuré dans Isaac (0,57 m) concordent : le modèle linéarisé décrit bien '
  'le drone simulé. Autres mesures dans Isaac : dépassement de 4 cm en montée comme en descente, dérive en '
  'stationnaire d’environ 0,004 m/s, aucune oscillation au relâché.')

# ---------------------------------------------------------------- 6. MPC
story.append(PageBreak())
H1('6. Contrôleur MPC')
H2('6.1 Principe : commande prédictive à horizon glissant')
T('Le MPC reprend <b>exactement le même modèle et la même représentation d’état</b> que le LQR (sections 2 et 3). '
  'À chaque pas, il prédit l’évolution du drone sur un horizon fini, choisit la séquence de commandes optimale '
  '<b>en respectant des contraintes</b>, applique seulement la première commande, puis recommence au pas suivant '
  'avec la nouvelle mesure. Il apporte trois choses que le LQR n’a pas :')
story += bullets([
    '<b>des contraintes explicites</b> : inclinaison ≤ 26° sur tout l’horizon, poussée et couples bornés ;',
    '<b>un estimateur</b> (filtre de Kalman, section 7) qui estime aussi les perturbations : vent, erreur de masse, '
    'défaut d’équilibre ;',
    '<b>une anticipation</b> sur 1 s : la commande tient compte de ce qui va se passer, pas seulement de l’instant présent.'])
story.append(fig(fp('mpc'), caption='Figure 5 — Schéma bloc du MPC : estimateur de Kalman, cible d’équilibre, '
                                    'compensation du retard, QP sous contraintes, mixer.'))
H2('6.2 Problème d’optimisation')
T('Prédiction au pas T<sub>s</sub> = 0,05 s sur N = 20 pas, soit 1 s (le temps d’un arrêt depuis 2 m/s). Les '
  'matrices (A<sub>d</sub>, B<sub>d</sub>) sont celles du LQR discrétisées à T<sub>s</sub>. On régule l’écart '
  'e = x − x<sub>s</sub> à un point d’équilibre x<sub>s</sub> (section 6.3) et ũ = u − u<sub>s</sub> :')
E(r'\min_{\tilde u_0,\ldots,\tilde u_{N-1}}\;\sum_{k=0}^{N-1}\left(e_k^T Q\,e_k+\tilde u_k^T R\,\tilde u_k\right)+e_N^T P\,e_N')
T('sous les contraintes, pour k = 0 … N−1 :')
E(r'e_{k+1}=A_d\,e_k+B_d\,\tilde u_k\qquad u_{min}\leq u_s+\tilde u_k\leq u_{max}\qquad \left|\varphi_s+e_{\varphi,k+1}\right|\leq\theta_{max},\quad\left|\theta_s+e_{\theta,k+1}\right|\leq\theta_{max}', 11.5)
story.append(table([
    ['Contrainte', 'Valeur', 'Paramètre'],
    ['inclinaison roulis et tangage', '0,45 rad (26°) − marge 0,04 rad', 'max_tilt, tilt_margin'],
    ['poussée totale', '4 N ≤ T ≤ 33 N (poids 15,9 N, maximum physique 41 N)', 'thrust_min, thrust_max'],
    ['couples roulis / tangage', '±1,5 N·m', 'tau_rp_max'],
    ['couple de lacet', '±0,3 N·m', 'tau_yaw_max'],
], [5.0 * cm, 7.5 * cm, 4.5 * cm]))
H3('Coût terminal et stabilité')
T('P est la solution de Riccati du LQR calculée au même pas T<sub>s</sub> avec les mêmes Q et R. Le coût '
  'e<sub>N</sub><super>T</super>P e<sub>N</sub> représente exactement le coût infini du LQR après l’horizon : '
  'quand aucune contrainte n’est active, le MPC donne <b>exactement</b> la commande du LQR, et ce coût terminal '
  'garantit la stabilité de l’horizon glissant. Gain LQR équivalent aux poids du MPC (T<sub>s</sub> = 0,05 s) :')
story.append(mat('K_eq =', K_mpc, colw=40, rowlabels=UL, collabels=XL, size=7.6))

H2('6.3 Point d’équilibre visé (MPC « offset-free »)')
T('Le filtre de Kalman estime des perturbations d’accélération d = [d<sub>av</sub>, d<sub>g</sub>, d<sub>z</sub>]. '
  'Pour avoir une vitesse nulle malgré elles, on vise l’équilibre qui les compense :')
E(r'g\,\theta_s+\hat d_{av}=0,\qquad -g\,\varphi_s+\hat d_g=0,\qquad \dfrac{\delta T_s}{m}+\hat d_z=0')
E(r'\Rightarrow\qquad \theta_s=-\dfrac{\hat d_{av}}{g},\qquad \varphi_s=\dfrac{\hat d_g}{g},\qquad \delta T_s=-m\,\hat d_z')
T('x<sub>s</sub> contient aussi les vitesses de consigne des sticks, ψ<sub>ref</sub> et r<sub>ref</sub>. '
  'L’écart obéit au même modèle (e<sub>k+1</sub> = A<sub>d</sub> e<sub>k</sub> + B<sub>d</sub> ũ<sub>k</sub>) : '
  'le MPC ramène e à zéro, donc la vitesse réelle à la consigne, <b>sans erreur statique</b> et sans intégrateur '
  'réglé à la main.')

H2('6.4 Forme condensée : un QP en ũ seul')
T('En empilant les prédictions E = [e<sub>1</sub>; …; e<sub>N</sub>] et les commandes Ũ = [ũ<sub>0</sub>; …; ũ<sub>N−1</sub>], '
  'la dynamique s’écrit E = Φ e<sub>0</sub> + Γ Ũ, avec :')
E(r'\Phi=\left[A_d;\;A_d^2;\;\ldots;\;A_d^N\right],\qquad \Gamma_{k,j}=A_d^{\,k-1-j}\,B_d\;\;(j<k),\quad 0\;\mathrm{sinon}')
T('En reportant dans le coût (Q̄ = diag(Q, …, Q, P), R̄ = diag(R, …, R)), on obtient un programme quadratique '
  '(QP) à 4·N = 80 variables :')
E(r'\min_{\tilde U}\;\dfrac{1}{2}\tilde U^T H\,\tilde U+f^T\tilde U\qquad\mathrm{sous}\qquad l\leq G\,\tilde U\leq u')
E(r'H=\Gamma^T\bar Q\,\Gamma+\bar R,\qquad f=\Gamma^T\bar Q\,\Phi\,e_0,\qquad G=\left[\,I_{80}\;;\;\Gamma_{\varphi,\theta}\,\right]')
T('G contient les 80 bornes d’entrée et les 40 lignes de Γ qui donnent φ et θ prédits (120 contraintes). '
  'H et G ne dépendent que des réglages : ils sont construits une seule fois. Seuls f, l et u changent à chaque pas.')

H2('6.5 Optimiseur : ADMM (algorithme d’OSQP)')
T('Aucun solveur de QP n’étant installé, le QP est résolu par la méthode des directions alternées des '
  'multiplicateurs (<b>ADMM</b>), l’algorithme d’OSQP (Stellato et al., 2020), écrit avec Eigen '
  '(<i>qp_admm.cpp</i>), sans dépendance externe. On introduit z = GŨ et on alterne trois mises à jour :')
E(r'\left(H+\sigma I+\rho\,G^TG\right)\tilde x=\sigma x-f+G^T(\rho z-y)')
E(r'x\leftarrow\alpha\tilde x+(1-\alpha)x\qquad z\leftarrow\Pi_{[l,u]}\left(\alpha G\tilde x+(1-\alpha)z+\dfrac{y}{\rho}\right)\qquad y\leftarrow y+\rho\left(\alpha G\tilde x+(1-\alpha)z_{old}-z\right)', 11.5)
story.append(fig(fp('admm'), caption='Figure 6 — Une itération d’ADMM. La matrice du système linéaire est '
                                     'factorisée (Cholesky) une seule fois.'))
story += bullets([
    '<b>Étape 1</b> : un système linéaire dont la matrice est constante, factorisée une fois (LLT), donc deux '
    'substitutions triangulaires par itération.',
    '<b>Étape 3</b> : projection sur les bornes [l, u], composante par composante. C’est là que les contraintes '
    'sont imposées.',
    '<b>Étape 4</b> : mise à jour des multiplicateurs de Lagrange y (le « prix » de chaque contrainte active).',
    '<b>Arrêt</b> : résidu primal ‖G x − z‖<sub>∞</sub> et résidu dual ‖H x + f + G<super>T</super>y‖<sub>∞</sub> '
    'sous 10<super>−4</super> (absolu et relatif), au plus 1000 itérations.',
    '<b>Démarrage à chaud</b> : on repart de la solution du pas précédent, très proche.',
    '<b>Conditionnement</b> : variables mises à l’échelle par les efforts max de Bryson (ũ = D z) et lignes '
    'd’inclinaison normalisées, sinon un ρ unique converge mal sur des contraintes d’échelles différentes.'])
T('Paramètres : ρ = 1, σ = 10<super>−6</super>, α = 1,6. Temps de calcul mesuré : 0,1 à 0,6 ms en moyenne, '
  '7,6 ms au pire, pour un budget de 16,7 ms à 60 Hz.')

H2('6.6 Compensation du retard et marge sur l’inclinaison')
T('Dans Isaac, la commande calculée sur l’IMU du pas k n’agit qu’au pas k+1. Le MPC part donc de l’état '
  'estimé propagé d’une période avec la dernière commande appliquée : x̂<sub>k+1|k</sub> = A<sub>a</sub> x̂<sub>k</sub> + '
  'B<sub>a</sub> u<sub>k−1</sub> (<i>delay_steps</i> = 1). Malgré cela, l’inclinaison réelle dépassait de ~2° '
  'celle prévue (dynamique non modélisée) : le QP vise donc 26° − 2,3° pour que l’angle réel reste ≤ 26°. '
  'Un retard surestimé (3 pas) rend la boucle instable.')

H2('6.7 Choix de Q et R pour le MPC')
T('Même règle de Bryson, avec une différence de principe : l’inclinaison étant <b>garantie par la contrainte</b>, '
  'on peut pondérer la vitesse beaucoup plus fortement sans risquer de faire basculer le drone.')
story.append(table([
    ['Grandeur', 'LQR', 'MPC', 'Raison'],
    ['v_av, v_g (bryson.v_h)', '0,25 m/s', '<b>0,15 m/s</b>', 'freiner fort : la contrainte limite l’angle'],
    ['φ, θ (bryson.angle)', '0,25 rad', '<b>0,3 rad</b>', 'laisser l’optimiseur utiliser l’angle permis'],
    ['autres états et efforts', 'identiques', 'identiques', '—'],
], [4.4 * cm, 2.6 * cm, 2.6 * cm, 7.4 * cm]))
story.append(table([
    ['Réglage testé dans Isaac', 'Arrêt', 'Inclinaison max réelle', 'Oscillations'],
    ['poids du LQR, sans compensation du retard', '0,75 m', '29°', '0'],
    ['0,15 / 0,3, sans compensation du retard', '0,70 m', '30°', '0'],
    ['0,15 / 0,3 + retard compensé (1 pas)', '0,71 m', '28°', '0'],
    ['retard compensé sur 3 pas', '—', 'instable', '7 à 8'],
    ['<b>0,15 / 0,3 + retard 1 pas + marge 0,04 rad (retenu)</b>', '<b>0,74 m</b>', '<b>26,0°</b>', '<b>0</b>'],
], [8.2 * cm, 2.4 * cm, 3.6 * cm, 2.8 * cm]))
NOTE('Limite physique : avec 26° d’inclinaison au plus, la décélération maximale est g·tan 26° = 4,8 m/s², '
     'soit 0,42 m pour freiner 2 m/s, plus le temps de basculer. 0,74 m est proche de ce minimum ; le LQR '
     's’arrêtait en 0,57 m parce qu’il s’inclinait jusqu’à 34°, sans limite.')

# ---------------------------------------------------------------- 7. Kalman
story.append(PageBreak())
H1('7. Estimateur du MPC : filtre de Kalman à perturbations')
H2('7.1 Type de filtre')
T('L’estimateur est un <b>filtre de Kalman linéaire, discret, stationnaire, à état augmenté</b> :')
story += bullets([
    '<b>linéaire et discret</b> : il utilise le modèle linéarisé du drone discrétisé à 60 Hz ;',
    '<b>stationnaire</b> : le gain L est calculé une fois pour toutes (Riccati du filtre résolue au démarrage) au '
    'lieu d’être mis à jour à chaque pas ; c’est la limite du filtre de Kalman classique pour un système '
    'invariant, avec un coût de calcul minimal (une multiplication matrice × vecteur) ;',
    '<b>à état augmenté par des perturbations</b> (<i>disturbance observer</i>) : 3 états constants inconnus '
    's’ajoutent aux 9 états physiques. C’est la brique standard du MPC « offset-free » (Pannocchia et Rawlings, 2003).'])
H2('7.2 Vecteur d’état et modèle')
E(r'x_a=\left[\,v_{av}\;\;v_g\;\;v_z\;\;\varphi\;\;\theta\;\;\psi\;\;p\;\;q\;\;r\;\;|\;\;d_{av}\;\;d_g\;\;d_z\,\right]^T\in\mathbb{R}^{12}', 12)
T('ξ n’y figure pas : ce n’est pas un état physique, le contrôleur le calcule directement. Les perturbations '
  'd sont des accélérations parasites (m/s²) qui s’ajoutent aux équations de vitesse ; elles représentent tout '
  'ce que le modèle linéaire ignore (erreur de masse ou de k<sub>f</sub>, défaut d’équilibre, vent) et sont '
  'modélisées comme des constantes perturbées par un bruit (marche aléatoire) :')
E(r'\dot v_{av}=g\theta+d_{av},\qquad \dot v_g=-g\varphi+d_g,\qquad \dot v_z=\dfrac{\delta T}{m}+d_z,\qquad \dot d=0')
E(r'x_{a,k+1}=A_a\,x_{a,k}+B_a\,u_k+w_k,\qquad y_k=C_a\,x_{a,k}+v_k,\qquad C_a=\left[\,I_9\;\;0\,\right]')
T('w et v sont des bruits blancs gaussiens de covariances Q<sub>k</sub> et R<sub>k</sub>. La mesure y contient '
  'les 9 états physiques : la vitesse intégrée de l’IMU (section 4) exprimée dans le repère du cap, les angles '
  'et le gyroscope. Les perturbations ne sont pas mesurées mais sont <b>observables</b> : d se déduit de l’écart '
  'entre la vitesse prédite par le modèle et la vitesse mesurée.')
story.append(fig(fp('est'), caption='Figure 7 — Schéma bloc de l’estimation : intégration de l’IMU, passage dans '
                                    'le repère du cap, puis filtre de Kalman (prédiction, innovation, correction).'))
H2('7.3 Équations du filtre')
T('À chaque message IMU, deux étapes :')
E(r'\mathrm{Pr\acute{e}diction}:\quad \hat x_a^-=A_a\,\hat x_a+B_a\,u_{k-1}')
E(r'\mathrm{Correction}:\quad \hat x_a=\hat x_a^-+L\left(y_k-C_a\,\hat x_a^-\right)')
T('u<sub>k−1</sub> est la commande <b>réellement produite</b> par les rotors au pas précédent (après saturation '
  'du mixer), et non celle demandée, pour que le filtre n’attribue pas une saturation à une perturbation. Le terme '
  'y − C<sub>a</sub> x̂<sup>−</sup> est l’<b>innovation</b> ; sa composante de cap est ramenée dans [−π, π].')
H2('7.4 Gain stationnaire : Riccati du filtre')
T('Le gain optimal est donné par la covariance d’erreur a priori P, solution de l’équation de Riccati du filtre '
  '(duale de celle du LQR), résolue par itération au démarrage :')
E(r'P=A_a P A_a^T-A_a P C_a^T\left(C_a P C_a^T+R_k\right)^{-1}C_a P A_a^T+Q_k')
E(r'L=P\,C_a^T\left(C_a P C_a^T+R_k\right)^{-1}\;\in\mathbb{R}^{12\times 9}')
T(f'Elle converge en {IT_kf} itérations. Covariances choisies (écarts-types, Q<sub>k</sub> = diag(σ²), R<sub>k</sub> = diag(σ²)) :')
story.append(table([
    ['Bruit', 'Écart-type', 'Paramètre', 'Effet'],
    ['processus, vitesse', '0,01 m/s par pas', 'kalman.q_v', 'confiance dans le modèle'],
    ['processus, angles / vitesses angulaires', '0,001 rad / 0,01 rad/s', 'kalman.q_angle, q_rate', 'idem'],
    ['processus, perturbations', '0,03 m/s² par pas', 'kalman.q_d', 'vitesse d’adaptation de d̂ (≈ 1 s)'],
    ['mesure, vitesse', '0,01 m/s', 'kalman.r_v', 'précision de la vitesse intégrée'],
    ['mesure, angles / gyroscope', '0,001 rad / 0,01 rad/s', 'kalman.r_angle, r_rate', 'IMU d’Isaac quasi parfaite'],
], [5.2 * cm, 3.6 * cm, 3.8 * cm, 4.4 * cm]))
T('Le rapport q<sub>d</sub> / r<sub>v</sub> règle le compromis : plus q<sub>d</sub> est grand, plus d̂ suit vite '
  'une perturbation, mais plus il est sensible au bruit de la vitesse mesurée. Gain obtenu (lignes : états '
  'estimés, colonnes : mesures) :')
story.append(mat('L =', L_kf, colw=36, rowlabels=XL[:9] + ['d_av', 'd_g', 'd_z'], collabels=XL[:9], size=7.0))
T('Les trois dernières lignes montrent comment les perturbations sont apprises : d̂<sub>av</sub> est corrigé '
  'par l’innovation de v<sub>av</sub>, d̂<sub>g</sub> par celle de v<sub>g</sub>, d̂<sub>z</sub> par celle de '
  'v<sub>z</sub>, à chaque pas.')

H2('7.5 Organisation du code')
story.append(table([
    ['Fichier (mpc_controller/)', 'Rôle', 'Fonctions principales'],
    ['include/…/kalman.hpp, src/kalman.cpp', 'filtre de Kalman à perturbations', 'configure(), step(), predict_ahead()'],
    ['include/…/qp_admm.hpp, src/qp_admm.cpp', 'solveur de QP par ADMM', 'AdmmQp::setup(), solve()'],
    ['include/…/mpc.hpp, src/mpc.cpp', 'prédiction condensée Φ, Γ ; H, G ; cible ; bornes', 'configure(), target(), solve()'],
    ['include/…/mpc_pipeline.hpp, src/mpc_pipeline.cpp', 'chaîne complète : Kalman → retard → cible → MPC → mixer',
     'MpcPipeline::step(), ground()'],
    ['src/mpc_controller_node.cpp', 'nœud ROS 2 (même interface que PID / LQR), /mpc/diagnostics', 'imu_callback()'],
    ['src/mpc_check.cpp', 'vérification hors ligne : matrices, simulation non linéaire, vent, temps de calcul', 'main()'],
    ['config/mpc_params.yaml', 'horizon, Q / R, contraintes, bruits, ADMM, retard', '—'],
], [5.6 * cm, 6.4 * cm, 5.0 * cm]))
T('Le MPC réutilise la bibliothèque <i>lqr_core</i> du paquet LQR (modèle, discrétisation, Riccati, mixer) : '
  'le modèle et la représentation d’état sont littéralement les mêmes.')

# ---------------------------------------------------------------- 8. Validation MPC
story.append(PageBreak())
H1('8. Validation du MPC et comparaison')
H2('8.1 Hors ligne : mpc_check')
T('Simulation du modèle non linéaire complet (RK4 à 600 Hz, mixer saturé) commandé par la chaîne complète '
  'Kalman + MPC à 60 Hz. Le vent est une force inconnue du contrôleur, ajoutée uniquement à la simulation.')
story.append(table([
    ['Scénario', 'Résultat'],
    ['Perturbation : roulis 5°, v_x 0,5 m/s', 'retour à vitesse nulle ; QP : 14 itérations, 0,1 ms en moyenne'],
    ['Avant à 2 m/s puis relâché', 'arrêt en 0,70 m ; inclinaison 24° (contrainte du QP 23,5°)'],
    ['Diagonale à fond pendant 4 s', '2,00 m/s sur chaque axe ; inclinaison 24,4°'],
    ['Montée 1,5 s puis relâché', 'dépassement 1,5 cm'],
    ['Lacet 2 s à 1 rad/s', 'cap final 2,000 rad'],
    ['Masse sous-estimée de 7 %', '7 mm d’affaissement (LQR : 6,6 cm) ; d̂_z = −0,785 m/s²'],
    ['Vent constant : 1 N en x, 0,5 N en y', 'vitesse ramenée à 0 ; vent estimé 0,616 / 0,308 m/s² (vrai 0,617 / 0,309)'],
], [6.0 * cm, 11.0 * cm]))
H2('8.2 Dans Isaac Sim')
if HAS_TILT:
    story.append(fig(fp('tilt'), caption='Figure 8 — Inclinaison mesurée par l’IMU dans Isaac pendant une '
                                         'diagonale à fond puis relâchée (enregistrements logs/lqr_v.csv et '
                                         'logs/mpc_v.csv). En diagonale, roulis et tangage sont simultanés.'))
story.append(table([
    ['Essai (vérité terrain /odom)', 'PID', 'LQR', 'MPC'],
    ['Arrêt depuis 2 m/s', '0,74 m', '0,57 m', '0,74 m'],
    ['Inclinaison max (créneaux du banc)', '26° (écrêtage)', '34° (aucune limite)', '26° (contrainte)'],
    ['Oscillations au relâché', '0', '0', '0'],
    ['Dépassement montée / descente', '16 / 25 cm', '4 / 4 cm', '6 / 8 cm'],
    ['Dérive en stationnaire', '< 0,001 m/s', '≈ 0,004 m/s', '≈ 0,005 m/s'],
    ['Rejet d’une erreur de masse', 'intégrateur PI', 'intégrateur ξ', 'perturbation estimée (+ ξ)'],
    ['Temps de calcul par pas', '≈ 0', '≈ 0', '0,1 à 7,6 ms'],
], [5.6 * cm, 3.4 * cm, 3.8 * cm, 4.2 * cm]))
T('Lecture : le LQR s’arrête le plus vite parce qu’il s’incline sans limite ; le MPC tient sa contrainte '
  'd’inclinaison et rejette les perturbations constantes, au prix d’un calcul d’optimisation à chaque pas.')

# ---------------------------------------------------------------- 9. Limites
H1('9. Limites et pistes')
story += bullets([
    '<b>Linéarisation</b> : valable autour du stationnaire ; à 35° d’inclinaison, sin θ ≈ θ fait 8 % d’erreur. '
    'La compensation 1/(cos φ·cos θ), l’écrêtage des erreurs de vitesse (LQR) et la marge de 2,3° (MPC) en limitent l’effet.',
    '<b>IMU seule</b> : sans capteur de position, le drone tient une vitesse nulle et non un point fixe. Un choc '
    '(plafond à 30 m, parois à ±5 m du D6Joint) n’est pas vu par l’IMU à 60 Hz et fausse la vitesse intégrée : '
    'poser le drone et le réarmer remet l’estimation à zéro.',
    '<b>Perturbations dans le repère du cap</b> : un vent fixe dans le monde semble tourner quand le drone tourne ; '
    'l’estimation se réadapte en environ 1 s.',
    '<b>Vrai drone</b> : mettre isaac_imu_fix à false, ajouter un estimateur d’attitude, réactiver vel_leak_tau, '
    'mesurer masse et k<sub>f</sub>, ajuster les bruits du filtre de Kalman à l’IMU réelle.',
    '<b>Suite du projet</b> : commande Takagi-Sugeno, puis perception (caméra, lidar, SLAM) et intégration de PX4.'])

# ---------------------------------------------------------------- Annexe
story.append(PageBreak())
H1('Annexe — Reproduire les résultats')
story.append(code('''
# compilation
cd ~/iris_cmd_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select pid_controller lqr_controller mpc_controller
source install/setup.bash

# vérifications hors ligne (sans Isaac Sim) : matrices, gains, pôles, simulation non linéaire
ros2 run lqr_controller lqr_check
ros2 run mpc_controller mpc_check

# vol (Isaac Sim lancé, iris_p.usd en Play) : un contrôleur au choix + la télécommande
ros2 launch lqr_controller lqr.launch.py      # ou : ros2 launch mpc_controller mpc.launch.py
ros2 run pid_controller drone_teleop.py

# réglage en vol (K ou le QP sont recalculés immédiatement)
ros2 param set /drone_controller bryson.v_h 0.15
ros2 topic echo /mpc/diagnostics              # temps QP, itérations, inclinaison prévue, perturbations

# banc de mesure (contrôleur lancé avec -r /cmd_vel:=/test/cmd_vel, drone en vol)
python3 src/pid_controller/scripts/tune_test.py "bryson.v_h=0.15,bryson.angle=0.3"

# régénérer ce document
python3 doc/tools/build_rapport.py
'''))
T('Les valeurs numériques de ce document (A, B, A<sub>d</sub>, B<sub>d</sub>, K, K<sub>eq</sub>, L, pôles, '
  'nombre d’itérations) sont recalculées par le script de génération avec les mêmes paramètres que le code C++. '
  'Les résultats dans Isaac Sim proviennent des essais du banc et des enregistrements du dossier logs/.')

# ================================================================================================
doc = Doc(OUT, pagesize=A4, leftMargin=2 * cm, rightMargin=2 * cm, topMargin=1.9 * cm, bottomMargin=1.8 * cm,
          title='Rapport technique — contrôleurs LQR et MPC du drone Iris', author='iris_cmd_ws',
          subject='LQR, MPC, filtre de Kalman, Isaac Sim')
doc.multiBuild(story, onFirstPage=on_page, onLaterPages=on_page)
print('écrit :', OUT)
print(f'LQR : Riccati {IT_lqr} it., |λ|max {np.abs(POLES_lqr).max():.4f} ; MPC Riccati {IT_mpc} it. ; Kalman {IT_kf} it.')
