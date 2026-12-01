# Contrôleur Takagi-Sugeno (TS) du drone Iris — modèle, LMI, mode acrobatique

Le contrôleur TS (`src/ts_controller`) remplace l'unique linéarisation du LQR et du MPC par **un ensemble
de modèles linéaires locaux**, chacun valable autour d'un angle différent, pondérés en temps réel selon
l'attitude mesurée. Les gains sont calculés hors ligne par **LMI**, avec une stabilité prouvée par
**Lyapunov** sur toute la grille. Comme les autres contrôleurs, il n'utilise **que l'IMU** ; `/odom` sert
seulement à mesurer. Il ajoute un **mode acrobatique** (grands angles, jusqu'à 55°).

Références : Chadli & Borne, *Multiple Models Approach in Automation: Takagi-Sugeno Fuzzy Systems*
(Wiley-ISTE, 2013) ; Tanaka & Wang, *Fuzzy Control Systems Design and Analysis: an LMI approach* (2001) ;
Guerra & Vermeiren, Automatica 2004 (Lyapunov non quadratique) ; Tuan et al., IEEE TFS 2001.

## 1. Du modèle non linéaire aux modèles locaux

Modèle de Newton-Euler (le même que LQR/MPC, `lqr::nonlinear_derivative`). Deux compensations exactes sont
appliquées hors du TS, ce qui ne laisse que des non-linéarités dépendant des angles (φ, θ) :

$$
T = \frac{m g}{\cos\varphi\cos\theta} + \delta T \qquad\qquad
\boldsymbol\tau = \boldsymbol\tau_{TS} + \boldsymbol\omega\times J\boldsymbol\omega
$$

Il reste, dans le repère du cap :

$$
\dot v_{av} = g\tan\theta,\qquad \dot v_g = -\frac{g\tan\varphi}{\cos\theta},\qquad
\dot v_z = \frac{\cos\varphi\cos\theta}{m}\,\delta T,\qquad
\begin{pmatrix}\dot\varphi\\\dot\theta\\\dot\psi\end{pmatrix} = W(\varphi,\theta)\begin{pmatrix}p\\q\\r\end{pmatrix},\qquad
\dot{\boldsymbol\omega} = J^{-1}\boldsymbol\tau_{TS}
$$

**Forme à coefficients dépendant de l'état** (forme secteur) : chaque non-linéarité s'écrit comme un
coefficient dépendant des angles multiplié par un état, par exemple g tan θ = (g tan θ / θ)·θ.
On obtient ẋ = A(φ, θ) x + B(φ, θ) u, **exact**, et qui passe par l'origine. Évalué sur la grille
(φᵢ, θⱼ), cela donne les modèles locaux (Aᵢⱼ, Bᵢⱼ), **sans terme affine**. Une jacobienne classique autour
de 30° ferait apparaître le terme constant g tan 30°, incompatible avec les conditions LMI de stabilité.

**Grille** : pas de **6°**. Le modèle centré sur 6° domine sur [3°, 9°], celui centré sur 0° sur [−3°, 3°], etc.

| Sous-système | États | Entrées | Grille | Modèles |
| --- | --- | --- | --- | --- |
| acro | φ, θ, ψ, p, q, r | τx, τy, τz | ±60° | 21 × 21 = 441 |
| normal | v_av, v_g, φ, θ, ψ, p, q, r | τx, τy, τz | ±30° | 11 × 11 = 121 |
| vertical | v_z, ξ | δT | ±60° | 441 |

Le mode normal ne commande jamais plus d'environ 20° d'inclinaison : sa grille est limitée à ±30°. Sur ±60°,
la synthèse LMI demandait plus de 20 Go de mémoire.

**Fonctions d'appartenance** : triangulaires sur φ et sur θ, produit, ce qui revient à une interpolation
bilinéaire. On a hᵢⱼ ≥ 0, Σ hᵢⱼ = 1, et **au plus 4 modèles actifs** à la fois :

$$
x^+ = \sum_{k} h_k(\varphi,\theta)\,\left(A_k x + B_k u\right)
$$

Vérification (`ts_design/models.py`) : la forme secteur reproduit le non linéaire aux points de grille
(erreur de 10⁻¹⁵), et le modèle à 0° est identique à celui du LQR.

## 2. Synthèse des gains par LMI

Loi **PDC** (compensation parallèle distribuée) et fonction de Lyapunov **quadratique**, avec un **coût
garanti** (poids de Bryson cohérents avec le LQR et le MPC) :

$$
u = -\sum_l h_l K_l x,\qquad K_l = F_l X^{-1},\qquad V(x) = x^T X^{-1} x
$$

$$
\Upsilon_{kl} = \begin{pmatrix} X & (A_kX - B_kF_l)^T & XQ^{1/2} & F_l^TR^{1/2}\\
A_kX - B_kF_l & X & 0 & 0\\ Q^{1/2}X & 0 & I & 0\\ R^{1/2}F_l & 0 & 0 & I\end{pmatrix} \succ 0
$$

Conditions : Υₖₖ ≻ 0 pour tout k, et Υₖₗ + Υₗₖ ≻ 0 **pour les seules paires pouvant être actives ensemble**
(même cellule de la grille). Pour l'acro, cela fait 2081 LMI au lieu de 97 461. Alors
V(x⁺) − V(x) ≤ −(xᵀQx + uᵀRu) : la boucle fermée est stable et le coût est borné. Objectif :
min trace(M) avec [[M, I], [I, X]] ⪰ 0.

Mise en œuvre (`ts_design/lmi_design.py`, CVXPY + Clarabel) :
- variables normalisées par les écarts de Bryson (Q = R = I) et coût par unité de temps (Q·Δt, R·Δt), pour
  un problème bien conditionné ;
- marge stricte Υ ⪰ 10⁻⁴·I, et **vérification indépendante** : chaque LMI est recalculée avec les valeurs
  trouvées, et toutes ses valeurs propres doivent être positives.

| Sous-système | LMI | Temps | Plus petite valeur propre (marge comprise) | Rayon spectral max des paires |
| --- | --- | --- | --- | --- |
| acro | 2081 | 255 s | ≥ 10⁻⁴ | 0,967 |
| normal | 541 | 290 s | ≥ 10⁻⁴ | 0,947 |
| vertical | 2081 | 16 s | ≥ 10⁻⁴ | 0,987 |

**Variante non quadratique** (fonction de Lyapunov floue V = xᵀ(Σ hₖXₖ)⁻¹x, loi non-PDC, Guerra-Vermeiren et
Chadli) : elle est implémentée (`--nonquad`, et chargée par le C++ avec `nonquadratic: true`). Ses conditions
portent sur des **triplets** de modèles (cellule courante × cellule suivante) : environ 64 000 LMI, plus de
13 Go de mémoire même pour le sous-système vertical. Elle n'a pas pu être résolue sur cette machine (23 Go) ;
elle demanderait MOSEK ou une machine plus grosse.

Les gains varient réellement sur la grille, jusqu'à 50 % dans les coins de l'acro, surtout sur les couplages :
à φ = θ = 60°, τy dépend de l'erreur de cap (3,71 contre 0 à plat), pour compenser la cinématique W(φ, θ).

## 3. Loi de commande et modes

- **Mode normal** (identique aux autres contrôleurs) : les flèches donnent la vitesse (2 m/s) ; relâchées, le
  drone se remet à plat, freine et reste stationnaire. L'erreur de vitesse est écrêtée à 1 m/s pour que le
  freinage reste dans la grille ±30°.
- **Mode acro** (touche **A** de la télécommande, topic `/drone/mode`) : les flèches donnent l'**angle**
  (jusqu'à 55°), atteint par une rampe de 3 rad/s ; l'inclinaison combinée est limitée à 55° réels
  (cos φ cos θ ≥ cos 55°). Relâchées, le drone revient automatiquement au comportement normal.
- **Récupération** : si l'inclinaison dépasse 28,5° en mode normal (sortie d'acro, grosse perturbation), ce
  sont les gains acro, valides jusqu'à 60°, qui ramènent le drone, vers un petit angle de freinage limité à
  15°. Le mode normal reprend sous 18° (hystérésis).
- Les commandes Z/S (vitesse verticale) et Q/D (lacet) sont identiques dans les deux modes.

## 4. Validation

**Hors ligne** (`ros2 run ts_controller ts_check`) : modèle non linéaire complet, terme gyroscopique inclus,
RK4 à 600 Hz, retard d'une période comme dans Isaac.

| Scénario | Résultat |
| --- | --- |
| Perturbation roulis 40° + tangage −30° + 1,5 m/s | retour au stationnaire ; V décroît à 99,7 % des pas |
| Acro tangage 30° / 45° / 55° pendant 1 s | 29,8° / 44,6° / 54,5° atteints, puis retour à plat et à l'arrêt |
| Acro roulis −45° + tangage 45° | erreur d'attitude RMS 2,6° (un seul modèle : 2,8°) |
| Freinage depuis 4 m/s | inclinaison max 15°, arrêt complet |

**Dans Isaac Sim** (6 m d'altitude, boîte ±5 m), série de manœuvres acro avec relâchement après chaque impulsion :

| Manœuvre | Angle atteint | Après relâchement | Altitude |
| --- | --- | --- | --- |
| tangage avant 30° (0,6 s) | 25° | aucun dépassement, freinage | 6,28 à 6,56 m sur toute la série |
| tangage arrière 45° (0,7 s) | 38° | +1,7° de dépassement | |
| roulis droite 45° (0,6 s) | 46° | aucun dépassement | |
| diagonale 33° + 33° (0,6 s) | 34° / 28° | aucun dépassement | |

Mode normal (banc `tune_test.py`) : arrêt depuis 2 m/s en 0,76 à 0,85 m, aucune oscillation, dérive en
stationnaire de 0,003 m/s.

Problèmes trouvés et corrigés en test : un cycle entre le freinage normal et la récupération (roulis jusqu'à
−52°), corrigé par le freinage pendant la récupération et l'écrêtage de la vitesse à 1 m/s ; et des consignes
combinées de 66° réels, au-delà de la poussée disponible, désormais limitées.

## 5. Limites

- Les modèles locaux sont exacts aux points de grille et interpolés entre eux. La preuve de Lyapunov porte
  sur le modèle TS sans retard ni saturation ; le comportement réel est vérifié en simulation non linéaire et
  dans Isaac.
- Avec les compensations exactes, le système restant est peu non linéaire : un contrôleur à un seul modèle
  issu de la même synthèse robuste fait presque aussi bien. L'apport principal du TS est la **garantie
  formelle jusqu'à ±60°**.
- La variante non quadratique demande plus de mémoire que n'en a cette machine.
- Les grandes manœuvres (> 1 s à plus de 45°) emmènent vite le drone hors de la boîte ±5 m d'Isaac.

## 6. Reproduire

```bash
# gains (déjà fournis dans config/ ; à refaire si le modèle ou les poids changent)
pip install --user cvxpy "numpy<2"
cd src/ts_controller/ts_design
python3 models.py                            # vérification des modèles locaux
python3 lmi_design.py vertical --solver CLARABEL
python3 lmi_design.py acro --solver CLARABEL
python3 lmi_design.py normal --solver CLARABEL
cd ~/iris_cmd_ws && colcon build --packages-select ts_controller

ros2 run ts_controller ts_check             # vérification hors ligne
ros2 launch ts_controller ts.launch.py       # vol ; touche A de la télécommande = mode acro
ros2 topic echo /ts/diagnostics              # mode, modèle dominant, poids, V(x), consignes d'angle
```
