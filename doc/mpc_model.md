# Contrôleur MPC du drone Iris — estimateur, optimiseur, contraintes

Le contrôleur MPC (`src/mpc_controller`) utilise **exactement le même modèle linéaire et la même
représentation d'état que le LQR** (voir [`lqr_model.md`](lqr_model.md)). Il ajoute ce que le LQR ne sait
pas faire :

- **des contraintes explicites** : inclinaison ≤ 26° sur tout l'horizon, poussée et couples bornés ;
- **un estimateur** : filtre de Kalman qui estime aussi les **perturbations** (vent, erreur de masse,
  défaut d'équilibre), pour viser le bon point d'équilibre sans erreur statique (MPC *offset-free*) ;
- **une anticipation** sur 1 s : la commande est le premier pas d'une trajectoire optimale recalculée
  à chaque message IMU (horizon glissant).

Comme le PID et le LQR, il n'utilise que l'IMU ; `/odom` sert seulement à mesurer. L'interface de pilotage
est identique (Z/S, flèches, Q/D, Espace, Échap).

## 1. Chaîne de commande

```
IMU ──▶ vitesse intégrée (repère du drone, comme le PID/LQR)
    ──▶ filtre de Kalman : état x̂ (9) + perturbations d̂ (3)        60 Hz
    ──▶ compensation du retard (x̂ propagé d'une période)
    ──▶ point d'équilibre visé (x_s, u_s) à partir des sticks et de d̂
    ──▶ MPC : QP condensé sous contraintes, résolu par ADMM          horizon 20 × 0,05 s = 1 s
    ──▶ u = [δT, τx, τy, τz] ──▶ T = (m·g + δT)/(cos φ·cos θ) ──▶ mixer ──▶ ω des 4 rotors
```

## 2. Modèle de prédiction (identique au LQR)

$$
x = \begin{pmatrix} v_{av} & v_g & v_z & \varphi & \theta & \psi & p & q & r & \xi \end{pmatrix}^{\mathsf T},\qquad
u = \begin{pmatrix} \delta T & \tau_x & \tau_y & \tau_z \end{pmatrix}^{\mathsf T}
$$

$$
\dot x = A x + B u,\quad y = C x + D u,\quad C = I,\ D = 0
$$

avec les matrices A, B de `lqr_model.md` (section 4), discrétisées au pas de prédiction Ts = 0,05 s par
bloqueur d'ordre zéro : x_{k+1} = A_d x_k + B_d u_k. Le code réutilise directement la bibliothèque du
paquet `lqr_controller` (`linearize_hover`, `discretize`, `solve_dlqr`, `Mixer`).

## 3. Estimateur : filtre de Kalman à perturbations

L'état physique (9 états, sans ξ qui est calculé) est augmenté de 3 perturbations d'accélération :

$$
x_a = \begin{pmatrix} x \\ d \end{pmatrix},\quad d = \begin{pmatrix} d_{av} & d_g & d_z \end{pmatrix}^{\mathsf T},
\qquad
\dot v_{av} = g\theta + d_{av},\quad \dot v_g = -g\varphi + d_g,\quad \dot v_z = \tfrac{\delta T}{m} + d_z,\quad \dot d = 0
$$

d représente tout ce que le modèle linéaire ignore : erreur de masse ou de kf, défaut d'équilibre du
drone, vent. Modèle discret à 60 Hz et mesures :

$$
x_{a,k+1} = A_a x_{a,k} + B_a u_k + w_k,\qquad y_k = C_a x_{a,k} + v_k,\qquad C_a = \begin{pmatrix} I_9 & 0 \end{pmatrix}
$$

y = [vitesse intégrée de l'IMU (repère du cap), φ, θ, ψ, p, q, r]. Le système augmenté est observable : d
se déduit de l'écart entre l'accélération prédite et la vitesse mesurée.

Gain stationnaire (Riccati du filtre, 215 itérations) :

$$
P = A_a P A_a^{\mathsf T} - A_a P C_a^{\mathsf T}(C_a P C_a^{\mathsf T} + R_k)^{-1} C_a P A_a^{\mathsf T} + Q_k,
\qquad L = P C_a^{\mathsf T}(C_a P C_a^{\mathsf T} + R_k)^{-1}
$$

Chaque pas : prédiction x̂⁻ = A_a x̂ + B_a u_appliqué (u réellement produit par les rotors, après
saturation du mixer), puis correction x̂ = x̂⁻ + L (y − C_a x̂⁻), le cap étant ramené dans [−π, π].

| Bruit (écart-type) | Valeur | Rôle |
| --- | --- | --- |
| processus vitesse `q_v` | 0,01 m/s | confiance dans le modèle |
| processus angles `q_angle` / vitesses angulaires `q_rate` | 0,001 rad / 0,01 rad/s | idem |
| processus perturbation `q_d` | 0,03 m/s² par pas | vitesse d'adaptation de d̂ (≈ 1 s) |
| mesure vitesse `r_v` | 0,01 m/s | précision de la vitesse intégrée |
| mesure angles `r_angle` / gyro `r_rate` | 0,001 rad / 0,01 rad/s | IMU d'Isaac quasi parfaite |

**Compensation du retard** : dans Isaac, la commande calculée sur l'IMU du pas k n'agit qu'au pas k+1.
Le MPC part donc de x̂ propagé d'une période avec la dernière commande appliquée (`delay_steps: 1`).

## 4. Point d'équilibre visé (offset-free)

À partir de la référence des sticks (v_av,ref, v_g,ref, v_z,ref, ψ_ref, r_ref, comme le PID et le LQR)
et des perturbations estimées, on calcule l'équilibre qui les compense :

$$
\theta_s = -\frac{d_{av}}{g},\qquad \varphi_s = \frac{d_g}{g},\qquad \delta T_s = -m\,d_z,\qquad \tau_s = 0
$$

Le MPC régule ensuite l'**écart** e = x − x_s et ũ = u − u_s, qui obéissent au même modèle
e_{k+1} = A_d e_k + B_d ũ_k. Résultat : vitesse nulle exacte malgré le vent ou une erreur de masse,
sans intégrateur réglé à la main.

## 5. Problème d'optimisation

$$
\min_{\tilde u_0,\dots,\tilde u_{N-1}} \ \sum_{k=0}^{N-1}\left( e_k^{\mathsf T} Q\, e_k + \tilde u_k^{\mathsf T} R\, \tilde u_k \right) + e_N^{\mathsf T} P\, e_N
$$

sous les contraintes, pour k = 0 … N−1 :

$$
e_{k+1} = A_d e_k + B_d \tilde u_k,\qquad
u_{\min} \le u_s + \tilde u_k \le u_{\max},\qquad
|\varphi_s + e_{\varphi,k+1}| \le \theta_{\max},\quad |\theta_s + e_{\theta,k+1}| \le \theta_{\max}
$$

- **Horizon** : N = 20 pas de Ts = 0,05 s, soit 1 s d'anticipation (le temps d'un arrêt depuis 2 m/s).
- **Coût terminal** P = solution de Riccati du LQR au même pas : sans contraintes actives, le MPC donne
  exactement le LQR, et le coût terminal garantit la stabilité de l'horizon glissant.
- Seule ũ₀ est appliquée ; tout est recalculé au message IMU suivant (60 Hz).

| Contrainte | Valeur | Paramètre |
| --- | --- | --- |
| inclinaison roll et pitch | 0,45 rad (26°), marge 0,04 rad | `max_tilt`, `tilt_margin` |
| poussée totale | 4 N ≤ T ≤ 33 N (poids 15,9 N, max 41 N) | `thrust_min`, `thrust_max` |
| couples roll / pitch | ±1,5 N·m | `tau_rp_max` |
| couple de lacet | ±0,3 N·m | `tau_yaw_max` |

**Marge sur l'inclinaison** : dans Isaac, l'inclinaison réelle dépasse d'environ 2° celle que prévoit le
modèle linéaire (dynamique non modélisée). Le QP vise donc 26° − 2,3° pour que l'angle réel reste ≤ 26°.

## 6. Choix de Q et R

Même règle de Bryson que le LQR (Qᵢᵢ = 1/xᵢ,max², Rⱼⱼ = 1/uⱼ,max²), mais avec une différence de
principe : comme l'inclinaison est **garantie par la contrainte**, on peut pondérer la vitesse beaucoup
plus fort sans risquer de faire basculer le drone.

| Grandeur | LQR | MPC | Raison |
| --- | --- | --- | --- |
| v_av, v_g (`bryson.v_h`) | 0,25 m/s | **0,15 m/s** | freiner fort, la contrainte limite l'angle |
| φ, θ (`bryson.angle`) | 0,25 rad | **0,3 rad** | laisser l'optimiseur utiliser l'angle permis |
| v_z, ψ, p, q, r, ξ | 0,3 m/s ; 0,1 rad ; 1,5 ; 1 rad/s ; 0,3 m | identiques | |
| δT ; τx, τy ; τz | 6 N ; 0,8 N·m ; 0,15 N·m | identiques | |

Réglage dans Isaac (arrêt depuis 2 m/s, inclinaison réelle max) :

| Réglage | Arrêt | Inclinaison max | Oscillations |
| --- | --- | --- | --- |
| poids du LQR (0,25 / 0,25), sans compensation du retard | 0,75 m | 29° | 0 |
| 0,15 / 0,3, sans compensation du retard | 0,70 m | 30° | 0 |
| 0,15 / 0,3 + compensation du retard (1 pas) | 0,71 m | 28° | 0 |
| compensation du retard 3 pas | — | instable | 7 à 8 |
| **0,15 / 0,3 + retard 1 pas + marge 0,04 rad (retenu)** | **0,74 m** | **26,0°** | **0** |

L'arrêt est proche de la limite physique : avec 26° au plus, la décélération maximale est
g·tan 26° = 4,8 m/s², soit 0,42 m pour freiner 2 m/s, plus le temps de basculer. Le LQR s'arrêtait en
0,57 m parce qu'il s'inclinait jusqu'à 34°, sans aucune limite.

## 7. Optimiseur : QP condensé résolu par ADMM

**Forme condensée.** En empilant les prédictions E = Φ e₀ + Γ Ũ (Φ : puissances de A_d, Γ : matrice de
Toeplitz des A_dⁱ B_d), le problème devient un QP en Ũ seul (4·N = 80 variables) :

$$
\min_{\tilde U}\ \tfrac12 \tilde U^{\mathsf T} H \tilde U + f^{\mathsf T}\tilde U,\qquad
H = \Gamma^{\mathsf T}\bar Q\,\Gamma + \bar R,\quad f = \Gamma^{\mathsf T}\bar Q\,\Phi\, e_0,\qquad
l \le G\,\tilde U \le u
$$

G = [I₈₀ ; lignes de Γ pour φ et θ] (120 contraintes). H et G ne dépendent que des réglages : ils sont
construits une fois. Seuls f, l et u changent à chaque pas.

**ADMM** (algorithme d'OSQP, Stellato et al. 2020), écrit avec Eigen, sans dépendance externe :

$$
\begin{aligned}
(H + \sigma I + \rho\, G^{\mathsf T}G)\,\tilde x &= \sigma x - f + G^{\mathsf T}(\rho z - y) \quad\text{(factorisation de Cholesky faite une fois)}\\
x &\leftarrow \alpha \tilde x + (1-\alpha)x,\qquad
z \leftarrow \Pi_{[l,u]}\big(\alpha G\tilde x + (1-\alpha)z + y/\rho\big),\qquad
y \leftarrow y + \rho\big(\alpha G\tilde x + (1-\alpha)z - z\big)
\end{aligned}
$$

ρ = 1, σ = 10⁻⁶, α = 1,6, tolérances 10⁻⁴, 1000 itérations au plus, démarrage à chaud sur la solution
du pas précédent. Pour bien converger : variables mises à l'échelle par les efforts max de Bryson, et
lignes de contrainte d'inclinaison normalisées.

**Temps de calcul** : 0,1 à 0,6 ms en moyenne, 7,6 ms au pire, pour un budget de 16,7 ms (60 Hz).
Quelques QP (24 sur 361 lors d'un freinage brutal) n'atteignent pas la tolérance en 1000 itérations ;
leur solution reste utilisable, la contrainte d'inclinaison restant tenue.

## 8. Validation

**Hors ligne** (`ros2 run mpc_controller mpc_check`, modèle non linéaire complet, RK4 à 600 Hz) :

| Scénario | Résultat |
| --- | --- |
| Perturbation roll 5°, vx 0,5 m/s | retour à vitesse nulle |
| Avant 2 m/s puis relâché | arrêt en 0,70 m, inclinaison 24° (contrainte du QP 23,5°) |
| Diagonale à fond 4 s | 2,00 m/s sur chaque axe, inclinaison 24,4° |
| Montée 1,5 s puis relâché | dépassement 1,5 cm |
| Yaw 2 s à 1 rad/s | cap final 2,000 rad |
| Masse sous-estimée de 7 % | 7 mm d'affaissement (LQR : 6,6 cm), d_z estimée −0,785 m/s² |
| Vent constant 1 N en x, 0,5 N en y | vitesse ramenée à 0 ; vent estimé 0,616 / 0,308 m/s² (vrai 0,617 / 0,309) |

**Dans Isaac Sim** (vérité terrain `/odom`), comparé au PID et au LQR :

| Essai | PID | LQR | MPC |
| --- | --- | --- | --- |
| Arrêt depuis 2 m/s | 0,74 m | 0,57 m | 0,74 m |
| Inclinaison max | 26° (limite `max_tilt`) | 34° (aucune limite) | 26° (contrainte respectée) |
| Oscillations au relâché | 0 | 0 | 0 |
| Dépassement montée / descente | 16 / 25 cm | 4 / 4 cm | 6 / 8 cm |
| Dérive en stationnaire (15 s) | < 0,001 m/s | ≈ 0,004 m/s | ≈ 0,005 m/s |
| Rejet d'une erreur de masse | intégrateur PI | intégrateur ξ | perturbation estimée (+ ξ) |
| Temps de calcul | ≈ 0 | ≈ 0 | 0,1 à 7,6 ms |

## 9. Limites

- Le modèle reste linéarisé au stationnaire ; d'où la marge de 2,3° sur l'inclinaison.
- Les perturbations sont estimées dans le repère du cap : un vent fixe dans le monde semble tourner
  quand le drone tourne, et l'estimation se réadapte en environ 1 s.
- Comme les autres contrôleurs, sans capteur de position le drone tient une vitesse nulle et non un point.
  Un choc (plafond à 30 m, parois à ±5 m du D6Joint) fausse la vitesse intégrée : poser le drone et le
  réarmer pour la remettre à zéro.
- Un retard surestimé (3 pas) rend la boucle instable : `delay_steps` doit correspondre au vrai retard.
