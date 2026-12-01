# Contrôleur LQR du drone Iris — modèle, linéarisation et réglage

Le contrôleur LQR (`src/lqr_controller`) remplace la cascade de PID par **un seul retour d'état**
u = −K·(x − x_ref), calculé à partir du modèle physique du drone linéarisé autour du vol stationnaire.
Comme le PID, il n'utilise **que l'IMU** ; `/odom` sert seulement à mesurer les performances.
L'interface de pilotage est identique (Z/S, flèches, Q/D, Espace, Échap).

## 1. Repères et paramètres

Repère **FLU** (x avant, y gauche, z haut), comme Isaac Sim et ROS.
φ = roll (> 0 : côté gauche monte), θ = pitch (> 0 : nez bas), ψ = yaw (> 0 : anti-horaire vu du dessus).
R(φ, θ, ψ) = Rz(ψ)·Ry(θ)·Rx(φ) est la rotation du repère drone vers le repère monde.

| Grandeur | Valeur | Origine |
| --- | --- | --- |
| masse m | 1,62 kg | mesurée en vol stationnaire |
| gravité g | 9,81 m/s² | Isaac Sim |
| inertie J = diag(Jx, Jy, Jz) | 0,029125 · 0,029125 · 0,055225 kg·m² | `iris.usd` |
| poussée d'un rotor | Fᵢ = kf·ωᵢ², kf = 8,54858·10⁻⁶ | Pegasus Simulator |
| couple de réaction | Mᵢ = km·ωᵢ²·sᵢ, km = 10⁻⁶, sᵢ = ±1 | Pegasus Simulator |

## 2. Modèle non linéaire (Newton-Euler)

**Translation (Newton), repère monde** — la poussée totale T est portée par l'axe z du drone :

$$
m\,\dot{\mathbf v} = R(\varphi,\theta,\psi)\begin{pmatrix}0\\0\\T\end{pmatrix} - \begin{pmatrix}0\\0\\mg\end{pmatrix},
\qquad \dot{\mathbf p} = \mathbf v
$$

En développant la troisième colonne de R :

$$
\dot v_x = \tfrac{T}{m}(\cos\varphi\sin\theta\cos\psi + \sin\varphi\sin\psi),\quad
\dot v_y = \tfrac{T}{m}(\cos\varphi\sin\theta\sin\psi - \sin\varphi\cos\psi),\quad
\dot v_z = \tfrac{T}{m}\cos\varphi\cos\theta - g
$$

**Rotation (Euler), repère drone** — ω = (p, q, r) mesuré par le gyroscope, τ = couples des rotors :

$$
J\,\dot{\boldsymbol\omega} + \boldsymbol\omega \times J\boldsymbol\omega = \boldsymbol\tau
$$

**Cinématique des angles d'Euler** (ZYX) :

$$
\begin{pmatrix}\dot\varphi\\\dot\theta\\\dot\psi\end{pmatrix} =
\begin{pmatrix}1 & \sin\varphi\tan\theta & \cos\varphi\tan\theta\\ 0 & \cos\varphi & -\sin\varphi\\ 0 & \sin\varphi/\cos\theta & \cos\varphi/\cos\theta\end{pmatrix}
\begin{pmatrix}p\\q\\r\end{pmatrix}
$$

**Forces et couples des rotors** (positions xᵢ, yᵢ des rotors dans le repère drone, c = km/kf) :

$$
T = \sum_i F_i,\quad \tau_x = \sum_i y_i F_i,\quad \tau_y = -\sum_i x_i F_i,\quad \tau_z = \sum_i c\,s_i F_i
$$

## 3. Linéarisation autour du vol stationnaire

Point d'équilibre : φ = θ = 0, ω = 0, T = m·g, ψ **quelconque**.
Pour que le modèle linéaire ne dépende pas du cap, les vitesses horizontales sont exprimées dans le
**repère du cap** (avant / gauche) :

$$
v_{av} = \cos\psi\,v_x + \sin\psi\,v_y, \qquad v_g = -\sin\psi\,v_x + \cos\psi\,v_y
$$

On pose T = m·g + δT et on garde les termes du premier ordre (sin a ≈ a, cos a ≈ 1, produits d'écarts
négligés ; le terme gyroscopique ω × Jω est d'ordre 2 et disparaît ; la matrice des angles d'Euler vaut I) :

$$
\dot v_{av} = g\,\theta,\quad \dot v_g = -g\,\varphi,\quad \dot v_z = \frac{\delta T}{m},\quad
\dot\varphi = p,\ \dot\theta = q,\ \dot\psi = r,\quad
\dot p = \frac{\tau_x}{J_x},\ \dot q = \frac{\tau_y}{J_y},\ \dot r = \frac{\tau_z}{J_z}
$$

Une **action intégrale** est ajoutée sur la vitesse verticale, pour absorber une erreur de masse ou de kf
(sinon le drone monterait ou descendrait lentement) : ξ̇ = v_z (dans la loi de commande : v_z − v_z,ref).

## 4. Représentation d'état

$$
\dot x = A x + B u, \qquad y = C x + D u, \qquad u = -K x
$$

État (10) et entrée (4) :

$$
x = \begin{pmatrix} v_{av} & v_g & v_z & \varphi & \theta & \psi & p & q & r & \xi \end{pmatrix}^{\mathsf T},
\qquad
u = \begin{pmatrix} \delta T & \tau_x & \tau_y & \tau_z \end{pmatrix}^{\mathsf T}
$$

$$
A = \begin{pmatrix}
0&0&0&0&g&0&0&0&0&0\\
0&0&0&-g&0&0&0&0&0&0\\
0&0&0&0&0&0&0&0&0&0\\
0&0&0&0&0&0&1&0&0&0\\
0&0&0&0&0&0&0&1&0&0\\
0&0&0&0&0&0&0&0&1&0\\
0&0&0&0&0&0&0&0&0&0\\
0&0&0&0&0&0&0&0&0&0\\
0&0&0&0&0&0&0&0&0&0\\
0&0&1&0&0&0&0&0&0&0
\end{pmatrix},
\qquad
B = \begin{pmatrix}
0&0&0&0\\ 0&0&0&0\\ 1/m&0&0&0\\ 0&0&0&0\\ 0&0&0&0\\ 0&0&0&0\\
0&1/J_x&0&0\\ 0&0&1/J_y&0\\ 0&0&0&1/J_z\\ 0&0&0&0
\end{pmatrix}
$$

Valeurs numériques : g = 9,81 ; 1/m = 0,6173 ; 1/Jx = 1/Jy = 34,33 ; 1/Jz = 18,11.

**Sorties** : C = I₁₀, D = 0. Tous les états sont disponibles à partir de l'IMU seule :
- φ, θ, ψ : orientation de l'IMU ;
- p, q, r : gyroscope ;
- v_av, v_g, v_z : estimateur de vitesse par intégration de l'accéléromètre (voir la documentation du PID,
  section 4 : intégration dans le repère du drone pour l'IMU d'Isaac) ;
- ξ : calculé par le contrôleur.

Le système se découple en quatre sous-systèmes : avant (v_av, θ, q, τy), latéral (v_g, φ, p, τx),
vertical (v_z, ξ, δT) et lacet (ψ, r, τz). Le LQR est pourtant calculé sur le système complet 10 × 4.

**Commandabilité** : chaque sous-système est une chaîne d'intégrateurs dont la dernière dérivée est
commandée directement (ex. v_av ← θ ← q ← τy), donc (A, B) est commandable.

## 5. Discrétisation et calcul de K

La commande tourne à la cadence de l'IMU, Δt = 1/60 s. Le modèle est discrétisé avec un bloqueur d'ordre
zéro, par l'exponentielle de matrice :

$$
\exp\!\left(\begin{pmatrix}A & B\\ 0 & 0\end{pmatrix}\Delta t\right) = \begin{pmatrix}A_d & B_d\\ 0 & I\end{pmatrix},
\qquad x_{k+1} = A_d x_k + B_d u_k
$$

K minimise le critère quadratique

$$
J = \sum_{k=0}^{\infty} \left( x_k^{\mathsf T} Q\, x_k + u_k^{\mathsf T} R\, u_k \right)
$$

et s'obtient par l'équation de Riccati discrète (DARE), résolue par itération au démarrage du nœud
(et à chaque `ros2 param set`) :

$$
P = Q + A_d^{\mathsf T} P A_d - A_d^{\mathsf T} P B_d \left(R + B_d^{\mathsf T} P B_d\right)^{-1} B_d^{\mathsf T} P A_d,
\qquad
K = \left(R + B_d^{\mathsf T} P B_d\right)^{-1} B_d^{\mathsf T} P A_d
$$

## 6. Choix de Q et R : règle de Bryson

Chaque poids est l'inverse du carré de l'écart (ou de l'effort) maximal acceptable :

$$
Q_{ii} = \frac{1}{x_{i,\max}^2}, \qquad R_{jj} = \frac{1}{u_{j,\max}^2}
$$

| Grandeur | Max acceptable | Poids | Paramètre |
| --- | --- | --- | --- |
| v_av, v_g | 0,25 m/s | Q = 16 | `bryson.v_h` |
| v_z | 0,3 m/s | Q = 11,1 | `bryson.v_z` |
| φ, θ | 0,25 rad | Q = 16 | `bryson.angle` |
| ψ | 0,1 rad | Q = 100 | `bryson.yaw` |
| p, q | 1,5 rad/s | Q = 0,44 | `bryson.rate_rp` |
| r | 1 rad/s | Q = 1 | `bryson.rate_yaw` |
| ξ | 0,3 m | Q = 11,1 | `bryson.xi` |
| δT | 6 N | R = 0,028 | `bryson.thrust` |
| τx, τy | 0,8 N·m | R = 1,56 | `bryson.tau_rp` |
| τz | 0,15 N·m | R = 44,4 | `bryson.tau_yaw` |

Les valeurs de départ (v_h = 0,5 m/s, angle = 0,15 rad) donnaient un drone stable mais mou (arrêt en
1,0 m). Réglage dans Isaac (banc `tune_test.py`, inclinaison max en degrés) :

| v_h (m/s) | angle (rad) | Arrêt depuis 2 m/s | Durée de l'arrêt | Inclinaison max | Oscillations |
| --- | --- | --- | --- | --- | --- |
| 0,5 | 0,15 | 1,00 m | 2 à 4 s | 18° | 0 |
| 0,3 | 0,2 | 0,67 m | 1 à 4 s | 29° | 0 |
| **0,25** | **0,25** | **0,57 m** | **0,7 s** | **34°** | **0** |
| 0,15 | 0,3 | 0,47 m | 0,4 s | 45° | 1 (rebond 0,11 m/s) |

Gain obtenu (ligne retenue) :

```
K =  dT    [   0      0   19.46   0      0      0     0      0      0     17.9 ]
     tau_x [   0   -2.498   0    6.503   0      0   0.7356   0      0      0   ]
     tau_y [ 2.498    0     0     0    6.503    0     0    0.7356   0      0   ]
     tau_z [   0      0     0     0      0    1.405   0      0    0.4182   0   ]
```

Pôles discrets en boucle fermée : |λ| ∈ [0,747 ; 0,983], tous < 1 → **stable**.

## 7. Loi de commande complète

À chaque message IMU :

1. **Référence** issue des sticks (comme le PID) : v_av,ref = 2·s_av, v_g,ref = 2·s_g (m/s),
   v_z,ref = 1,5·s_gaz, r_ref = 1·s_yaw ; ψ_ref suit ψ pendant Q/D puis est figé (le drone garde son cap) ;
   tout relâché → x_ref = 0 : vol stationnaire.
2. **Erreur** e = x − x_ref, avec le cap ramené dans [−π, π] et les erreurs de vitesse écrêtées à ±1,5 m/s
   (limite l'inclinaison demandée lors des grands écarts). L'intégrale ξ est gelée pendant Z/S.
3. **Retour d'état** u = −K·e.
4. **Compensation de l'inclinaison** (non linéaire, hors LQR) : T = (m·g + δT) / max(0,5 ; cos φ·cos θ).
5. **Mixer** : forces des rotors F = A⁻¹·(T, τx, τy, τz), saturées avec priorité à l'attitude,
   puis ωᵢ = √(Fᵢ/kf) publiées sur `/quadrotor/rotors_cmd`.

## 8. Validation

**Hors ligne** (`ros2 run lqr_controller lqr_check`) : affiche toutes les matrices, K et les pôles, puis
simule le **modèle non linéaire** complet (RK4 à 600 Hz, mixer saturé) commandé à 60 Hz :

| Scénario | Résultat simulé |
| --- | --- |
| Perturbation roll 5°, vx 0,5 m/s | retour à vitesse nulle, inclinaison max 8,9° |
| Avant 2 m/s puis relâché | arrêt en 0,56 m |
| Montée 1,5 s puis relâché | dépassement < 1 cm |
| Yaw 2 s à 1 rad/s | cap final 2,000 rad |
| Masse sous-estimée de 7 % | 6,6 cm d'affaissement puis tenue (action intégrale) |

**Dans Isaac Sim** (vérité terrain `/odom`, IMU seule pour la commande), comparé au PID :

| Essai | LQR | PID |
| --- | --- | --- |
| Arrêt depuis 2 m/s | 0,57 m en 0,7 s | 0,74 m en 0,85 s |
| Oscillations au relâché | 0 | 0 |
| Inclinaison max | 34° | 26° (limite `max_tilt`) |
| Dépassement en montée / descente | 4 cm / 4 cm | 16 cm / 25 cm |
| Dérive en stationnaire | ≈ 0,004 m/s | < 0,001 m/s |
| Erreur de l'estimateur de vitesse | ≤ 0,06 m/s | ≤ 0,06 m/s |

L'arrêt prévu hors ligne (0,56 m) et mesuré dans Isaac (0,57 m) concordent : le modèle linéarisé décrit
bien le drone simulé.

## 9. Limites

- Le modèle est linéarisé au stationnaire : au-delà d'environ 30° d'inclinaison, sin θ ≈ θ devient faux
  (8 % d'erreur à 35°). La compensation 1/(cos φ·cos θ) et l'écrêtage des erreurs de vitesse limitent l'effet.
- Le LQR ne connaît pas les saturations des moteurs (contrairement à un MPC) : elles sont gérées après coup
  par le mixer.
- Comme pour le PID, sans capteur de position, le drone tient une vitesse nulle et non un point fixe.
