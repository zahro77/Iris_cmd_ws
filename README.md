# Iris Drone Control — Isaac Sim + ROS 2, from scratch

Commande d'un quadrirotor **Iris** simulé dans **NVIDIA Isaac Sim 4.5**, écrite entièrement à la main en
**ROS 2 Humble / C++** : sans PX4, sans ArduPilot, sans contrôleur de vol existant.
Le drone n'embarque qu'**une IMU** (gyroscope + accéléromètre) et se pilote **au clavier comme avec une
radiocommande**. Quatre lois de commande interchangeables sont implémentées et comparées :
**PID en cascade**, **LQR**, **MPC** (commande prédictive sous contraintes) et **Takagi-Sugeno**
(commande floue multimodèle, gains par LMI), cette dernière avec un **mode acrobatique**.

> **État actuel** : PID, LQR, MPC et Takagi-Sugeno fonctionnels et validés dans Isaac Sim. Le drone décolle, se déplace,
> tourne, et reste en vol stationnaire dès qu'on relâche les touches, uniquement à partir de l'IMU.
>
> C'est mon premier projet de développement sur Isaac Sim. Il est ouvert et va continuer : perception
> (caméra, lidar, SLAM) et intégration de PX4.

![Architecture](doc/images/architecture.png)

---

## Sommaire

1. [Points clés](#points-clés)
2. [Démarrage rapide](#démarrage-rapide)
3. [Prérequis et installation](#prérequis-et-installation)
4. [Lancer la simulation et voler](#lancer-la-simulation-et-voler)
5. [Pilotage au clavier](#pilotage-au-clavier)
6. [Les quatre contrôleurs](#les-quatre-contrôleurs)
7. [Estimation à partir de la seule IMU](#estimation-à-partir-de-la-seule-imu)
8. [Résultats comparés](#résultats-comparés)
9. [Outils de vérification et de test](#outils-de-vérification-et-de-test)
10. [Structure du dépôt](#structure-du-dépôt)
11. [Documentation](#documentation)
12. [Feuille de route](#feuille-de-route)
13. [Limites connues](#limites-connues)
14. [Crédits et licence](#crédits-et-licence)

---

## Points clés

- **Simulation physique** : modèle 3D Iris issu de [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator).
  Un Action Graph Isaac Sim publie l'IMU sur ROS 2, reçoit la vitesse des 4 rotors et applique la poussée
  F = k<sub>f</sub>·ω² sur chaque rotor et le couple de lacet sur le drone.
- **IMU seule** : la commande n'utilise que l'orientation, le gyroscope et l'accéléromètre. L'odométrie
  d'Isaac (`/odom`) n'est utilisée que par les outils de test, comme vérité terrain.
- **Quatre contrôleurs, une seule interface** : mêmes topics, même télécommande ; on passe de l'un à l'autre
  sans toucher à la simulation.
- **Modèle physique explicite** : équations de Newton-Euler, linéarisation au vol stationnaire,
  représentation d'état ẋ = Ax + Bu, y = Cx + Du.
- **Commande non linéaire Takagi-Sugeno** : 441 modèles locaux (grille de 6°, jusqu'à ±60°), gains par
  LMI (CVXPY), stabilité de Lyapunov vérifiée, mode acrobatique jusqu'à 55°.
- **Sans dépendance lourde en vol** : Riccati, filtre de Kalman, QP (ADMM) et loi TS écrits avec Eigen.
- **Vérifié hors ligne et dans Isaac** : outils de simulation du modèle non linéaire, banc de mesure
  automatique, enregistreur de vol.

## Démarrage rapide

```bash
# 1. compiler
cd ~/iris_cmd_ws && source /opt/ros/humble/setup.bash
colcon build && source install/setup.bash

# 2. Isaac Sim : ouvrir iris_p.usd puis Play (voir plus bas)

# 3. un contrôleur au choix
ros2 launch mpc_controller mpc.launch.py        # ou pid_controller / lqr_controller / ts_controller

# 4. la télécommande (autre terminal) : Espace pour armer, Z pour décoller
ros2 run pid_controller drone_teleop.py
```

## Prérequis et installation

| Logiciel | Version testée |
| --- | --- |
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| NVIDIA Isaac Sim | 4.5.0, extension *ROS 2 Bridge* activée |
| GPU | NVIDIA RTX (testé sur RTX 5060 Laptop) |
| C++ | C++17, Eigen 3.4 (`libeigen3-dev`) |
| Python | 3.10 avec `tkinter` (`sudo apt install python3-tk`) |
| CVXPY *(seulement pour recalculer les gains TS)* | `pip install --user cvxpy "numpy<2"` |

```bash
git clone https://github.com/zahro77/Iris_cmd_ws.git ~/iris_cmd_ws
cd ~/iris_cmd_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select pid_controller lqr_controller mpc_controller ts_controller
source install/setup.bash
```

> `mpc_controller` et `ts_controller` dépendent de la bibliothèque de `lqr_controller` (même modèle) :
> `colcon` les compile dans le bon ordre. Les gains TS sont fournis dans le dépôt ; CVXPY n'est
> nécessaire que pour les recalculer.

## Lancer la simulation et voler

Il faut **trois terminaux** : la simulation, **un** contrôleur, la télécommande.

### Terminal 1 — Isaac Sim

```bash
source /opt/ros/humble/setup.bash
~/isaacsim-4.5/isaac-sim.sh
```

Dans Isaac Sim : `File > Open` → `~/iris_cmd_ws/iris_p.usd`, puis **Play** (▶). Vérifier les topics :

```bash
ros2 topic list    # doit afficher /clock /imu /odom /quadrotor/rotors_cmd
```

### Terminal 2 — un contrôleur au choix

```bash
cd ~/iris_cmd_ws && source install/setup.bash
```

| Contrôleur | Commande de lancement | Fichier de réglages |
| --- | --- | --- |
| **PID en cascade** | `ros2 launch pid_controller controller.launch.py` | [`pid_params.yaml`](src/pid_controller/config/pid_params.yaml) |
| **LQR** | `ros2 launch lqr_controller lqr.launch.py` | [`lqr_params.yaml`](src/lqr_controller/config/lqr_params.yaml) |
| **MPC** | `ros2 launch mpc_controller mpc.launch.py` | [`mpc_params.yaml`](src/mpc_controller/config/mpc_params.yaml) |
| **Takagi-Sugeno** (+ mode acro) | `ros2 launch ts_controller ts.launch.py` | [`ts_params.yaml`](src/ts_controller/config/ts_params.yaml) |

Un seul contrôleur à la fois (ils publient tous sur `/quadrotor/rotors_cmd`). Pour changer : `Ctrl+C`, puis
lancer l'autre. Il est conseillé de poser le drone avant.

### Terminal 3 — télécommande

```bash
cd ~/iris_cmd_ws && source install/setup.bash
ros2 run pid_controller drone_teleop.py
```

Une petite fenêtre s'ouvre : **cliquer dessus** pour qu'elle reçoive le clavier. La même télécommande sert
aux quatre contrôleurs.

### Réglage en vol

Tous les paramètres se modifient sans redémarrer (le LQR recalcule K, le MPC reconstruit son QP) :

```bash
ros2 param set /drone_controller brake.kp 3.0        # PID : freinage horizontal
ros2 param set /drone_controller bryson.v_h 0.25     # LQR / MPC : écart de vitesse acceptable (m/s)
ros2 param set /drone_controller max_tilt 0.45       # PID / MPC : inclinaison max (rad)
ros2 param list /drone_controller                    # tous les paramètres du contrôleur actif
```

## Pilotage au clavier

| Touche | Action |
| --- | --- |
| `Espace` | armer / désarmer les moteurs |
| `Échap` | couper les moteurs (arrêt d'urgence) |
| `Z` / `S` | monter / descendre (1,5 m/s) — `Z` fait décoller |
| `↑` / `↓` | avancer / reculer (jusqu'à 2 m/s, dans le cap du drone) |
| `←` / `→` | aller à gauche / à droite (jusqu'à 2 m/s) |
| `Q` / `D` | tourner à gauche / à droite (1 rad/s) |
| `A` | mode **normal** ↔ mode **acro** (contrôleur Takagi-Sugeno uniquement) : en acro, les flèches commandent l'**angle** (jusqu'à 55°) |
| *aucune touche* | le drone se remet à plat, freine et reste en vol stationnaire |

- **Décollage** : `Espace` (armer, hélices au ralenti) puis `Z`.
- **Atterrissage** : maintenir `S` jusqu'au sol ; le contrôleur détecte qu'il est posé et repasse au ralenti.
- **Sécurité** : sans commande pendant 0,5 s, les sticks reviennent au neutre (vol stationnaire).
- La scène limite le drone (D6Joint) à **±5 m en x et y** et **30 m en z**.

## Les quatre contrôleurs

Les quatre partagent la même entrée (IMU + sticks), le même estimateur de vitesse et le même mixer
(répartition exacte de la poussée et des couples sur les 4 rotors, ω<sub>i</sub> = √(F<sub>i</sub>/k<sub>f</sub>)).
Ce qui change, c'est la loi qui calcule la poussée et les couples.

### PID en cascade — `pid_controller`

Quatre boucles imbriquées : vitesse → angle → vitesse angulaire → couple, plus une boucle verticale PI.
L'inclinaison est écrêtée à 26°. Simple, robuste, réglage boucle par boucle.

![Schéma bloc du PID](doc/images/schema_pid.png)

### LQR — `lqr_controller`

Un **retour d'état unique** u = −K·(x − x<sub>ref</sub>) remplace la cascade.

- Modèle de **Newton-Euler** linéarisé autour du vol stationnaire.
- **Représentation d'état** à 10 états : vitesses, angles, vitesses angulaires et intégrale de v<sub>z</sub>.
- **4 entrées** : poussée et 3 couples.
- **Discrétisation** exacte à 60 Hz.
- **Calcul de K** par l'équation de **Riccati discrète**, avec Q et R choisis par la **règle de Bryson**.

![Schéma bloc du LQR](doc/images/schema_lqr.png)

### MPC — `mpc_controller`

**Même modèle et même représentation d'état que le LQR**, auxquels le MPC ajoute :

- **des contraintes garanties** : inclinaison ≤ 26° sur tout l'horizon, poussée et couples bornés ;
- **une anticipation** : un QP condensé sur un horizon de 1 s (20 pas de 0,05 s), résolu à chaque pas par
  **ADMM** (algorithme d'OSQP), en 0,1 à 0,6 ms en moyenne ;
- **un estimateur** : un filtre de Kalman qui estime aussi les **perturbations** (vent, erreur de masse),
  pour viser le bon équilibre sans erreur statique. On parle de MPC *offset-free* ;
- **la stabilité** : le coût terminal est la solution de Riccati du LQR ;
- **la compensation du retard** d'actionnement.

![Schéma bloc du MPC](doc/images/schema_mpc.png)

### Takagi-Sugeno — `ts_controller`

Commande **non linéaire** par multimodèle (modèles flous de Takagi-Sugeno) :

- le modèle de Newton-Euler est écrit sous forme **à coefficients dépendant des angles**, puis évalué sur une
  **grille de 6°** : 441 modèles linéaires locaux jusqu'à ±60° en acro, 121 jusqu'à ±30° en mode normal ;
- **fonctions d'appartenance** triangulaires : le modèle centré sur 6° domine sur [3°, 9°], etc. ; au plus 4
  modèles actifs à la fois, pondérés selon les angles mesurés par l'IMU ;
- gains calculés hors ligne par **LMI** (loi PDC, Lyapunov quadratique, coût garanti), résolues avec
  CVXPY ; chaque LMI est vérifiée a posteriori ;
- compensations exactes de la poussée (1/cos φ cos θ) et du terme gyroscopique ω × Jω ;
- **mode acro** (touche `A`) : manœuvres jusqu'à 55° ; au relâchement, le drone se remet à plat, freine et
  reste stationnaire.

```bash
ros2 run ts_controller ts_check          # vérification hors ligne : grands angles, Lyapunov, comparaison
ros2 topic echo /ts/diagnostics          # mode, modèle dominant, poids, V(x) de Lyapunov
```

## Estimation à partir de la seule IMU

Les angles et les vitesses angulaires sont lus directement sur l'IMU. Les **vitesses** sont estimées en
intégrant l'accéléromètre. Particularité découverte en test : l'IMU d'Isaac dérive la vitesse exprimée dans
le repère du drone. Le contrôleur intègre donc dans ce repère (`isaac_imu_fix: true`), ce qui fait passer
l'erreur verticale de 12 m/s à 0,004 m/s sur un vol de 52 s.

Le MPC ajoute un **filtre de Kalman stationnaire à état augmenté** : 9 états physiques et 3 perturbations,
soit un gain de dimension 12 × 9.

![Schéma bloc de l'estimation](doc/images/schema_estimation.png)

## Résultats comparés

Mesurés dans Isaac Sim, avec `/odom` comme vérité terrain. La commande n'utilise que l'IMU.

| Essai | PID en cascade | LQR | MPC |
| --- | --- | --- | --- |
| Arrêt depuis 2 m/s, touche relâchée | 0,74 m en 0,85 s | **0,57 m** en 0,7 s | 0,74 m |
| Inclinaison max | 26° (écrêtage) | 34° (aucune limite) | **26° (contrainte garantie)** |
| Oscillations au relâché | 0 | 0 | 0 |
| Dépassement montée / descente | 16 cm / 25 cm | **4 cm / 4 cm** | 6 cm / 8 cm |
| Dérive en vol stationnaire | **< 0,001 m/s** | ≈ 0,004 m/s | ≈ 0,005 m/s |
| Masse sous-estimée de 7 % (simulation) | — | 6,6 cm d'affaissement | **7 mm** |
| Vent constant (simulation) | — | — | **estimé et compensé** |
| Temps de calcul par pas | ≈ 0 | ≈ 0 | 0,1 à 7,6 ms |

![Inclinaison LQR et MPC](doc/images/inclinaison_lqr_mpc.png)

Pour résumer :
- le **LQR** s'arrête le plus vite parce qu'il s'incline sans limite ;
- le **MPC** tient sa contrainte d'inclinaison et rejette les perturbations constantes, au prix d'une
  optimisation à chaque pas ;
- le **PID** reste le plus simple et le plus stable en vol stationnaire ;
- le **Takagi-Sugeno** est le seul à garantir la stabilité (LMI) jusqu'à ±60° et permet le **mode acro** :
  dans Isaac, impulsions à 25-46° puis relâchement sans dépassement, altitude tenue à ±15 cm.

## Outils de vérification et de test

**Vérification hors ligne** (sans Isaac Sim). Ces outils affichent les matrices du modèle, les gains et les
pôles, puis simulent le **modèle non linéaire complet** commandé par le contrôleur :

```bash
ros2 run lqr_controller lqr_check     # A, B, C, D, Ad, Bd, Q, R, K, pôles, 5 scénarios
ros2 run mpc_controller mpc_check     # + gain de Kalman, vent, erreur de masse, temps de calcul du QP
ros2 run ts_controller ts_check       # TS : manœuvres jusqu'à 55°, décroissance de Lyapunov, 1 modèle vs TS
```

**Diagnostics du MPC en vol** :

```bash
ros2 topic echo /mpc/diagnostics      # temps QP (ms), itérations, inclinaison prévue, perturbations estimées
```

**Enregistrer un vol piloté**, pour l'analyser ensuite. Le fichier contient les commandes, l'IMU, l'odom,
l'état du contrôleur et les moteurs :

```bash
python3 src/pid_controller/scripts/flight_recorder.py logs/vol1.csv 180
```

**Banc de réglage automatique**. Il mesure le dépassement, la distance d'arrêt, les oscillations et la dérive.
Lancez le contrôleur sur un topic de test pour que la télécommande n'interfère pas, puis faites décoller le drone :

```bash
# remplacer lqr_controller / lqr_controller_node / lqr_params.yaml par la variante pid ou mpc
ros2 run lqr_controller lqr_controller_node --ros-args \
  --params-file install/lqr_controller/share/lqr_controller/config/lqr_params.yaml \
  -r __node:=drone_controller -r /cmd_vel:=/test/cmd_vel

# séquence scriptée : "durée,avant,gauche,gaz,lacet" ; ici réarmement, 1 s au sol, 2 s de montée
CMD_TOPIC=/test/cmd_vel python3 src/pid_controller/scripts/seq_test.py logs/decollage.csv \
  rearm "1,0,0,0,0" "2,0,0,1,0" "3,0,0,0,0"

# mesure (avec, en option, des paramètres à tester)
python3 src/pid_controller/scripts/tune_test.py "bryson.v_h=0.15,bryson.angle=0.3"
```

## Structure du dépôt

```
iris_cmd_ws/
├── iris_p.usd                     # scène Isaac Sim : sol, drone, limites D6Joint, Action Graph (IMU, odom, ROS 2)
├── iris.usd                       # modèle 3D du drone Iris (Pegasus Simulator)
├── isaac/
│   └── rotor_script_node.py       # Script Node : poussée des rotors + vitesse d'affichage des hélices
├── doc/
│   ├── rapport_technique_LQR_MPC.pdf
│   ├── systeme_controle_iris_imu_PID.pdf
│   ├── lqr_model.md, mpc_model.md
│   ├── images/                    # schémas du README
│   └── tools/                     # générateur du rapport PDF et des schémas
└── src/
    ├── pid_controller/            # PID en cascade
    │   ├── src/                   #   nœud, cascade, PID
    │   ├── config/pid_params.yaml
    │   ├── launch/controller.launch.py
    │   └── scripts/               #   télécommande + enregistreur + outils de test
    ├── lqr_controller/            # LQR
    │   ├── src/                   #   modèle, Riccati, loi de commande, nœud, lqr_check
    │   ├── config/lqr_params.yaml
    │   └── launch/lqr.launch.py
    ├── mpc_controller/            # MPC
    │   ├── src/                   #   Kalman, QP par ADMM, MPC, nœud, mpc_check
    │   ├── config/mpc_params.yaml
    │   └── launch/mpc.launch.py
    └── ts_controller/             # Takagi-Sugeno + mode acro
        ├── ts_design/             #   modèles locaux et synthèse LMI (Python, CVXPY)
        ├── src/                   #   loi floue, nœud, ts_check
        ├── config/                #   ts_params.yaml + gains LMI (ts_gains_*.txt)
        └── launch/ts.launch.py
```

**Topics ROS 2**

| Topic | Type | Sens | Rôle |
| --- | --- | --- | --- |
| `/imu` | `sensor_msgs/Imu` | Isaac → contrôleur | seule mesure de la commande (60 Hz) |
| `/cmd_vel` | `geometry_msgs/Twist` | télécommande → contrôleur | sticks dans [−1, 1] |
| `/drone/arm` | `std_msgs/Bool` | télécommande → contrôleur | armer / désarmer |
| `/quadrotor/rotors_cmd` | `std_msgs/Float64MultiArray` | contrôleur → Isaac | vitesses des 4 rotors (rad/s) |
| `/drone/state` | `std_msgs/Float64MultiArray` | contrôleur → outils | vitesse estimée, angles, poussée, en vol |
| `/mpc/diagnostics` | `std_msgs/Float64MultiArray` | MPC → outils | temps QP, itérations, inclinaison prévue, perturbations |
| `/drone/mode` | `std_msgs/String` | télécommande → TS | « normal » ou « acro » |
| `/ts/diagnostics` | `std_msgs/Float64MultiArray` | TS → outils | mode, modèle dominant, poids, V(x) |
| `/odom` | `nav_msgs/Odometry` | Isaac → outils de test | vérité terrain, jamais utilisée par la commande |

## Documentation

| Document | Contenu |
| --- | --- |
| [`doc/rapport_technique_LQR_MPC.pdf`](doc/rapport_technique_LQR_MPC.pdf) | rapport détaillé (24 p.) : Newton-Euler, linéarisation, représentation d'état, Riccati, Q/R par Bryson, MPC, ADMM, filtre de Kalman, schémas bloc, validation |
| [`doc/systeme_controle_iris_imu_PID.pdf`](doc/systeme_controle_iris_imu_PID.pdf) | système de contrôle PID : modèle, boucles, interface, limites |
| [`doc/lqr_model.md`](doc/lqr_model.md) | résumé du LQR |
| [`doc/mpc_model.md`](doc/mpc_model.md) | résumé du MPC |
| [`doc/ts_model.md`](doc/ts_model.md) | Takagi-Sugeno : modèles locaux, LMI, mode acro, validation |

Le rapport se régénère après une modification du code ou des réglages. Les matrices et les gains sont
recalculés à partir du modèle, et la génération ne demande pas LaTeX :

```bash
python3 doc/tools/build_rapport.py
```

## Feuille de route

**Contrôle**
- [x] PID en cascade, mixer exact, estimation de vitesse par IMU seule
- [x] LQR : Newton-Euler linéarisé, Riccati discret, Q et R par la règle de Bryson
- [x] MPC : contraintes d'inclinaison et d'actionneurs, Kalman à perturbations, QP par ADMM
- [x] Takagi-Sugeno : 441 modèles locaux, gains LMI (PDC, Lyapunov quadratique), mode acrobatique
- [ ] Takagi-Sugeno non quadratique (Lyapunov floue) : implémenté, à résoudre avec MOSEK ou plus de mémoire

**Perception**
- [ ] Caméra embarquée
- [ ] Lidar
- [ ] SLAM et cartographie

**Intégration**
- [ ] PX4 sur le drone (SITL avec Isaac Sim)

## Limites connues

- **IMU seule** : sans capteur de position (baromètre, flux optique, GPS), le drone tient une **vitesse
  nulle**, pas un point fixe. Il dérive très lentement, de quelques millimètres par seconde.
- **Chocs** : un choc contre une limite de la scène (plafond à 30 m, parois à ±5 m) n'est pas vu par l'IMU à
  60 Hz, et l'estimation de vitesse est alors faussée. Pour la remettre à zéro, posez le drone avec `S`,
  puis faites `Espace` deux fois.
- **Linéarisation** (LQR, MPC) : elle est faite autour du vol stationnaire et devient moins précise au-delà
  d'environ 30° d'inclinaison.
- **Passage sur un vrai drone** :
  - mettre `isaac_imu_fix: false` ;
  - ajouter un estimateur d'attitude ;
  - activer `vel_leak_tau` ;
  - mesurer la masse et k<sub>f</sub> ;
  - régler les bruits du filtre de Kalman sur l'IMU réelle.

## Crédits et licence

- Modèle 3D du drone Iris et coefficients des rotors : [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator)
  (BSD 3-Clause). Voir [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).
- Simulation : [NVIDIA Isaac Sim](https://developer.nvidia.com/isaac/sim).
- Algorithme ADMM : d'après OSQP (Stellato et al., 2020), réimplémenté avec Eigen.
- Code de ce dépôt : licence [MIT](LICENSE).
