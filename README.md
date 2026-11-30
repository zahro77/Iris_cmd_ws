# Iris Drone Control — Isaac Sim + ROS 2, from scratch

Contrôle d'un quadrirotor **Iris** simulé dans **NVIDIA Isaac Sim 4.5**, écrit entièrement à la main en
**ROS 2 Humble** : sans PX4, sans ArduPilot, sans contrôleur de vol existant. Le drone n'embarque
qu'**une IMU** (gyroscope + accéléromètre) et se pilote au clavier comme avec une radiocommande.

C'est mon premier projet de développement sur Isaac Sim. Il est ouvert et va grandir : d'abord des
contrôleurs de plus en plus avancés (PID → LQR → MPC → Takagi-Sugeno), puis la perception
(caméra, lidar, SLAM) et l'intégration de PX4.

> État actuel : **contrôleur PID en cascade fonctionnel**. Le drone décolle, se déplace, tourne et
> reste en vol stationnaire quand on relâche les touches, uniquement à partir de l'IMU.

---

## Sommaire

- [Principe](#principe)
- [Architecture](#architecture)
- [Structure du dépôt](#structure-du-dépôt)
- [Prérequis](#prérequis)
- [Installation](#installation)
- [Lancement](#lancement)
- [Pilotage au clavier](#pilotage-au-clavier)
- [Outils de test et d'analyse](#outils-de-test-et-danalyse)
- [Résultats](#résultats)
- [Feuille de route](#feuille-de-route)
- [Crédits et licence](#crédits-et-licence)

---

## Principe

- **Simulation** : le modèle 3D du drone Iris vient de [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator).
  Dans Isaac Sim, un Action Graph publie l'IMU sur ROS 2, reçoit la vitesse des 4 rotors et applique
  les forces de poussée (F = kf·ω²) et le couple de lacet sur le drone.
- **Capteur unique** : une IMU (orientation, vitesse angulaire, accélération). L'odométrie d'Isaac est
  publiée mais **n'est jamais utilisée par le contrôleur** : elle sert uniquement à mesurer les performances.
- **Contrôleur** (C++) : estimation de la vitesse par intégration de l'accéléromètre, puis cascade de
  boucles : vitesse → angle → vitesse angulaire → couple, et une boucle verticale vitesse → poussée.
  Un mixer exact (matrice d'allocation inversée) répartit poussée et couples sur les 4 rotors.
- **Pilotage** : les touches commandent des vitesses désirées. Toutes touches relâchées, le drone se
  remet à plat, freine et reste stationnaire.

La documentation complète (équations, schémas bloc, réglages, limites) est dans [`doc/`](doc/).

## Architecture

```
 ┌──────────────┐  /cmd_vel, /drone/arm   ┌──────────────────────┐  /quadrotor/rotors_cmd  ┌─────────────────┐
 │ Télécommande │ ──────────────────────▶ │      Contrôleur      │ ──────────────────────▶ │    Isaac Sim    │
 │ (clavier, Tk)│                         │ cascade_controller_  │                         │  iris_p.usd     │
 └──────────────┘                         │ node (C++, 60 Hz)    │ ◀────────────────────── │  Action Graph   │
                                          └──────────┬───────────┘          /imu           └────────┬────────┘
                                                     │ /drone/state                                 │ /odom (tests seulement)
                                                     ▼                                              ▼
                                               outils de test / analyse  ◀───────────────────────────┘
```

Boucles de commande :

```
 sticks ─▶ vitesse désirée ─▶ [boucle vitesse P] ─▶ angle désiré ─▶ [boucle angle P] ─▶ vitesse angulaire désirée
                                    ▲                                     ▲                         │
                         vitesse estimée (IMU)                     angles (IMU)                      ▼
                                                                          gyro (IMU) ─▶ [boucle vitesse angulaire PID] ─▶ couples τ
 gaz ─▶ [boucle verticale PI] ─▶ poussée T ─────────────────────────────────────────────────────────┐   │
                                                                                                     ▼   ▼
                                                                         [mixer F = A⁻¹·(T, τ), ω = √(F/kf)] ─▶ rotors
```

## Structure du dépôt

```
iris_cmd_ws/
├── iris_p.usd                  # scène Isaac Sim : sol, drone, Action Graph (IMU, odom, ROS 2, forces)
├── iris.usd                    # modèle 3D du drone Iris (Pegasus Simulator)
├── isaac/
│   └── rotor_script_node.py    # code du Script Node de l'Action Graph (forces + rotation des hélices)
├── doc/                        # documentation technique (PDF)
└── src/
    ├── pid_controller/         # ✅ contrôleur PID en cascade (fonctionnel)
    │   ├── src/                #   nœud ROS 2, cascade, PID
    │   ├── include/
    │   ├── config/pid_params.yaml   # tous les gains et réglages
    │   ├── launch/controller.launch.py
    │   └── scripts/            #   télécommande clavier + outils de test
    ├── lqr_controller/         # 🚧 à venir
    └── mpc_controller/         # 🚧 à venir
```

## Prérequis

| Logiciel | Version testée |
| --- | --- |
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| NVIDIA Isaac Sim | 4.5.0 (extension ROS 2 Bridge activée) |
| GPU | NVIDIA RTX (testé sur RTX 5060 Laptop) |
| Python | 3.10 avec `tkinter` (`sudo apt install python3-tk`) |

## Installation

```bash
# 1. Cloner le dépôt
git clone https://github.com/<ton-utilisateur>/iris_cmd_ws.git ~/iris_cmd_ws
cd ~/iris_cmd_ws

# 2. Dépendances ROS 2
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# 3. Compilation
colcon build --packages-select pid_controller
source install/setup.bash
```

## Lancement

Il faut **trois terminaux** : la simulation, le contrôleur et la télécommande.

**Terminal 1 — Isaac Sim**

```bash
source /opt/ros/humble/setup.bash
~/isaacsim-4.5/isaac-sim.sh
```

Dans Isaac Sim : `File > Open` → `~/iris_cmd_ws/iris_p.usd`, puis **Play** (▶).
Vérifier que les topics arrivent :

```bash
ros2 topic list    # doit afficher /clock /imu /odom /quadrotor/rotors_cmd
```

**Terminal 2 — Contrôleur**

```bash
cd ~/iris_cmd_ws && source install/setup.bash
ros2 launch pid_controller controller.launch.py
```

**Terminal 3 — Télécommande**

```bash
cd ~/iris_cmd_ws && source install/setup.bash
ros2 run pid_controller drone_teleop.py
```

Une petite fenêtre s'ouvre : cliquer dessus pour qu'elle reçoive le clavier.

## Pilotage au clavier

| Touche | Action |
| --- | --- |
| `Espace` | armer / désarmer les moteurs |
| `Échap` | couper les moteurs (arrêt d'urgence) |
| `Z` / `S` | monter / descendre (1,5 m/s) — `Z` fait décoller |
| `↑` / `↓` | avancer / reculer (jusqu'à 2 m/s) |
| `←` / `→` | aller à gauche / à droite (jusqu'à 2 m/s) |
| `Q` / `D` | tourner à gauche / à droite (1 rad/s) |
| *aucune touche* | le drone se remet à plat, freine et reste stationnaire |

Atterrissage : maintenir `S` jusqu'au sol ; le contrôleur détecte qu'il est posé et repasse au ralenti.

Les gains se modifient en vol, sans redémarrer :

```bash
ros2 param set /drone_controller brake.kp 3.0
ros2 param set /drone_controller max_tilt 0.45
```

## Outils de test et d'analyse

Ces scripts utilisent `/odom` comme vérité terrain, uniquement pour mesurer.

```bash
# Enregistrer un vol piloté (commandes, IMU, odom, état du contrôleur, moteurs) pendant 180 s
python3 src/pid_controller/scripts/flight_recorder.py logs/vol1.csv 180

# Banc de réglage automatique : créneaux de stick, mesure du dépassement, de l'arrêt et de la dérive
# (le drone doit être en vol ; le contrôleur écoute alors /test/cmd_vel)
ros2 run pid_controller cascade_controller_node --ros-args \
  --params-file install/pid_controller/share/pid_controller/config/pid_params.yaml \
  -r __node:=drone_controller -r /cmd_vel:=/test/cmd_vel
python3 src/pid_controller/scripts/tune_test.py "angle.kp=7.0,rate_rp.kp=24.0"

# Séquence de commandes scriptée
CMD_TOPIC=/test/cmd_vel python3 src/pid_controller/scripts/seq_test.py logs/test.csv \
  "2,0,0,1,0" "5,0,0,0,0" "1,1,0,0,0" "5,0,0,0,0"
```

## Résultats

Mesurés dans Isaac Sim avec `/odom`, contrôleur PID final :

| Essai | Résultat |
| --- | --- |
| Vol stationnaire, touches relâchées | dérive < 0,001 m/s sur x, y, z |
| Arrêt depuis 2 m/s | 0,74 m en 0,85 s, sans rebond ni oscillation |
| Dépassement d'inclinaison | +1 % |
| Erreur de vitesse estimée par l'IMU | ≤ 0,06 m/s en manœuvre |
| Rotation 2 s à 1 rad/s | cap 1,00 rad, tenu ensuite |

Point notable : l'IMU d'Isaac Sim calcule l'accélération en dérivant la vitesse exprimée dans le repère
du drone. L'intégrer avec la formule d'un vrai accéléromètre faisait dériver le drone de plusieurs m/s ;
le contrôleur intègre donc dans le repère du drone (paramètre `isaac_imu_fix`, à mettre à `false` sur un vrai drone).

## Feuille de route

**Contrôle**
- [x] PID en cascade (vitesse → angle → vitesse angulaire), mixer exact, estimation de vitesse par IMU seule
- [ ] LQR (linéarisation autour du vol stationnaire)
- [ ] MPC (commande prédictive avec contraintes)
- [ ] Takagi-Sugeno (T-S), commande floue par modèles locaux

**Perception**
- [ ] Caméra embarquée
- [ ] Lidar
- [ ] SLAM et cartographie

**Intégration**
- [ ] PX4 sur le drone (SITL avec Isaac Sim)

**Limites actuelles** : sans capteur de position (baromètre, flux optique, GPS), le drone tient une vitesse
nulle mais pas un point fixe ; sur un vrai drone, le biais de l'accéléromètre ferait dériver l'estimation.
Les détails sont dans la documentation.

## Crédits et licence

- Modèle 3D du drone Iris et coefficients des rotors : [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator)
  (BSD 3-Clause) — voir [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).
- Simulation : [NVIDIA Isaac Sim](https://developer.nvidia.com/isaac/sim).
- Code de ce dépôt : licence [MIT](LICENSE).
