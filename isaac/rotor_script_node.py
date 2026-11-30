# Script Node Isaac Sim : applique la poussée des 4 rotors
# et calcule la vitesse d'affichage des hélices pour l'Articulation Controller.
#
# Entrée  : rotor_rpms   (double[]) = vitesse des rotors en rad/s (topic /quadrotor/rotors_cmd)
# Sortie  : prop_vel     (double[]) = vitesse des hélices à afficher (rad/s)
#           -> à brancher sur "Velocity Command" de l'Articulation Controller
# Exec In : brancher sur "On Playback Tick"
import carb
from omni.isaac.dynamic_control import _dynamic_control

STAGE_PREFIX = "/World/iris"
KF = 8.54858e-6          # F = KF * w^2   (N, w en rad/s)
KM = 1e-6                # couple de réaction = KM * w^2
ROT_DIR = [-1, -1, 1, 1]  # sens du couple de réaction sur le body

# --- Hélices (visuel uniquement) ---
VISUAL_SCALE = 0.05      # fraction de la vraie vitesse (650 rad/s réels -> ~33 rad/s affichés)
VISUAL_MAX = 40.0        # rad/s max affiché (au-delà, effet stroboscopique à 60 FPS)


def setup(db):
    print("[Iris] script rotors prêt")


def compute(db):
    w = db.inputs.rotor_rpms
    if w is None or len(w) < 4:
        db.outputs.prop_vel = [0.0, 0.0, 0.0, 0.0]
        return True

    # ---- Vitesse affichée des hélices (sens opposé au couple de réaction) ----
    db.outputs.prop_vel = [
        -ROT_DIR[i] * min(max(0.0, float(w[i])) * VISUAL_SCALE, VISUAL_MAX) for i in range(4)
    ]

    # ---- Forces ----
    dc = _dynamic_control.acquire_dynamic_control_interface()
    rb_body = dc.get_rigid_body(f"{STAGE_PREFIX}/body")
    if not rb_body:
        return True

    zero = carb._carb.Float3([0.0, 0.0, 0.0])
    yaw_moment = 0.0
    for i in range(4):
        wi = max(0.0, float(w[i]))
        rb = dc.get_rigid_body(f"{STAGE_PREFIX}/rotor{i}")
        if rb:
            # force dans le repère local du rotor (axe z = axe du rotor)
            dc.apply_body_force(rb, carb._carb.Float3([0.0, 0.0, KF * wi * wi]), zero, False)
        yaw_moment += KM * wi * wi * ROT_DIR[i]

    dc.apply_body_torque(rb_body, carb._carb.Float3([0.0, 0.0, yaw_moment]), False)
    return True
