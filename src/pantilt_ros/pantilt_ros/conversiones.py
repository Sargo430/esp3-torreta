"""
Conversiones entre mensajes de ROS 2 y lo que usa el núcleo.

- Imágenes: sensor_msgs/Image <-> arreglo numpy BGR (sin cv_bridge).
- Rostros:  vision_msgs/Detection2DArray <-> lista de dict como detectar() del código base.
- Ángulos:  grados del servo <-> ángulos de las articulaciones del URDF (radianes).

Convención del URDF (REP 103): x adelante, y izquierda, z arriba.
  pan_joint  (eje z): positivo = la cámara gira a la IZQUIERDA.
  tilt_joint (eje y): positivo = la cámara baja.
En el núcleo, sin inversión, aumentar pan gira a la DERECHA y aumentar tilt baja la
cámara; invertir_pan / invertir_tilt corrigen el montaje real. Por eso:
  pan_joint  = -s_pan  · (pan  - pan_centro)
  tilt_joint = +s_tilt · (tilt - tilt_centro)
"""
import math

import numpy as np

JOINTS = ["pan_joint", "tilt_joint", "actuador_joint"]


# ------------------------------------------------------------------ tiempo
def segundos(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def a_stamp(t, Time):
    """Time = builtin_interfaces.msg.Time"""
    s = int(t)
    return Time(sec=s, nanosec=int(round((t - s) * 1e9)) % 1_000_000_000)


# ---------------------------------------------------------------- imágenes
def imagen_a_msg(frame, msg):
    """Llena un sensor_msgs/Image (bgr8) con un arreglo numpy BGR."""
    alto, ancho = frame.shape[:2]
    msg.height, msg.width = alto, ancho
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = ancho * 3
    msg.data = np.ascontiguousarray(frame).tobytes()
    return msg


def msg_a_imagen(msg):
    """sensor_msgs/Image (bgr8 o rgb8) -> arreglo numpy BGR."""
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step // 3, 3)
    img = img[:, :msg.width]
    if msg.encoding == "rgb8":
        img = img[:, :, ::-1]
    return np.ascontiguousarray(img)


# ----------------------------------------------------------------- rostros
def rostros_a_msg(rostros, msg, Detection2D, ObjectHypothesisWithPose):
    """Llena un vision_msgs/Detection2DArray con los rostros de detectar()."""
    msg.detections = []
    for r in rostros:
        x1, y1, x2, y2 = r["caja"]
        d = Detection2D()
        d.header = msg.header
        d.bbox.center.position.x = (x1 + x2) / 2.0
        d.bbox.center.position.y = (y1 + y2) / 2.0
        d.bbox.size_x = float(x2 - x1)
        d.bbox.size_y = float(y2 - y1)
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id = "rostro"
        h.hypothesis.score = float(r["conf"])
        d.results.append(h)
        msg.detections.append(d)
    return msg


def msg_a_rostros(msg):
    """vision_msgs/Detection2DArray -> lista de dict (caja, conf, centro, area) como detectar()."""
    rostros = []
    for d in msg.detections:
        cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
        w, h = d.bbox.size_x, d.bbox.size_y
        x1, y1 = int(round(cx - w / 2)), int(round(cy - h / 2))
        x2, y2 = int(round(cx + w / 2)), int(round(cy + h / 2))
        conf = d.results[0].hypothesis.score if d.results else 1.0
        rostros.append({"caja": (x1, y1, x2, y2), "conf": conf,
                        "centro": ((x1 + x2) // 2, (y1 + y2) // 2),
                        "area": (x2 - x1) * (y2 - y1)})
    return rostros


# ---------------------------------------------------------------- ángulos
def _signos(cfg):
    return (-1.0 if cfg.invertir_pan else 1.0), (-1.0 if cfg.invertir_tilt else 1.0)


def servo_a_joints(cfg, pan, tilt, actuador):
    """Grados de los servos -> radianes de las articulaciones del URDF."""
    sp, st = _signos(cfg)
    return [-sp * math.radians(pan - cfg.pan_centro),
            st * math.radians(tilt - cfg.tilt_centro),
            math.radians(actuador - cfg.act_reposo)]


def joints_a_servo(cfg, j_pan, j_tilt):
    """Radianes de las articulaciones -> grados de los servos pan y tilt."""
    sp, st = _signos(cfg)
    return cfg.pan_centro - sp * math.degrees(j_pan), cfg.tilt_centro + st * math.degrees(j_tilt)


def direccion_rostro(cfg, ex, ey, ancho, alto):
    """Vector unitario (x, y, z) hacia el rostro en el marco de la cámara (x adelante, y izq, z arriba)."""
    ang_h = math.radians(ex * cfg.fov_h / ancho)
    ang_v = math.radians(ey * cfg.fov_v / alto)
    v = (1.0, -math.tan(ang_h), -math.tan(ang_v))
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)
