"""
Registro en CSV y métricas de la sesión.

En la carpeta de logs se crean, por cada ejecución:
  sesion_AAAAMMDD_HHMMSS.csv          un renglón por cuadro
  sesion_AAAAMMDD_HHMMSS_resumen.csv  métricas finales y parámetros usados
(No se guardan imágenes: solo números.)
"""
import csv
import math
import os
import time

COLUMNAS = [
    "t_s", "cuadro", "fps", "det_ms", "ciclo_ms", "estado", "evento",
    "n_rostros", "objetivo_id", "conf", "cx", "cy",
    "ex_px", "ey_px", "ex_filtrado", "ey_filtrado", "error_px",
    "tol_centrado_px", "centrado",
    "zm_x_px", "zm_y_px", "dentro_zm_x", "dentro_zm_y",
    "pan_grados", "tilt_grados", "pan_objetivo", "tilt_objetivo", "d_pan", "d_tilt",
    "actuador",   # solo en la versión ROS 2 (tercer servo); vacío en seguir_rostros.py
    "act_angulo", "modo_actuador",   # ROS 2: ángulo pedido y AUTO / MANUAL (ESP32)
]


def _percentil(v, p):
    if not v:
        return float("nan")
    v = sorted(v)
    k = (len(v) - 1) * p / 100
    i, f = int(k), k - int(k)
    return v[i] if i + 1 >= len(v) else v[i] * (1 - f) + v[i + 1] * f


def _media(v):
    return sum(v) / len(v) if v else float("nan")


class RegistroCSV:
    def __init__(self, carpeta):
        os.makedirs(carpeta, exist_ok=True)
        marca = time.strftime("%Y%m%d_%H%M%S")
        self.ruta = os.path.join(carpeta, f"sesion_{marca}.csv")
        self.ruta_resumen = os.path.join(carpeta, f"sesion_{marca}_resumen.csv")
        self._f = open(self.ruta, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(COLUMNAS)
        self._n = 0

    @staticmethod
    def _fmt(v):
        if isinstance(v, bool):
            return int(v)
        if isinstance(v, float):
            return f"{v:.3f}"
        return v

    def escribir(self, fila):
        self._w.writerow([self._fmt(fila.get(c, "")) for c in COLUMNAS])
        self._n += 1
        if self._n % 30 == 0:
            self._f.flush()

    def guardar_resumen(self, metricas, cfg=None):
        with open(self.ruta_resumen, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["metrica", "valor", "unidad"])
            for nombre, valor, unidad in metricas:
                w.writerow([nombre, f"{valor:.3f}" if isinstance(valor, float) else valor, unidad])
            if cfg is not None:
                for fila in [
                    ("param_modelo", cfg.ruta_modelo(), ""),
                    ("param_imgsz", cfg.imgsz, "px"),
                    ("param_confianza", cfg.confianza, ""),
                    ("param_tol_centrado", cfg.tol_centrado, "px"),
                    ("param_zona_muerta_x", cfg.zona_muerta_x, "px"),
                    ("param_zona_muerta_y", cfg.zona_muerta_y, "px"),
                    ("param_histeresis", cfg.histeresis, "x zona"),
                    ("param_paso_min", cfg.paso_min, "grados"),
                    ("param_fov", f"{cfg.fov_h}x{cfg.fov_v}", "grados"),
                    ("param_kp", cfg.kp, ""),
                    ("param_alfa_filtro", cfg.alfa_filtro, ""),
                    ("param_retardo", cfg.retardo, "s"),
                    ("param_vel_max", cfg.vel_max, "grados/s"),
                    ("param_acel_max", cfg.acel_max, "grados/s2"),
                    ("param_servos", cfg.servos, ""),
                    ("param_detector", cfg.detector, ""),
                    ("param_kalman", "si" if cfg.kalman else "no", ""),
                    ("param_kalman_q", cfg.kalman_q, ""),
                    ("param_kalman_adelanto", cfg.kalman_adelanto, "s"),
                    ("param_tiempo_perdido", cfg.tiempo_perdido, "s"),
                ]:
                    w.writerow(fila)

    def cerrar(self):
        self._f.close()


class Metricas:
    def __init__(self, fps_objetivo=8.0):
        self.fps_objetivo = fps_objetivo
        self.t_inicio = self.t_fin = None
        self.cuadros = 0
        self.fps_inst, self.det_ms = [], []
        self.err, self.err_x, self.err_y = [], [], []
        self.cuadros_con_objetivo = 0
        self.cuadros_centrados = 0
        self.cuadros_en_zm = 0
        self.err_regimen = []          # después de centrar por primera vez
        self.t_centrar = []            # adquisición -> primer cuadro centrado
        self._t_adq = None
        self._centrado_una_vez = False
        self.inversiones = 0               # cambios de sentido REALES de los servos
        self._signo = {"pan": 0, "tilt": 0}
        self._ang_prev = None
        self.movimientos = 0
        self.t_siguiendo = 0.0
        self.adquisiciones = self.perdidas = self.recuperaciones = self.retornos = 0
        self.fps_suave = 0.0

    def registrar(self, t, dt, det_ms, info):
        if self.t_inicio is None:
            self.t_inicio = t
        self.t_fin = t
        self.cuadros += 1
        if dt > 0:
            f = 1.0 / dt
            self.fps_inst.append(f)
            self.fps_suave = f if self.fps_suave == 0 else 0.9 * self.fps_suave + 0.1 * f
        self.det_ms.append(det_ms)

        ev = info.evento
        if ev == "ADQUIRIDO":
            self.adquisiciones += 1
            self._t_adq, self._centrado_una_vez = t, False
            self._signo = {"pan": 0, "tilt": 0}
            self._ang_prev = None
        elif ev == "PERDIDO":
            self.perdidas += 1
        elif ev == "RECUPERADO":
            self.recuperaciones += 1
        elif ev == "RETORNO":
            self.retornos += 1

        if not info.con_objetivo:
            return
        self.cuadros_con_objetivo += 1
        self.t_siguiendo += dt
        e = math.hypot(info.ex, info.ey)
        self.err.append(e)
        self.err_x.append(abs(info.ex))
        self.err_y.append(abs(info.ey))
        if info.zm_x and info.zm_y:
            self.cuadros_en_zm += 1
        if info.centrado:
            self.cuadros_centrados += 1
            if not self._centrado_una_vez:
                self._centrado_una_vez = True
                if self._t_adq is not None:
                    self.t_centrar.append(t - self._t_adq)
        if self._centrado_una_vez:
            self.err_regimen.append(e)
        if self._ang_prev is None:
            self._ang_prev = (info.pan, info.tilt)
        movs = (("pan", info.pan - self._ang_prev[0]), ("tilt", info.tilt - self._ang_prev[1]))
        self._ang_prev = (info.pan, info.tilt)
        for eje, d in movs:
            if abs(d) >= 0.2:              # movimiento real del servo entre cuadros
                self.movimientos += 1
                s = 1 if d > 0 else -1
                if self._signo[eje] and s != self._signo[eje]:
                    self.inversiones += 1
                self._signo[eje] = s

    def resumen(self, tol=40, fps_camara=None):
        dur = (self.t_fin - self.t_inicio) if self.cuadros > 1 else 0.0
        fps_prom = (self.cuadros - 1) / dur if dur > 0 else 0.0
        ok = sum(1 for f in self.fps_inst if f >= self.fps_objetivo)
        pct_fps = 100.0 * ok / len(self.fps_inst) if self.fps_inst else 0.0
        n = self.cuadros_con_objetivo
        rms = math.sqrt(sum(e * e for e in self.err) / len(self.err)) if self.err else float("nan")
        pct = lambda k: 100.0 * k / n if n else float("nan")
        inv_min = self.inversiones / (self.t_siguiendo / 60) if self.t_siguiendo > 0 else float("nan")
        return [
            ("duracion", dur, "s"),
            ("cuadros_procesados", self.cuadros, ""),
            ("fps_promedio", fps_prom, "fps"),
            ("fps_entregados_por_la_webcam", fps_camara if fps_camara else float("nan"), "fps"),
            ("fps_p5 (95% del tiempo por sobre)", _percentil(self.fps_inst, 5), "fps"),
            ("fps_minimo", min(self.fps_inst) if self.fps_inst else float("nan"), "fps"),
            (f"cuadros_con_fps>={self.fps_objetivo:g}", pct_fps, "%"),
            ("tiempo_deteccion_promedio", _media(self.det_ms), "ms"),
            ("tiempo_deteccion_p95", _percentil(self.det_ms, 95), "ms"),
            ("cuadros_con_objetivo", n, ""),
            (f"cuadros_centrados (|ex|,|ey|<={tol})", pct(self.cuadros_centrados), "% de cuadros con objetivo"),
            ("tiempo_hasta_centrar_promedio", _media(self.t_centrar), "s"),
            ("error_medio", _media(self.err), "px"),
            ("error_rms", rms, "px"),
            ("error_medio_x", _media(self.err_x), "px"),
            ("error_medio_y", _media(self.err_y), "px"),
            ("error_p95", _percentil(self.err, 95), "px"),
            ("error_medio_tras_centrar", _media(self.err_regimen), "px"),
            ("cuadros_en_zona_muerta", pct(self.cuadros_en_zm), "% de cuadros con objetivo"),
            ("movimientos_servo", self.movimientos, ""),
            ("inversiones_de_sentido", self.inversiones, ""),
            ("inversiones_por_minuto_siguiendo", inv_min, "1/min"),
            ("objetivos_adquiridos", self.adquisiciones, ""),
            ("interrupciones_de_deteccion", self.perdidas, "veces"),
            ("recuperaciones_antes_de_retorno", self.recuperaciones, ""),
            ("retornos_al_centro", self.retornos, ""),
        ]


def fila_csv(t, cuadro, dt, det_ms, ciclo_ms, info, rostros, objetivo, id_objetivo, cfg):
    """Arma el renglón del CSV (lo usan seguir_rostros.py y simular_control.py)."""
    o = objetivo is not None
    return {
        "t_s": t, "cuadro": cuadro, "fps": (1 / dt) if dt > 0 else 0.0,
        "det_ms": det_ms, "ciclo_ms": ciclo_ms,
        "estado": info.estado.value, "evento": info.evento,
        "n_rostros": len(rostros),
        "objetivo_id": id_objetivo if o else "",
        "conf": objetivo["conf"] if o else "",
        "cx": objetivo["centro"][0] if o else "",
        "cy": objetivo["centro"][1] if o else "",
        "ex_px": info.ex if o else "", "ey_px": info.ey if o else "",
        "ex_filtrado": info.fex if o else "", "ey_filtrado": info.fey if o else "",
        "error_px": math.hypot(info.ex, info.ey) if o else "",
        "tol_centrado_px": cfg.tol_centrado, "centrado": info.centrado if o else "",
        "zm_x_px": cfg.zona_muerta_x, "zm_y_px": cfg.zona_muerta_y,
        "dentro_zm_x": info.zm_x if o else "", "dentro_zm_y": info.zm_y if o else "",
        "pan_grados": info.pan, "tilt_grados": info.tilt,
        "pan_objetivo": info.obj_pan, "tilt_objetivo": info.obj_tilt,
        "d_pan": info.d_pan, "d_tilt": info.d_tilt,
    }
