"""
Configuración del seguimiento pan/tilt.

Los parámetros de cámara, FOV, confianza y tolerancia se toman de
detectar_rostros.py (código base del curso) para que ambos programas usen
los mismos valores. Si se mide el FOV real de la webcam, cambiarlo allá.
"""
from dataclasses import dataclass
from typing import Optional

import detectar_rostros as base


@dataclass
class Config:
    # ------------------------------------------------- Cámara (del código base)
    fuente: str = "auto"         # "auto" = busca la webcam USB; o "0", "/dev/video2", "video.mp4"
    ancho: int = base.ANCHO
    alto: int = base.ALTO
    fov_h: float = base.FOV_H
    fov_v: float = base.FOV_V
    webcam_mjpg: bool = True     # pedir MJPG (comprimido): permite 30 fps a 640x480
    webcam_fps: int = 30
    # El código base pide 1 buffer: con eso muchas webcams USB pierden la mayoría de los
    # cuadros. El hilo de captura ya entrega siempre el más nuevo, así que más buffers
    # no agregan retardo.
    webcam_buffers: int = 4
    fps_constante: bool = True   # que la webcam no baje los fps con poca luz (v4l2-ctl)
    # Exposición manual (unidades de 0,1 ms; 150 = 15 ms). None = automática.
    # Con poca luz la exposición automática alarga la foto y la webcam baja a ~6 fps.
    exposicion: Optional[int] = None
    hilos_yolo: int = 3          # núcleos para NCNN (deja uno libre para webcam y servos)
    hilos_torch: int = 1

    # --------------------------------------------------- Detector (YOLO11n-face)
    imgsz: int = 320
    modelo: Optional[str] = None  # None = base.carpeta_modelo(imgsz) -> yolov11n-face_ncnn_model
    confianza: float = base.CONF_INICIAL
    detector: str = "yolo"       # "yolo" o "haar" (Haar solo para la comparación de la bonificación)

    # ------------------------------------------------------- Requisito centrado
    tol_centrado: int = base.TOL_CENTRADO   # |ex| y |ey| <= 40 px

    # ------------------------------------------------------------------ Servos
    # "auto" = PWM por hardware (sysfs) si el dtoverlay está activo; si no, gpiozero
    servos: str = "auto"         # "auto", "sysfs" (hardware), "gpiozero" (software) o "sim"
    # Cortar el pulso tras N s quieto (quita el temblor del PWM por software).
    # None = auto: 0.5 s con gpiozero, nunca con PWM por hardware. 0 = nunca.
    soltar_quieto: Optional[float] = None
    # --- gpiozero
    pin_pan: int = 12            # GPIO12 (pin físico 32)
    pin_tilt: int = 13           # GPIO13 (pin físico 33)
    gpio_chip: Optional[int] = None  # None = el que elige gpiozero para la Pi 5
    # --- sysfs (PWM por hardware)
    pwm_chip: Optional[int] = None   # None = autodetectar el PWM del RP1 en la Pi 5
    pwm_canal_pan: int = 0       # pwm-2chan,pin=12,pin2=13 -> canal 0 = GPIO12
    pwm_canal_tilt: int = 1      #                             canal 1 = GPIO13
    pulso_min_us: int = 500      # pulso para 0°   (SG90 típico: 500-2400 us)
    pulso_max_us: int = 2400     # pulso para 180°

    pan_centro: float = 90.0
    tilt_centro: float = 90.0
    pan_min: float = 10.0
    pan_max: float = 170.0
    tilt_min: float = 45.0
    tilt_max: float = 135.0
    invertir_pan: bool = False   # si la cámara se aleja del rostro en vez de acercarse
    invertir_tilt: bool = False

    # ----------------------------------------------------------------- Control
    # Zona muerta (px por eje). Para SALIR de ella el error debe superar
    # zona * histeresis. Se elige zona*histeresis < tol_centrado (25*1.5 = 37.5 < 40)
    # para que el rostro siempre quede dentro de la tolerancia del proyecto.
    zona_muerta_x: int = 25
    zona_muerta_y: int = 25
    histeresis: float = 1.5
    paso_min: float = 0.5        # grados: correcciones menores se ignoran (el SG90 no las resuelve)
    # Ganancia sobre la posición ABSOLUTA del rostro: 1.0 = apuntar directo a donde está
    # (el movimiento suave se encarga de que no sea brusco); menor = acercarse por partes.
    kp: float = 1.0
    alfa_filtro: float = 0.30    # filtro EMA de la posición del rostro: 0 = sin filtro, 0.9 = muy suave
    # Retardo entre que la cámara captura la imagen y que el programa recibe el cuadro.
    # Se usa para saber hacia dónde apuntaba la cámara al tomar la foto.
    # Si la cámara se PASA del rostro y vuelve: subirlo. Si se queda corta y avanza a pasos: bajarlo.
    retardo: float = 0.10        # s
    # Con el rostro moviéndose a más de esto (°/s) se ignora la zona muerta y la cámara
    # lo sigue de forma continua; con el rostro quieto, la zona muerta evita el temblor.
    vel_seguir: float = 6.0

    # ------------------------------------------------- Kalman (bonificación, opcional)
    kalman: bool = False         # True = filtro de Kalman con predicción (en vez del EMA)
    kalman_q: float = 400.0      # ruido de aceleración: mayor = sigue cambios de dirección más rápido
    kalman_r: float = 0.15       # ruido de medida (°²): mayor = confía menos en cada detección
    kalman_adelanto: float = 0.08  # s extra de predicción (lo que tarda el servo en llegar)

    # ---------------------------------------------------------- Movimiento suave
    vel_max: float = 90.0        # grados/s máximos de los servos
    acel_max: float = 400.0      # grados/s² (arranque y frenado suave)

    # ------------------------------------------------------------ Seguimiento
    tiempo_perdido: float = 1.2      # s sin ver al objetivo antes de volver al centro
    velocidad_retorno: float = 60.0  # grados/s al volver al centro
    iou_min: float = 0.15            # asociación del objetivo entre cuadros
    distancia_max: float = 1.0       # o distancia de centros <= factor * tamaño del rostro
    adquirir_solo_en_centro: bool = True  # al perderlo: volver al centro y RECIÉN AHÍ buscar otro

    # ------------------------------------------------- Actuador (tercer servo, ROS 2)
    # Simula un actuador (p. ej. un disparador o un marcador): se activa cuando el
    # rostro se mantiene centrado `act_tiempo_centrado` segundos.
    act_backend: str = "lgpio"      # "lgpio", "gpiozero", "sysfs" o "sim"
    act_pin: int = 18               # GPIO18 (pin físico 12)
    act_pwm_canal: int = 2          # canal del pwmchip si act_backend = "sysfs"
    act_reposo: float = 90.0        # centro = ángulo en reposo
    act_activo: float = 120.0       # ángulo del servo activado
    act_min: float = 60.0           # límites del actuador: nunca se manda
    act_max: float = 120.0          # un ángulo fuera de [act_min, act_max]
    act_modo: str = "mantener"      # "mantener" (activo mientras siga centrado) o "pulso" (una vez por objetivo)
    act_tiempo_centrado: float = 1.0   # s centrado antes de activar
    act_tiempo_soltar: float = 0.5     # s fuera del centro antes de desactivar
    act_tiempo_min: float = 1.0        # s mínimos activo (evita activar/desactivar seguido)
    act_duracion_pulso: float = 1.0    # s activo en modo "pulso"
    act_vel: float = 300.0          # °/s del movimiento mostrado en el gemelo
    act_soltar: float = 0.6         # s después de moverse se corta el pulso (sin temblor)
    remoto_timeout: float = 3.0     # s sin mensajes de la ESP32 -> vuelve a modo AUTO

    # ---------------------------------------------------------------- Registro
    carpeta_logs: str = "logs"
    fps_objetivo: float = 8.0

    def ruta_modelo(self):
        return self.modelo or base.carpeta_modelo(self.imgsz)

    def revisar(self):
        """Avisos de configuración que harían incumplir los requisitos."""
        avisos = []
        for eje, z in (("x", self.zona_muerta_x), ("y", self.zona_muerta_y)):
            if z * self.histeresis > self.tol_centrado:
                avisos.append(
                    f"zona muerta {eje} ({z} px × {self.histeresis}) = {z * self.histeresis:.0f} px "
                    f"supera la tolerancia de {self.tol_centrado} px: el rostro podría quedar "
                    f"fuera de la tolerancia sin que el servo corrija.")
        for nombre in ("act_reposo", "act_activo"):
            v = getattr(self, nombre)
            if not self.act_min <= v <= self.act_max:
                avisos.append(f"{nombre} = {v:g}° está fuera de [act_min, act_max] = "
                              f"[{self.act_min:g}, {self.act_max:g}]°: se recorta al límite.")
        return avisos
