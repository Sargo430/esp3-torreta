#!/usr/bin/env python3
"""
detectar_rostros.py  -  Detección de rostros con YOLO11n-face (NCNN) en la Raspberry Pi 5.

En cada cuadro de la webcam:
  1. YOLO detecta todos los rostros (cajas + confianza).
  2. Se elige UN objetivo: el rostro más grande (el más cercano).
  3. Se calcula su centro (cx, cy) y el error respecto al centro de la imagen:
         ex = cx - W/2      (ex > 0  -> rostro a la DERECHA)
         ey = cy - H/2      (ey < 0  -> rostro ARRIBA; el eje y crece hacia abajo)
  4. Se estima el giro en grados con la aproximación lineal  Δθ ≈ e · FOV / W.

Antes, una sola vez:   python3 exportar_ncnn.py

Uso (webcam USB conectada a la Pi):
    source ~/venv-yolo/bin/activate
    python3 detectar_rostros.py                       # busca sola la webcam USB, modelo de 320 px
    python3 detectar_rostros.py --fuente 0            # forzar /dev/video0 (o --fuente /dev/video2)
    python3 detectar_rostros.py --imgsz 640           # (exportar antes a 640)
    python3 detectar_rostros.py --fuente video.mp4    # probar con un video
    python3 detectar_rostros.py --sin-ventana         # por SSH: solo consola

¿Qué /dev/video es mi webcam?   v4l2-ctl --list-devices

Teclas en la ventana:   q = salir    + / - = subir / bajar el umbral de confianza

Privacidad: los cuadros se procesan en memoria; este programa no guarda imágenes.
"""

import argparse
import os
import sys
import time
from pathlib import Path

import cv2
from ultralytics import YOLO

# ------------------------- Parámetros -------------------------
ANCHO, ALTO = 640, 480      # resolución que se pide a la webcam
FOV_H, FOV_V = 60.0, 45.0   # campo de visión de la cámara en grados (¡medir el de la suya!)
TOL_CENTRADO = 40           # px: requisito del proyecto |ex| y |ey| <= 40
CONF_INICIAL = 0.5          # en seguimiento un falso positivo movería la torreta

# Colores BGR
VERDE = (0, 200, 0)
NARANJA = (0, 140, 255)
ROJO = (0, 0, 255)
BLANCO = (255, 255, 255)
NEGRO = (0, 0, 0)


# ===================== Funciones reutilizables =====================
# Se pueden importar desde la plantilla del proyecto:
#   from detectar_rostros import detectar, elegir_objetivo, calcular_error, error_a_grados

def detectar(modelo, frame, imgsz=320, conf=CONF_INICIAL):
    """Corre YOLO sobre un cuadro BGR y devuelve una lista de rostros.

    Cada rostro es un dict con:
        caja   (x1, y1, x2, y2) en píxeles de la imagen ORIGINAL
        conf   confianza entre 0 y 1
        centro (cx, cy) en píxeles
        area   ancho * alto de la caja en px²
    """
    r = modelo(frame, imgsz=imgsz, conf=conf, verbose=False)[0]
    rostros = []
    for b in r.boxes:
        x1, y1, x2, y2 = map(int, b.xyxy[0])
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2      # centro = promedio de las esquinas
        rostros.append({
            "caja": (x1, y1, x2, y2),
            "conf": float(b.conf),
            "centro": (cx, cy),
            "area": (x2 - x1) * (y2 - y1),
        })
    return rostros


def elegir_objetivo(rostros):
    """Con varios rostros hay que seguir uno solo: el más grande. None si no hay."""
    if not rostros:
        return None
    return max(rostros, key=lambda r: r["area"])


def calcular_error(centro, ancho, alto):
    """Vector de error (ex, ey) en px: desde el centro de la imagen hasta el rostro."""
    cx, cy = centro
    return cx - ancho // 2, cy - alto // 2


def error_a_grados(ex, ey, ancho, alto, fov_h=FOV_H, fov_v=FOV_V):
    """Aproximación lineal de la clase: Δθ ≈ e · FOV / W.  Devuelve (pan, tilt) en grados."""
    return ex * fov_h / ancho, ey * fov_v / alto


# ===================== Dibujo en pantalla =====================

def _texto(img, texto, org, color=BLANCO, fondo=NEGRO, escala=0.55):
    """Texto con un rectángulo de fondo para que se lea sobre cualquier imagen."""
    (w, h), base = cv2.getTextSize(texto, cv2.FONT_HERSHEY_SIMPLEX, escala, 1)
    x, y = org
    cv2.rectangle(img, (x, y - h - 6), (x + w + 6, y + base), fondo, -1)
    cv2.putText(img, texto, (x + 3, y - 3), cv2.FONT_HERSHEY_SIMPLEX, escala, color, 1, cv2.LINE_AA)


def dibujar(frame, rostros, objetivo, error, fps, conf, imgsz):
    alto, ancho = frame.shape[:2]
    c0 = (ancho // 2, alto // 2)

    # Cruz blanca = centro de la imagen
    cv2.drawMarker(frame, c0, BLANCO, cv2.MARKER_CROSS, 30, 2)

    # Todas las cajas: verde; el objetivo: naranja
    for r in rostros:
        x1, y1, x2, y2 = r["caja"]
        color = NARANJA if r is objetivo else VERDE
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        _texto(frame, f"rostro {r['conf']:.2f}", (x1, max(y1, 18)), NEGRO, color)

    if objetivo is not None:
        ex, ey = error
        # Flecha roja = vector de error, desde el centro de la imagen hasta el centro del rostro
        cv2.arrowedLine(frame, c0, objetivo["centro"], ROJO, 2, tipLength=0.08)
        cv2.circle(frame, objetivo["centro"], 5, ROJO, -1)
        centrado = abs(ex) <= TOL_CENTRADO and abs(ey) <= TOL_CENTRADO
        _texto(frame, f"centro=({objetivo['centro'][0]},{objetivo['centro'][1]})  "
                      f"error ex={ex:+d} px  ey={ey:+d} px", (8, alto - 12))
        if centrado:
            _texto(frame, "CENTRADO", (ancho - 110, alto - 12), NEGRO, VERDE)
    else:
        _texto(frame, "sin rostro", (8, alto - 12), BLANCO, ROJO)

    _texto(frame, f"FPS {fps:4.1f} | conf {conf:.2f} | imgsz {imgsz} | rostros {len(rostros)}",
           (8, 24))


# ===================== Utilidades =====================

def carpeta_modelo(imgsz):
    """Misma convención que exportar_ncnn.py."""
    base = "yolov11n-face_ncnn_model"
    return base if imgsz == 320 else f"{base}_{imgsz}"


def imgsz_exportado(ruta):
    """Lee el tamaño con que se exportó un modelo NCNN (metadata.yaml). None si no aplica."""
    meta = Path(ruta) / "metadata.yaml"
    if not meta.exists():
        return None
    import yaml  # viene con ultralytics
    with open(meta) as f:
        imgsz = yaml.safe_load(f).get("imgsz")
    return imgsz[0] if isinstance(imgsz, (list, tuple)) else imgsz


def webcams_usb(sysfs="/sys/class/video4linux"):
    """Números N de los /dev/videoN que pertenecen a cámaras USB (solo Linux).

    En la Pi 5 existen muchos /dev/video* internos (decodificador, ISP...) que
    no son cámaras; se reconoce la webcam porque cuelga del bus USB.
    """
    base = Path(sysfs)
    if not base.exists():
        return []
    nums = []
    for d in base.glob("video*"):
        if "usb" in os.path.realpath(d / "device"):
            nums.append(int(d.name[len("video"):]))
    return sorted(nums)


def abrir_camara(fuente, ancho=ANCHO, alto=ALTO):
    """Abre la webcam USB y devuelve (cap, nombre). Sale con un mensaje si no puede.

    fuente: "auto" (busca la webcam USB), un índice ("0"), "/dev/videoN" o un video.
    """
    es_linux = sys.platform.startswith("linux")

    # Archivo de video
    if fuente != "auto" and not fuente.isdigit() and not fuente.startswith("/dev/video"):
        cap = cv2.VideoCapture(fuente)
        if not cap.isOpened():
            sys.exit(f"No pude abrir el video '{fuente}'.")
        return cap, fuente

    # Webcam
    if fuente == "auto":
        candidatos = webcams_usb() if es_linux else [0]
        if not candidatos:
            sys.exit("No encontré una webcam USB. ¿Está conectada? Revisa con:  v4l2-ctl --list-devices")
    else:
        candidatos = [int(fuente) if fuente.isdigit() else fuente]

    backend = cv2.CAP_V4L2 if es_linux else cv2.CAP_ANY
    for c in candidatos:
        cap = cv2.VideoCapture(c, backend)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # menos cuadros en cola = menos retardo
            ok, frame = cap.read()                # una webcam USB expone 2 nodos; solo uno da imagen
            if ok:
                nombre = f"/dev/video{c}" if isinstance(c, int) else c
                print(f"Webcam: {nombre}  ({frame.shape[1]}x{frame.shape[0]})")
                return cap, nombre
        cap.release()

    sys.exit(f"No pude leer imagen de {candidatos}. Revisa con:  v4l2-ctl --list-devices")


def hay_pantalla():
    if sys.platform.startswith("linux"):
        return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    return True


def leer_argumentos():
    p = argparse.ArgumentParser(description="Detecta rostros con YOLO y calcula su centro")
    p.add_argument("--fuente", default="auto",
                   help="'auto' (busca la webcam USB), índice (0, 1...), /dev/videoN o ruta a un video")
    p.add_argument("--imgsz", type=int, default=320,
                   help="tamaño de entrada del modelo: 320 o 640 (por defecto 320)")
    p.add_argument("--modelo", default=None,
                   help="carpeta NCNN o archivo .pt (por defecto según --imgsz)")
    p.add_argument("--conf", type=float, default=CONF_INICIAL,
                   help=f"umbral de confianza inicial (por defecto {CONF_INICIAL})")
    p.add_argument("--sin-ventana", action="store_true",
                   help="no abrir ventana; solo imprimir en consola (útil por SSH)")
    return p.parse_args()


# ===================== Programa principal =====================

def main():
    args = leer_argumentos()

    # --- Modelo: se carga UNA vez, fuera del bucle ---
    ruta = args.modelo or carpeta_modelo(args.imgsz)
    if not Path(ruta).exists():
        sys.exit(f"No encuentro '{ruta}'. Primero:  python3 exportar_ncnn.py --imgsz {args.imgsz}")

    imgsz = args.imgsz
    fijo = imgsz_exportado(ruta)
    if fijo is not None and fijo != imgsz:
        print(f"Aviso: '{ruta}' se exportó a {fijo} px; se usará {fijo} (NCNN tiene entrada fija).")
        imgsz = fijo

    modelo = YOLO(ruta, task="detect")

    # --- Webcam USB (o video de prueba) ---
    cap, _ = abrir_camara(args.fuente)

    mostrar = not args.sin_ventana and hay_pantalla()
    if not args.sin_ventana and not mostrar:
        print("No hay pantalla (¿SSH?): sigo solo con salida en consola.")

    conf = args.conf
    fps = 0.0
    n_cuadros = 0
    t0 = t_prev = t_print = time.perf_counter()
    print("Detectando... (q en la ventana o Ctrl+C para salir)")

    try:
        while True:
            ok, frame = cap.read()                 # cuadro BGR (alto x ancho x 3)
            if not ok:
                break
            alto, ancho = frame.shape[:2]

            rostros = detectar(modelo, frame, imgsz, conf)
            objetivo = elegir_objetivo(rostros)
            error = calcular_error(objetivo["centro"], ancho, alto) if objetivo else None

            # FPS de todo el lazo (lectura + inferencia + dibujo), suavizado.
            # El primer cuadro no cuenta: incluye la carga inicial del modelo.
            ahora = time.perf_counter()
            dt = max(ahora - t_prev, 1e-6)
            t_prev = ahora
            if n_cuadros > 0:
                fps = 1.0 / dt if fps == 0 else 0.9 * fps + 0.1 / dt
            n_cuadros += 1

            # Consola: dos veces por segundo
            if ahora - t_print >= 0.5:
                t_print = ahora
                if objetivo:
                    ex, ey = error
                    pan, tilt = error_a_grados(ex, ey, ancho, alto)
                    cx, cy = objetivo["centro"]
                    print(f"[{ahora - t0:6.1f} s] FPS {fps:4.1f} | rostros {len(rostros)} | "
                          f"centro=({cx},{cy}) | ex={ex:+4d} ey={ey:+4d} px | "
                          f"≈ pan {pan:+5.1f}°  tilt {tilt:+5.1f}°")
                else:
                    print(f"[{ahora - t0:6.1f} s] FPS {fps:4.1f} | sin rostro")

            if mostrar:
                dibujar(frame, rostros, objetivo, error, fps, conf, imgsz)
                cv2.imshow("rostros", frame)
                tecla = cv2.waitKey(1) & 0xFF
                if tecla == ord("q"):
                    break
                if tecla in (ord("+"), ord("=")):
                    conf = min(0.95, round(conf + 0.05, 2))
                elif tecla in (ord("-"), ord("_")):
                    conf = max(0.05, round(conf - 0.05, 2))
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
