"""
Detector de rostros Haar (Viola-Jones) de OpenCV, para la comparación con YOLO.

Entrega los rostros en el MISMO formato que detectar() del código base
(caja, conf, centro, area), así el resto del programa funciona igual con
cualquiera de los dos detectores. Haar no entrega una confianza: se usa 1.0.
"""
import os

import cv2

ARCHIVO = "haarcascade_frontalface_default.xml"


AYUDA = """\
Tu OpenCV ({v}) no trae el clasificador Haar: desde OpenCV 5, CascadeClassifier se
movió a los módulos extra (opencv_contrib). Instala OpenCV 4, que sí lo trae y es
compatible con YOLO/Ultralytics. Con el venv activo:
    pip uninstall -y opencv-python opencv-python-headless opencv-contrib-python
    pip install "opencv-python>=4.10,<5"
y verifica con:
    python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'CascadeClassifier'))"
"""


def _clase_cascade():
    """CascadeClassifier de OpenCV 4, o el de opencv_contrib (xobjdetect) en OpenCV 5."""
    clase = getattr(cv2, "CascadeClassifier", None)
    if clase is None:
        clase = getattr(getattr(cv2, "xobjdetect", None), "CascadeClassifier", None)
    if clase is None:
        raise RuntimeError(AYUDA.format(v=cv2.__version__))
    return clase


def cargar_haar():
    """Clasificador de rostros frontales que viene con OpenCV (o la copia del proyecto)."""
    Cascade = _clase_cascade()
    datos = getattr(cv2, "data", None)
    rutas = [os.path.join(datos.haarcascades, ARCHIVO) if getattr(datos, "haarcascades", None) else None,
             os.path.join(os.path.dirname(os.path.abspath(__file__)), ARCHIVO)]
    for r in rutas:
        if r and os.path.exists(r):
            c = Cascade(r)
            if not c.empty():
                return c
    raise RuntimeError(f"No encuentro {ARCHIVO} (debe estar en la carpeta del proyecto).")


def detectar_haar(clasificador, frame, escala=0.5, vecinos=5, tam_min=40):
    """Rostros en `frame` (BGR). `escala` < 1 achica la imagen antes de buscar (más rápido).

    Parámetros típicos de Viola-Jones: scaleFactor 1.1 entre niveles de la pirámide,
    `vecinos` = detecciones solapadas necesarias para aceptar un rostro (más = menos
    falsos positivos), `tam_min` = rostro más chico buscado, en px de la imagen original.
    """
    gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gris = cv2.equalizeHist(gris)
    if escala != 1.0:
        gris = cv2.resize(gris, None, fx=escala, fy=escala, interpolation=cv2.INTER_AREA)
    m = max(12, int(tam_min * escala))
    cajas = clasificador.detectMultiScale(gris, scaleFactor=1.1, minNeighbors=vecinos, minSize=(m, m))
    rostros = []
    for (x, y, w, h) in (cajas if len(cajas) else []):
        x1, y1 = int(x / escala), int(y / escala)
        x2, y2 = int((x + w) / escala), int((y + h) / escala)
        rostros.append({"caja": (x1, y1, x2, y2), "conf": 1.0,
                        "centro": ((x1 + x2) // 2, (y1 + y2) // 2),
                        "area": (x2 - x1) * (y2 - y1)})
    return rostros
