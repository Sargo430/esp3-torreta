"""
Núcleo del seguimiento: el mismo código de la versión sin ROS (camara_pantilt).

Los módulos se importan entre sí por nombre (import detectar_rostros, from config
import Config...), igual que en la versión original, así se pueden copiar sin
cambios. Para eso esta carpeta se agrega a sys.path al importar el paquete.

    from pantilt_ros import nucleo   # primero esto
    from controlador import ControladorPanTilt
"""
import os
import sys

CARPETA = os.path.dirname(os.path.abspath(__file__))
if CARPETA not in sys.path:
    sys.path.insert(0, CARPETA)


# ------------------------------------------------------------------ memoria
# detectar_rostros.py (código base, no se modifica) hace `from ultralytics import YOLO`
# al importarse, y casi todos los módulos lo importan (config, captura, controlador...).
# Cargar ultralytics carga PyTorch: ~400-600 MB POR PROCESO. Con 4-5 nodos + RViz la
# Pi se queda sin memoria. Por eso, mientras nadie cree un modelo, `ultralytics` es
# un módulo liviano: solo el nodo detector, al llamar YOLO(...), carga el real.
import importlib
import types


def _ultralytics_real():
    modulo = sys.modules.get("ultralytics")
    if isinstance(modulo, _UltralyticsPerezoso):
        del sys.modules["ultralytics"]
        modulo = importlib.import_module("ultralytics")
    return modulo


class _YOLOPerezoso:
    """Al crear un modelo (YOLO(ruta)) carga ultralytics de verdad."""
    def __new__(cls, *args, **kwargs):
        return _ultralytics_real().YOLO(*args, **kwargs)


class _UltralyticsPerezoso(types.ModuleType):
    YOLO = _YOLOPerezoso

    def __getattr__(self, nombre):          # cualquier otra cosa: el módulo real
        if nombre.startswith("__"):         # __path__, __spec__... que consulta `import`
            raise AttributeError(nombre)
        return getattr(_ultralytics_real(), nombre)


if "ultralytics" not in sys.modules and not os.environ.get("PANTILT_SIN_PEREZOSO"):
    sys.modules["ultralytics"] = _UltralyticsPerezoso("ultralytics")
