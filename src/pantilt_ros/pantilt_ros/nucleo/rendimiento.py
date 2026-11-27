"""
Ajuste de hilos para que YOLO no le quite la CPU a la webcam ni a los servos.

En la Pi 5 (4 núcleos), NCNN usa por defecto los 4 y, al terminar cada
detección, los deja "esperando trabajo" (openmp_blocktime = 20 ms) ocupando la
CPU. Mientras tanto el hilo que lee la webcam y el que mueve los servos casi
no corren: se pierden cuadros y el movimiento de los servos se vuelve irregular.
Se deja un núcleo libre y se elimina la espera activa.

NCNN fija los hilos al cargar el modelo, así que la red se vuelve a cargar
con la configuración nueva.
"""
from pathlib import Path

import cv2


def ajustar_hilos(modelo, cfg):
    """Llamar después de la primera inferencia (cuando ya existe el predictor)."""
    try:
        import torch
        torch.set_num_threads(cfg.hilos_torch)   # pre/post-proceso de YOLO: tensores chicos
    except Exception:
        pass
    cv2.setNumThreads(1)
    try:
        import ncnn
        backend = modelo.predictor.model.backend
        if not hasattr(backend, "net"):
            return "modelo no NCNN: hilos sin ajustar"
        ruta = Path(cfg.ruta_modelo())
        param = next(ruta.glob("*.param")) if ruta.is_dir() else ruta
        net = ncnn.Net()
        net.opt.use_vulkan_compute = False
        net.opt.num_threads = cfg.hilos_yolo
        net.opt.openmp_blocktime = 0
        net.load_param(str(param))
        net.load_model(str(param.with_suffix(".bin")))
        backend.net = net
        return f"NCNN con {cfg.hilos_yolo} hilos, sin espera activa"
    except Exception as e:
        return f"no se pudieron ajustar los hilos de NCNN ({e})"
