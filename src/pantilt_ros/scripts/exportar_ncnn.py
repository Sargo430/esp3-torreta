#!/usr/bin/env python3
"""
Descarga YOLO11n-face y lo exporta a NCNN para la Raspberry Pi 5.

    python3 exportar_ncnn.py                 # 320 px -> ~/modelos/yolov11n-face_ncnn_model
    python3 exportar_ncnn.py --imgsz 416     # otro tamaño -> ~/modelos/yolov11n-face_ncnn_model_416
    python3 exportar_ncnn.py --pt mi.pt      # usar un .pt que ya tengas
    python3 exportar_ncnn.py --probar foto.jpg   # además prueba el modelo con una imagen

Pasos:
  1. Si no está ~/modelos/yolov11n-face.pt, lo descarga (YOLO11n entrenado con
     WIDER FACE, repositorio akanametov/yolo-face).
  2. Lo exporta a NCNN con ultralytics (la primera vez ultralytics instala pnnx solo).
  3. Deja la carpeta con el nombre que espera el código base
     (carpeta_modelo(imgsz) de detectar_rostros.py) dentro de ~/modelos.
  4. Carga el modelo exportado, mide cuánto tarda y, si se pide, detecta en una imagen.

Requiere el venv con ultralytics y ncnn:  pip install ultralytics ncnn "opencv-python>=4.10,<5"
El modelo NCNN no depende del sistema operativo: si ya lo tienes exportado en
otro computador, basta con copiar la carpeta a ~/modelos.
"""
import argparse
import shutil
import sys
import time
import urllib.request
from pathlib import Path

URL_PT = "https://github.com/akanametov/yolo-face/releases/download/1.0.0/yolov11n-face.pt"
NOMBRE = "yolov11n-face"


def carpeta_modelo(imgsz):
    """Misma convención que detectar_rostros.carpeta_modelo()."""
    base = f"{NOMBRE}_ncnn_model"
    return base if imgsz == 320 else f"{base}_{imgsz}"


def descargar(url, destino):
    destino.parent.mkdir(parents=True, exist_ok=True)
    tmp = destino.with_suffix(".descargando")
    print(f"Descargando {url}")

    def progreso(bloques, tam_bloque, total):
        if total > 0:
            p = min(100, bloques * tam_bloque * 100 // total)
            print(f"\r  {p:3d} %  ({total / 1e6:.1f} MB)", end="", flush=True)

    try:
        urllib.request.urlretrieve(url, tmp, progreso)
    except Exception as e:
        tmp.unlink(missing_ok=True)
        sys.exit(f"\nNo se pudo descargar el modelo ({e}).\n"
                 f"Descárgalo a mano desde {url}\ny ejecuta:  python3 exportar_ncnn.py --pt yolov11n-face.pt")
    print()
    if tmp.stat().st_size < 1_000_000:
        tmp.unlink()
        sys.exit("La descarga no es un modelo válido (archivo muy pequeño). Revisa la conexión.")
    tmp.rename(destino)
    print(f"Guardado en {destino}")


def main():
    ap = argparse.ArgumentParser(description="Exporta YOLO11n-face a NCNN")
    ap.add_argument("--imgsz", type=int, default=320, help="tamaño de entrada (320 por defecto)")
    ap.add_argument("--pt", default=None, help="ruta a un yolov11n-face.pt (si no, se descarga)")
    ap.add_argument("--destino", default="~/modelos", help="carpeta donde queda el modelo")
    ap.add_argument("--probar", default=None, help="imagen para probar la detección")
    ap.add_argument("--forzar", action="store_true", help="volver a exportar aunque ya exista")
    args = ap.parse_args()

    if args.imgsz % 32:
        sys.exit("--imgsz debe ser múltiplo de 32 (por ejemplo 256, 320, 416, 480, 640)")
    destino = Path(args.destino).expanduser().resolve()
    destino.mkdir(parents=True, exist_ok=True)
    final = destino / carpeta_modelo(args.imgsz)

    if final.exists() and not args.forzar:
        print(f"Ya existe {final}  (usa --forzar para exportarlo de nuevo)")
    else:
        # 1) pesos .pt
        if args.pt:
            pt = Path(args.pt).expanduser().resolve()
            if not pt.exists():
                sys.exit(f"No existe {pt}")
        else:
            pt = destino / f"{NOMBRE}.pt"
            if not pt.exists():
                descargar(URL_PT, pt)
            else:
                print(f"Usando {pt}")

        # 2) exportar (ultralytics crea <nombre>_ncnn_model junto al .pt)
        try:
            import pnnx  # noqa: F401  (convertidor PyTorch -> NCNN)
        except ImportError:
            import subprocess
            print("Instalando pnnx (convertidor a NCNN)...")
            subprocess.check_call([sys.executable, "-m", "pip", "install", "pnnx"])
        from ultralytics import YOLO
        print(f"Exportando a NCNN con imgsz={args.imgsz} (puede tardar 1-3 minutos en la Pi)...")
        t0 = time.time()
        salida = Path(YOLO(str(pt)).export(format="ncnn", imgsz=args.imgsz, half=False))
        print(f"Exportado en {time.time() - t0:.0f} s")

        # 3) mover/renombrar a la carpeta que espera el código
        if salida.resolve() != final:
            if final.exists():
                shutil.rmtree(final)
            shutil.move(str(salida), str(final))
        for basura in final.glob("__pycache__"):
            shutil.rmtree(basura, ignore_errors=True)

    archivos = {p.name for p in final.iterdir()}
    faltan = {"model.ncnn.param", "model.ncnn.bin", "metadata.yaml"} - archivos
    if faltan:
        sys.exit(f"La exportación quedó incompleta, faltan: {', '.join(sorted(faltan))}")

    # 4) comprobar que carga y medir el tiempo
    import cv2
    import numpy as np
    from ultralytics import YOLO
    modelo = YOLO(str(final), task="detect")
    negro = np.zeros((480, 640, 3), np.uint8)
    modelo.predict(negro, imgsz=args.imgsz, verbose=False)          # calentamiento
    n, t0 = 10, time.perf_counter()
    for _ in range(n):
        modelo.predict(negro, imgsz=args.imgsz, verbose=False)
    ms = (time.perf_counter() - t0) * 1000 / n
    print(f"\nModelo OK: {final}")
    print(f"  {ms:.1f} ms por inferencia a {args.imgsz} px en este equipo")

    if args.probar:
        img = cv2.imread(args.probar)
        if img is None:
            print(f"  No pude leer la imagen {args.probar}")
        else:
            r = modelo.predict(img, imgsz=args.imgsz, conf=0.5, verbose=False)[0]
            print(f"  {len(r.boxes)} rostro(s) en {args.probar}")
            salida_img = Path(args.probar).with_name(Path(args.probar).stem + "_rostros.jpg")
            cv2.imwrite(str(salida_img), r.plot())
            print(f"  Resultado dibujado en {salida_img}")

    print("\nEn config/pantilt.yaml (ROS 2) o config.py:")
    print(f'  modelo: "{final}"')
    print(f"  imgsz: {args.imgsz}")


if __name__ == "__main__":
    main()
