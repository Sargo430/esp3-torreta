#!/usr/bin/env python3
"""
Genera gráficos a partir de un CSV de sesión (evidencia para la evaluación).

    python3 analizar_log.py logs/sesion_20261020_190000.csv
    python3 analizar_log.py            # usa el CSV más reciente de logs/

Crea <sesion>_graficos.png con:
  1. Error ex y ey (crudo y filtrado) con la zona muerta y la tolerancia de ±40 px
  2. Ángulos de pan y tilt: posición del servo y objetivo del control
  3. FPS por frame con la línea de 8 fps
  4. Estado de la máquina de estados
"""
import csv
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ESTADOS = ["ESPERANDO", "RETORNANDO", "PERDIDO", "SIGUIENDO"]


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float("nan")


def main():
    if len(sys.argv) > 1:
        ruta = sys.argv[1]
    else:
        candidatos = [f for f in glob.glob("logs/sesion_*.csv") if not f.endswith("_resumen.csv")]
        if not candidatos:
            sys.exit("No hay CSV en logs/")
        ruta = max(candidatos, key=os.path.getmtime)

    with open(ruta, encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    if not filas:
        sys.exit("CSV vacío")

    col = lambda c: [num(r[c]) for r in filas]
    t = col("t_s")
    zx, zy = num(filas[0]["zm_x_px"]), num(filas[0]["zm_y_px"])
    tol = num(filas[0]["tol_centrado_px"])

    fig, ax = plt.subplots(4, 1, figsize=(11, 11), sharex=True,
                           gridspec_kw={"height_ratios": [3, 2, 2, 1]})

    ax[0].axhspan(-zx, zx, color="tab:blue", alpha=0.08, label=f"zona muerta X (±{zx:.0f}px)")
    ax[0].axhspan(-zy, zy, color="tab:orange", alpha=0.08, label=f"zona muerta Y (±{zy:.0f}px)")
    ax[0].axhline(tol, color="tab:red", ls="--", lw=1, label=f"tolerancia ±{tol:.0f}px")
    ax[0].axhline(-tol, color="tab:red", ls="--", lw=1)
    ax[0].plot(t, col("ex_px"), color="tab:blue", alpha=0.35, lw=0.8, label="ex")
    ax[0].plot(t, col("ex_filtrado"), color="tab:blue", lw=1.5, label="ex filtrado")
    ax[0].plot(t, col("ey_px"), color="tab:orange", alpha=0.35, lw=0.8, label="ey")
    ax[0].plot(t, col("ey_filtrado"), color="tab:orange", lw=1.5, label="ey filtrado")
    ax[0].axhline(0, color="k", lw=0.5)
    ax[0].set_ylabel("error [px]")
    ax[0].legend(loc="upper right", fontsize=8, ncol=4)
    ax[0].set_title(os.path.basename(ruta))

    ax[1].plot(t, col("pan_grados"), color="tab:blue", label="pan (servo)")
    ax[1].plot(t, col("tilt_grados"), color="tab:orange", label="tilt (servo)")
    if "pan_objetivo" in filas[0]:
        ax[1].plot(t, col("pan_objetivo"), color="tab:blue", ls=":", lw=1, label="pan objetivo")
        ax[1].plot(t, col("tilt_objetivo"), color="tab:orange", ls=":", lw=1, label="tilt objetivo")
    ax[1].set_ylabel("ángulo [°]")
    ax[1].legend(loc="upper right", fontsize=8, ncol=2)

    fps = col("fps")
    ax[2].plot(t, fps, lw=0.8, color="tab:green")
    ax[2].axhline(8, color="tab:red", ls="--", lw=1, label="8 fps")
    validos = sorted(f for f in fps if f == f and f > 0)
    if validos:
        ax[2].set_ylim(0, min(max(validos) * 1.1, 60))
    ax[2].set_ylabel("fps")
    ax[2].legend(loc="upper right", fontsize=8)

    est = [ESTADOS.index(r["estado"]) if r["estado"] in ESTADOS else -1 for r in filas]
    ax[3].step(t, est, where="post", color="purple")
    ax[3].set_yticks(range(len(ESTADOS)))
    ax[3].set_yticklabels(ESTADOS, fontsize=8)
    ax[3].set_xlabel("tiempo [s]")

    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    salida = os.path.splitext(ruta)[0] + "_graficos.png"
    fig.savefig(salida, dpi=120)
    print(f"Gráfico guardado en {salida}")

    resumen = os.path.splitext(ruta)[0] + "_resumen.csv"
    if os.path.exists(resumen):
        print("\nResumen:")
        with open(resumen, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                print(f"  {r['metrica']:<42} {r['valor']:>10} {r['unidad']}")


if __name__ == "__main__":
    main()
