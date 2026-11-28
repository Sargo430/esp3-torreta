"""
Calibración de los 3 servos con el gemelo en RViz.

    Terminal 1:  ros2 launch pantilt_ros gemelo.launch.py      (RViz, opcional)
    Terminal 2:  ros2 run pantilt_ros calibrar

    Sin hardware:  ros2 run pantilt_ros calibrar --ros-args -p servos:=sim -p act_backend:=sim

Mueve pan, tilt y el actuador escribiendo comandos, publica /joint_states para
que el gemelo se mueva igual que los servos reales, y guarda los valores
marcados en config/pantilt.yaml.

No se puede usar al mismo tiempo que pantilt.launch.py (los dos usarían los
mismos pines): cierra ese launch antes.

El actuador SIEMPRE queda entre act_min y act_max (60°-120°, reposo 90°): un ángulo fuera
de ese rango se recorta.
"""
import dataclasses
import re
import shutil
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from pantilt_ros import nucleo  # noqa: F401
from pantilt_ros.conversiones import JOINTS, servo_a_joints
from pantilt_ros.parametros import _convertir, _tipo_base, cargar_config
from actuador import ServoActuador
from servos import crear_backend

AYUDA = """
Mover:
  p <g>   pan a <g> grados          p+ / p-   pan ±1° (p+ 5 = +5°)
  t <g>   tilt a <g> grados         t+ / t-   tilt ±1°
  a <g>   actuador a <g> grados     a+ / a-   actuador ±1°   (siempre entre {amin:g}° y {amax:g}°)
  c       todo al centro            x         actuador reposo <-> activo
  b       barrido de pan y tilt dentro de los límites
  r       relajar (sin pulso)
Marcar la posición ACTUAL como:
  pc  tc          centro de pan / tilt
  pmin pmax       límites del pan        tmin tmax   límites del tilt
  ar  aa          reposo / activo del actuador
  ip  it          invertir pan / tilt (si el gemelo gira al revés que la cámara real)
Otros:
  v   ver valores      g   guardar en el YAML      h   ayuda      q   salir
"""

REVISAR = """Qué revisar:
  1. 'c': la cámara debe mirar al frente y el brazo del actuador quedar en reposo.
     Si no, mueve con p/t hasta que mire al frente y marca 'pc' y 'tc'.
  2. Con p/t busca dónde el soporte choca y marca pmin/pmax/tmin/tmax un poco antes.
  3. Compara la cámara real con RViz al hacer 'p+ 10': deben girar hacia el mismo lado.
     Si giran al revés, 'ip' (lo mismo con 't+ 10' e 'it').
  4. 'x' debe levantar el brazo del actuador. Ajusta con a/a+/a- y marca 'ar'/'aa'.
  5. 'g' guarda, y después:  cd ~/ros2_ws && python3 -m colcon build
"""

GUARDABLES = ["pan_centro", "tilt_centro", "pan_min", "pan_max", "tilt_min", "tilt_max",
              "invertir_pan", "invertir_tilt", "act_reposo", "act_activo"]


def _formato(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    return f"{v:.1f}"


def actualizar_yaml(ruta, valores):
    """Cambia `clave: valor` en el YAML conservando comentarios y sangría.
    Las claves que no están se agregan al final de ros__parameters."""
    ruta = Path(ruta)
    texto = ruta.read_text(encoding="utf-8")
    shutil.copy(ruta, ruta.with_name(ruta.name + ".bak"))
    faltan = []
    for clave, v in valores.items():
        patron = re.compile(rf"^(\s+{re.escape(clave)}:\s*)([^#\n]*?)(\s*)(#.*)?$", re.M)
        nuevo = _formato(v)

        def reemplazo(m):
            if not m.group(4):                         # sin comentario
                return m.group(1) + nuevo
            ancho = len(m.group(2)) + len(m.group(3))  # mantener alineado el comentario
            return m.group(1) + nuevo + " " * max(1, ancho - len(nuevo)) + m.group(4)

        if patron.search(texto):
            texto = patron.sub(reemplazo, texto, count=1)
        else:
            faltan.append(f"    {clave}: {_formato(v)}")
    if faltan:
        texto = texto.rstrip("\n") + "\n\n    # ---------- calibrar ----------\n" + "\n".join(faltan) + "\n"
    ruta.write_text(texto, encoding="utf-8")


def aplicar_yaml(cfg, ruta):
    """Carga en cfg los valores del YAML de pantilt (ros2 run no lo lee solo).
    Lo que se pase con  --ros-args -p clave:=valor  tiene prioridad."""
    import typing
    import yaml
    with open(ruta, encoding="utf-8") as f:
        datos = yaml.safe_load(f) or {}
    params = {}
    for bloque in datos.values():
        if isinstance(bloque, dict):
            params.update(bloque.get("ros__parameters", {}) or {})
    de_consola = set(re.findall(r"([A-Za-z_]\w*):=", " ".join(sys.argv)))
    tipos = typing.get_type_hints(type(cfg))
    campos = {f.name for f in dataclasses.fields(cfg)}
    for clave, valor in params.items():
        if clave in campos and clave not in de_consola and valor is not None:
            setattr(cfg, clave, _convertir(valor, _tipo_base(tipos[clave])))


class NodoCalibrar(Node):
    def __init__(self):
        super().__init__("calibrar")
        self.cfg = c = cargar_config(self)
        self.declare_parameter("yaml", "~/ros2_ws/src/pantilt_ros/config/pantilt.yaml")
        self.ruta_yaml = Path(self.get_parameter("yaml").value).expanduser()
        if not self.ruta_yaml.exists():
            # ¿quedó el paquete en otra carpeta dentro de ~/ros2_ws/src?
            otros = sorted((Path.home() / "ros2_ws" / "src").glob("**/pantilt_ros/config/pantilt.yaml"))
            if otros:
                self.ruta_yaml = otros[0]
        if self.ruta_yaml.exists():
            aplicar_yaml(c, self.ruta_yaml)
            self.get_logger().info(f"Valores de {self.ruta_yaml}")
        else:
            from ament_index_python.packages import get_package_share_directory
            instalado = Path(get_package_share_directory("pantilt_ros")) / "config" / "pantilt.yaml"
            aplicar_yaml(c, instalado)
            self.get_logger().warning(f"No encuentro {self.ruta_yaml}: uso {instalado} y al guardar "
                                   "solo te mostraré las líneas para copiar.")

        # ¿Ya hay alguien moviendo los servos?
        time.sleep(1.0)
        if self.count_publishers("joint_states") > 0:
            raise RuntimeError("Ya hay un nodo publicando /joint_states (¿pantilt.launch.py?).\n"
                               "Ciérralo antes de calibrar: los dos usarían los mismos pines.")

        self.servos = crear_backend(c)         # directo, sin movimiento suave
        self.act = ServoActuador(c)
        self.pan, self.tilt = c.pan_centro, c.tilt_centro
        self.servos.mover(self.pan, self.tilt)
        self.marcados = {}
        self.aviso_q = False
        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(0.04, self.publicar)
        self.get_logger().info(f"Pan/tilt: {self.servos.nombre} | actuador: {c.act_backend} "
                               f"(límites {c.act_min:g}°-{c.act_max:g}°)")

    def publicar(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINTS)
        js.position = servo_a_joints(self.cfg, self.pan, self.tilt, self.act.posicion())
        self.pub.publish(js)

    # ---------------------------------------------------------------- acciones
    def mover(self, pan=None, tilt=None, avisar=True):
        c = self.cfg
        if pan is not None:
            self.pan = min(max(pan, 0.0), 180.0)
            if avisar and not c.pan_min <= self.pan <= c.pan_max:
                print(f"  (pan fuera de los límites actuales {c.pan_min:g}-{c.pan_max:g}°)")
        if tilt is not None:
            self.tilt = min(max(tilt, 0.0), 180.0)
            if avisar and not c.tilt_min <= self.tilt <= c.tilt_max:
                print(f"  (tilt fuera de los límites actuales {c.tilt_min:g}-{c.tilt_max:g}°)")
        self.servos.mover(self.pan, self.tilt)

    def mover_actuador(self, angulo):
        usado = self.act.ir_a(angulo, forzar=True)
        if abs(usado - angulo) > 1e-6:
            print(f"  actuador limitado a {usado:g}° (rango {self.cfg.act_min:g}-{self.cfg.act_max:g}°)")

    def barrido(self):
        c = self.cfg
        for desde, hasta, eje in ((c.pan_min, c.pan_max, "pan"), (c.tilt_min, c.tilt_max, "tilt")):
            centro = c.pan_centro if eje == "pan" else c.tilt_centro
            recorrido = [*range(int(centro), int(desde) - 1, -2), *range(int(desde), int(hasta) + 1, 2),
                         *range(int(hasta), int(centro) - 1, -2)]
            for ang in recorrido:
                if eje == "pan":
                    self.mover(pan=ang, avisar=False)
                else:
                    self.mover(tilt=ang, avisar=False)
                time.sleep(0.03)
        self.mover(c.pan_centro, c.tilt_centro)

    def marcar(self, clave):
        c = self.cfg
        if clave in ("invertir_pan", "invertir_tilt"):
            v = not getattr(c, clave)
        elif clave.startswith("pan_"):
            v = round(self.pan, 1)
        elif clave.startswith("tilt_"):
            v = round(self.tilt, 1)
        else:
            v = round(self.act.objetivo, 1)
        setattr(c, clave, v)
        self.marcados[clave] = v
        print(f"  {clave} = {_formato(v)}" + ("   (sin guardar: 'g' para guardar)"))

    def ver(self):
        c = self.cfg
        print(f"  ahora:     pan {self.pan:.1f}°  tilt {self.tilt:.1f}°  actuador {self.act.objetivo:.1f}°")
        print(f"  pan:       centro {c.pan_centro:g}  min {c.pan_min:g}  max {c.pan_max:g}  "
              f"invertir {_formato(c.invertir_pan)}")
        print(f"  tilt:      centro {c.tilt_centro:g}  min {c.tilt_min:g}  max {c.tilt_max:g}  "
              f"invertir {_formato(c.invertir_tilt)}")
        print(f"  actuador:  reposo {c.act_reposo:g}  activo {c.act_activo:g}  "
              f"(límites {c.act_min:g}-{c.act_max:g})")
        if self.marcados:
            print("  sin guardar: " + ", ".join(f"{k}={_formato(v)}" for k, v in self.marcados.items()))

    def guardar(self):
        if not self.marcados:
            print("  No has marcado nada todavía.")
            return
        c = self.cfg
        problemas = []
        if not c.pan_min < c.pan_centro < c.pan_max:
            problemas.append("pan_centro debe quedar entre pan_min y pan_max")
        if not c.tilt_min < c.tilt_centro < c.tilt_max:
            problemas.append("tilt_centro debe quedar entre tilt_min y tilt_max")
        if problemas:
            print("  No guardé:\n   - " + "\n   - ".join(problemas))
            return
        if not self.ruta_yaml.exists():
            print(f"  No encuentro {self.ruta_yaml}. Copia estas líneas a tu YAML:")
            for k, v in self.marcados.items():
                print(f"    {k}: {_formato(v)}")
            return
        actualizar_yaml(self.ruta_yaml, self.marcados)
        print(f"  Guardado en {self.ruta_yaml} (copia anterior: {self.ruta_yaml.name}.bak)")
        print("  Para usarlo:  cd ~/ros2_ws && python3 -m colcon build")
        self.marcados.clear()

    def cerrar(self):
        c = self.cfg
        try:
            self.servos.mover(c.pan_centro, c.tilt_centro)
            self.act.ir_a(c.act_reposo, forzar=True)
            time.sleep(0.5)
        finally:
            self.servos.cerrar()
            self.act.cerrar()


MARCAS = {"pc": "pan_centro", "tc": "tilt_centro", "pmin": "pan_min", "pmax": "pan_max",
          "tmin": "tilt_min", "tmax": "tilt_max", "ar": "act_reposo", "aa": "act_activo",
          "ip": "invertir_pan", "it": "invertir_tilt"}


def ejecutar(nodo, linea):
    """Ejecuta un comando. Devuelve False para salir."""
    c = nodo.cfg
    partes = linea.strip().lower().split()
    if not partes:
        return True
    cmd, arg = partes[0], partes[1] if len(partes) > 1 else None
    try:
        num = float(arg) if arg is not None else None
    except ValueError:
        print("  El valor debe ser un número")
        return True

    if cmd == "q":
        if nodo.marcados and not nodo.aviso_q:
            print("  Hay valores sin guardar ('g' para guardar). Escribe q otra vez para salir igual.")
            nodo.aviso_q = True
            return True
        return False
    nodo.aviso_q = False
    if cmd in ("p", "t", "a") and num is None:
        print(f"  Falta el ángulo, por ejemplo: {cmd} 100")
    elif cmd == "p":
        nodo.mover(pan=num)
    elif cmd == "t":
        nodo.mover(tilt=num)
    elif cmd == "a":
        nodo.mover_actuador(num)
    elif cmd in ("p+", "p-", "t+", "t-", "a+", "a-"):
        paso = (num if num is not None else 1.0) * (1 if cmd[1] == "+" else -1)
        if cmd[0] == "p":
            nodo.mover(pan=nodo.pan + paso)
        elif cmd[0] == "t":
            nodo.mover(tilt=nodo.tilt + paso)
        else:
            nodo.mover_actuador(nodo.act.objetivo + paso)
    elif cmd == "c":
        nodo.mover(c.pan_centro, c.tilt_centro)
        nodo.act.ir_a(c.act_reposo, forzar=True)
    elif cmd == "x":
        activo = abs(nodo.act.objetivo - nodo.act.limitar(c.act_activo)) < 0.5
        nodo.act.ir_a(c.act_reposo if activo else c.act_activo, forzar=True)
        print(f"  actuador {'en reposo' if activo else 'ACTIVO'} ({nodo.act.objetivo:g}°)")
    elif cmd == "b":
        nodo.barrido()
    elif cmd == "r":
        nodo.servos.relajar()
        nodo.act.relajar()
        print("  servos sin pulso (el próximo comando los vuelve a mover)")
    elif cmd in MARCAS:
        nodo.marcar(MARCAS[cmd])
    elif cmd == "v":
        nodo.ver()
    elif cmd == "g":
        nodo.guardar()
    elif cmd in ("h", "?", "ayuda"):
        print(AYUDA.format(amin=c.act_min, amax=c.act_max))
        print(REVISAR)
    else:
        print("  Comando no reconocido ('h' = ayuda)")
    return True


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C lo maneja este programa
    try:
        nodo = NodoCalibrar()
    except (RuntimeError, PermissionError, ValueError) as e:
        print(f"\nError: {e}")
        rclpy.shutdown()
        return
    ejecutor = SingleThreadedExecutor()
    ejecutor.add_node(nodo)
    parar = threading.Event()

    def girar():                     # publica /joint_states mientras se escriben comandos
        while not parar.is_set():
            ejecutor.spin_once(timeout_sec=0.1)

    hilo = threading.Thread(target=girar, daemon=True)
    hilo.start()

    c = nodo.cfg
    print(AYUDA.format(amin=c.act_min, amax=c.act_max))
    print(REVISAR)
    try:
        while True:
            linea = input(f"[pan {nodo.pan:5.1f}  tilt {nodo.tilt:5.1f}  act {nodo.act.objetivo:5.1f}] > ")
            if not ejecutar(nodo, linea):
                break
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        nodo.cerrar()
        parar.set()
        hilo.join(timeout=2.0)
        ejecutor.shutdown()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
