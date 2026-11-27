# Control remoto táctil con micro-ROS (bonificación)

Placa **ESP32-2424S012C** (ESP32-C3, pantalla redonda de 1,28" GC9A01 de 240×240,
touch CST816, WiFi). Es un **nodo de ROS 2** (micro-ROS) que se conecta por WiFi a
la Raspberry y permite tomar el control del tercer servo (actuador) con el touch.

```
ESP32-2424S012C (micro-ROS)                   Raspberry Pi 5 (ROS 2 Lyrical)
  touch ── /control_remoto/manual (Bool) ──┐
        ── /control_remoto/angulo (Float32)┤  micro_ros_agent (UDP 8888)
                                           └─▶ control_node: decide AUTO / MANUAL
                                                 └─ /actuador/objetivo ─▶ servos_node ─▶ GPIO18 (90°-120°)
  pantalla ◀── /actuador/modo, /actuador/angulo, /pantilt/estado ◀─┘          └─▶ /joint_states ─▶ RViz
```

- **AUTO**: el actuador lo mueve el seguimiento (se activa con el rostro centrado).
- **MANUAL**: manda el touch: el **arco** del borde elige el ángulo (90°-120°) y el
  **botón central** alterna reposo ↔ activo.
- La Raspberry **decide** quién manda, recorta siempre a 90°-120°, lo guarda en el
  CSV (`modo_actuador`, `act_angulo`) y lo muestra en el gemelo.
- **Seguridad**: si la ESP32 se apaga o pierde el WiFi, en 3 s (`remoto_timeout`)
  la Raspberry vuelve sola a AUTO. La ESP32 muestra "SIN WIFI" / "SIN AGENTE ROS"
  y reconecta sola cuando la Pi vuelve.

## Pantalla

![Pantallas: sin conexión, AUTO y MANUAL](docs/pantallas.png)

```
          ┌───────────────────┐
        ╱    [ AUTO/MANUAL ]    ╲        botón de modo
       │          104°           │       ángulo REAL del actuador
  arco │      [  ACTIVAR  ]      │ arco  botón central (solo en MANUAL)
       │        SIGUIENDO        │       estado del seguimiento de rostros
        ╲       Pi: MANUAL      ╱        modo que aplica la Raspberry
          └───────────────────┘
```

---

## 1. Instalar ESP-IDF (en tu computador, una sola vez)

Necesitas **ESP-IDF v5.4 o v5.5**. La forma más simple:

- **VS Code** + extensión **"ESP-IDF"** de Espressif → *Configure ESP-IDF Extension*
  → *Express* → versión **v5.5.x**.
- O por terminal (Linux):
  ```bash
  mkdir -p ~/esp && cd ~/esp
  git clone -b v5.5.6 --recursive https://github.com/espressif/esp-idf.git
  cd esp-idf && ./install.sh esp32c3
  . ~/esp/esp-idf/export.sh          # en cada terminal nueva
  ```

micro-ROS necesita además, **dentro del entorno de ESP-IDF** (después del `export.sh`):

```bash
pip install catkin_pkg colcon-common-extensions lark "empy==3.3.4"
```

> No hagas `source /opt/ros/.../setup.bash` en la misma terminal: la compilación
> de micro-ROS debe hacerse sin el ROS 2 del sistema cargado.

## 2. Configurar WiFi e IP de la Raspberry

Averigua la IP de la Pi: en la Pi, `hostname -I` (por ejemplo `192.168.1.50`).
Pi y ESP32 deben estar en la **misma red WiFi** (2,4 GHz: el ESP32-C3 no usa 5 GHz).

Crea tu archivo de WiFi a partir del ejemplo (**antes de la primera compilación**):

```bash
cp sdkconfig.wifi.ejemplo sdkconfig.wifi
nano sdkconfig.wifi        # SSID, clave e IP de la Raspberry
```

`sdkconfig.wifi` está en el `.gitignore`: tu clave no se sube al repositorio.
También se puede cambiar después con `idf.py menuconfig` → *micro-ROS Settings*.
Si ya compilaste y cambias `sdkconfig.wifi`, borra el archivo `sdkconfig` para que lo relea.

## 3. Compilar y grabar

```bash
cd control_remoto_esp32
idf.py set-target esp32c3
idf.py build                       # la 1.ª vez tarda (descarga y compila micro-ROS)
idf.py -p /dev/ttyACM0 flash monitor     # en Windows: -p COM5 (el que aparezca)
```

Para salir del monitor: `Ctrl+]`. En el monitor verás `Conectado al agente ...`
cuando la Raspberry tenga el agente corriendo.

Si no aparece el puerto: mantén apretado **BOOT**, conecta el USB, suelta BOOT y
vuelve a intentar.

## 4. En la Raspberry: el agente micro-ROS

El agente es el puente entre la ESP32 (micro-ROS) y ROS 2. Se compila una vez
(Lyrical aún no tiene paquete apt de micro-ROS; se usa la rama `rolling`):

```bash
deactivate 2>/dev/null                  # sin el venv de YOLO
sudo apt install ros-dev-tools
mkdir -p ~/microros_ws/src && cd ~/microros_ws/src
git clone -b rolling https://github.com/micro-ROS/micro-ROS-Agent.git
git clone -b rolling https://github.com/micro-ROS/micro_ros_msgs.git
cd ~/microros_ws
source /opt/ros/lyrical/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -y
MAKEFLAGS=-j2 colcon build --parallel-workers 1    # ~15-25 min en la Pi 5
echo 'source ~/microros_ws/install/setup.bash' >> ~/.bashrc
```

Probarlo solo:

```bash
source ~/microros_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

Con la ESP32 encendida debe aparecer `session established`, y en otra terminal:

```bash
ros2 node list                     # aparece /control_remoto
ros2 topic echo /control_remoto/manual
```

**Si el firewall está activo** (`sudo ufw status` dice *active*):
`sudo ufw allow 8888/udp`.

## 5. Todo junto

```bash
ros2 launch pantilt_ros pantilt.launch.py microros:=true
```

lanza también el agente. Toca **AUTO → MANUAL** en la pantalla: en la terminal de
la Pi aparece `MANUAL_ON`, el gemelo en RViz sigue al arco y el CSV registra
`modo_actuador = MANUAL`.

Comandos útiles para mostrar en la evaluación:

```bash
ros2 topic echo /actuador/modo
ros2 topic echo /actuador/angulo
ros2 topic hz /control_remoto/manual       # ~2 Hz: "señal de vida" de la ESP32
rqt_graph                                  # la ESP32 aparece como nodo /control_remoto
```

## 6. Si algo no se ve bien

Todo se ajusta en `idf.py menuconfig` → **Control remoto pan/tilt** → *Pantalla y touch*:

| Síntoma | Opción |
|---|---|
| Imagen al revés / en espejo | *Pantalla: espejo en X / Y* |
| Rojo y azul cambiados | *Pantalla: orden de colores BGR* |
| Colores "negativos" | *Pantalla: invertir colores* |
| El toque cae en otro lugar | Activa *Mostrar dónde se tocó*, mira el monitor serie y ajusta *Touch: espejo X/Y* o *intercambiar X e Y* |
| El touch no responde y el monitor dice "No se pudo iniciar el touch" | `CONFIG_ESP_LCD_TOUCH_CST816S_DISABLE_READ_ID` (ya viene activado) |
| "SIN WIFI" | SSID/clave, red de 2,4 GHz |
| "SIN AGENTE ROS" | IP de la Pi, agente corriendo, firewall (puerto 8888/udp) |

Pines de la placa (fijos): LCD SCLK 6, MOSI 7, CS 10, DC 2, luz 3; touch SDA 4,
SCL 5, INT 0, RST 1.
