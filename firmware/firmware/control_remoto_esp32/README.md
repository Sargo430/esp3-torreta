# Control remoto táctil con micro-ROS (bonificación)

Placa **ESP32-2424S012C** (ESP32-C3, pantalla redonda de 1,28" GC9A01 de 240×240,
touch CST816, WiFi). Es un **nodo de ROS 2** (micro-ROS) que se conecta por WiFi a
la Raspberry y permite tomar el control del tercer servo (actuador) con el touch.

```
ESP32-2424S012C (micro-ROS)                   Raspberry Pi 5 (ROS 2 Lyrical)
  touch ── /control_remoto/manual (Bool) ──┐
        ── /control_remoto/angulo (Float32)┤  micro_ros_agent (UDP 8888)
                                           └─▶ control_node: decide AUTO / MANUAL
                                                 └─ /actuador/objetivo ─▶ servos_node ─▶ GPIO18 (60°-120°)
  pantalla ◀── /actuador/modo, /actuador/angulo, /pantilt/estado ◀─┘          └─▶ /joint_states ─▶ RViz
```

- **AUTO**: el actuador lo mueve el seguimiento (se activa con el rostro centrado).
- **MANUAL**: manda el touch: el **arco** del borde elige el ángulo (60°-120°, se
  dibuja desde el reposo 90° arriba) y los botones **◀ 60** / **120 ▶** llevan el
  actuador a ese lado; tocarlo otra vez lo vuelve al reposo (90°).
- La Raspberry **decide** quién manda, recorta siempre a 60°-120°, lo guarda en el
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
  arco │   [< 60]  [120 >]       │ arco  actuar a un lado (otra vez = reposo 90°)
       │        SIGUIENDO        │       estado del seguimiento de rostros
        ╲       Pi: MANUAL      ╱        modo que aplica la Raspberry
          └───────────────────┘
```

---

## 0. Opción rápida: grabar el firmware ya compilado (Windows, sin compilar)

`control_remoto_completo.bin` es este mismo firmware ya compilado. No trae ninguna
red ni clave: el WiFi y la IP de la Pi se configuran **por USB** después de grabarlo.

1. Conecta la placa por USB. En el *Administrador de dispositivos* → *Puertos (COM y LPT)*
   aparece como **Dispositivo serie USB (COM5)** o similar.
2. Abre la terminal de ESP-IDF (VS Code: `Ctrl+Shift+P` → **ESP-IDF: Open ESP-IDF Terminal**),
   ve a la carpeta del `.bin` y graba:
   ```
   python -m esptool --chip esp32c3 -p COM5 -b 460800 write_flash 0x0 control_remoto_completo.bin
   ```
   Si no conecta: mantén **BOOT** apretado, conecta el USB, suelta BOOT y repite.
3. Abre la consola de la placa (misma terminal):
   ```
   python -m serial.tools.miniterm COM5 115200
   ```
   y escribe (Enter después de cada línea):
   ```
   ssid NombreDeTuRed
   clave TuClave
   agente 192.168.1.50
   ver
   reiniciar
   ```
   `agente` es la IP de la Raspberry (`hostname -I` en la Pi). Para salir: `Ctrl+]`.
   La configuración queda guardada en la placa; solo se repite si cambias de red.

En la pantalla, con "SIN WIFI" se muestra la red configurada, y con "SIN AGENTE ROS"
la IP de la Pi que está buscando. Luego sigue en la sección 4 (agente en la Raspberry).

## 1. Instalar ESP-IDF (en tu computador, una sola vez)

> **Compila en Linux** (la Raspberry con Ubuntu sirve, o WSL2 en Windows). En Windows
> nativo la compilación de micro-ROS falla: usa scripts de `sh` y mezcla rutas `D:/` y
> `/d/` (error `micro_ros_dev/install/local_setup.sh: No such file or directory`).
> Ver "Compilar en la Raspberry" más abajo.

Necesitas **ESP-IDF v5.5** (es con la que se probó este firmware).

**VS Code (extensión "ESP-IDF" v2 o superior):** la instalación ahora la hace el
*ESP-IDF Installation Manager* (EIM); el antiguo "Configure ESP-IDF Extension" ya no existe.

1. `Ctrl+Shift+P` → **ESP-IDF: Open ESP-IDF Installation Manager** → instala
   **v5.5.x** con el chip **ESP32-C3**.
   - En Ubuntu, si VS Code está instalado con *snap*, la ventana del instalador no
     abre: elige **Run EIM in Terminal**, o instala VS Code desde el `.deb` oficial.
2. Reinicia VS Code y abre **esta carpeta** (`Archivo → Abrir carpeta →
   control_remoto_esp32`), no la raíz del repo: los botones de compilar/grabar solo
   aparecen con un proyecto ESP-IDF abierto.
3. `Ctrl+Shift+P` → **ESP-IDF: Select Current ESP-IDF Version** → v5.5.
4. `Ctrl+Shift+P` → **ESP-IDF: Set Espressif Device Target** → `esp32c3`.

**Por terminal (Linux), sin VS Code:**
```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v5.5.6 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32c3
. ~/esp/esp-idf/export.sh          # en cada terminal nueva
```

**Dependencias de micro-ROS** (una vez), en el entorno de ESP-IDF: en VS Code,
`Ctrl+Shift+P` → **ESP-IDF: Open ESP-IDF Terminal**; o en la terminal después del `export.sh`:

```bash
pip install catkin_pkg colcon-common-extensions lark "empy==3.3.4"
```

> No hagas `source /opt/ros/.../setup.bash` en esa terminal: micro-ROS se compila
> sin el ROS 2 del sistema cargado.

En Linux, para poder grabar la placa: `sudo usermod -aG dialout $USER` y cierra sesión.

### Compilar en la Raspberry (Ubuntu, arm64)

En una terminal **limpia** (sin ROS ni el venv de YOLO cargados):

```bash
env -i HOME=$HOME TERM=$TERM PATH=/usr/local/bin:/usr/bin:/bin bash --norc
sudo apt install git wget flex bison gperf python3-venv cmake ninja-build ccache \
                 libffi-dev libssl-dev dfu-util libusb-1.0-0
mkdir -p ~/esp && cd ~/esp
git clone -b v5.5.6 --recursive --depth 1 --shallow-submodules https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32c3
. ~/esp/esp-idf/export.sh
pip install catkin_pkg colcon-common-extensions lark "empy==3.3.4"
sudo usermod -aG dialout $USER          # una vez; luego cierra sesión
```

Cada vez que quieras compilar: terminal limpia (primera línea) y `. ~/esp/esp-idf/export.sh`.

## 2. Configurar WiFi e IP de la Raspberry

Averigua la IP de la Pi: en la Pi, `hostname -I` (por ejemplo `192.168.1.50`).
Pi y ESP32 deben estar en la **misma red WiFi** (2,4 GHz: el ESP32-C3 no usa 5 GHz).

Crea tu archivo de WiFi a partir del ejemplo (**antes de la primera compilación**):

```bash
cp sdkconfig.wifi.ejemplo sdkconfig.wifi
nano sdkconfig.wifi        # SSID, clave e IP de la Raspberry
```

`sdkconfig.wifi` está en el `.gitignore`: tu clave no se sube al repositorio.
También se puede cambiar después con `idf.py menuconfig` → *micro-ROS Settings*, o
sin recompilar por la consola USB (`ssid`, `clave`, `agente`, ver la sección 0),
que tiene prioridad sobre lo compilado.
Si ya compilaste y cambias `sdkconfig.wifi`, borra el archivo `sdkconfig` para que lo relea.

## 3. Compilar y grabar

En VS Code: botones de la barra inferior **Build**, **Flash** y **Monitor** (o el
ícono de la llama, que hace los tres), eligiendo antes el puerto (ícono del enchufe).

En la terminal de ESP-IDF:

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
