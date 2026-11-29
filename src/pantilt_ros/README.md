# pantilt_ros — Cámara pan/tilt con ROS 2 + gemelo virtual en RViz

Misma cámara que sigue rostros (Raspberry Pi 5, webcam USB, YOLO11n-face NCNN,
servos SG90), ahora separada en **nodos de ROS 2 Lyrical Luth**, con un
**tercer servo que hace de actuador** y un **gemelo virtual en RViz** que se
mueve igual que los servos reales.

La lógica de control es la misma que ya funcionaba (control por ángulo absoluto
con compensación del retardo, zona muerta con histéresis, movimiento suave,
bloqueo del objetivo, Kalman opcional, Haar opcional) y el CSV tiene el mismo
formato, más la columna `actuador`.

```
                 /image_raw               /pantilt/detecciones            /pantilt/comando
  ┌────────┐  (sensor_msgs/Image)  ┌──────────┐ (Detection2DArray) ┌─────────┐ [pan,tilt,vel] ┌────────┐
  │ camara │ ────────────────────▶ │ detector │ ──────────────────▶│ control │ ─────────────▶ │ servos │──▶ GPIO12/13/18
  └────────┘          │            └──────────┘                    └─────────┘ /actuador/     └────────┘
     webcam           │                 YOLO11n-face                 │  ▲  CSV    comando (Bool)    │
                      └──────────────────────────────────────────────┘  │                          │ /joint_states
                                                                        └──────────────────────────┤ (50 Hz)
                                                                                                   ▼
                       RViz (gemelo) ◀── /tf ◀── robot_state_publisher ◀── URDF de la torreta
                       + /pantilt/imagen (cámara anotada) + /pantilt/rostro (flecha hacia el rostro)
```

| Nodo | Qué hace | Publica | Suscribe |
|---|---|---|---|
| `camara` | lee la webcam (MJPG, 4 buffers, 640×480) | `/image_raw` | — |
| `detector` | YOLO11n-face con el código base `detectar_rostros.py` | `/pantilt/detecciones`, `/pantilt/detector_ms` | `/image_raw` |
| `control` | elige el objetivo, calcula el error, zona muerta, decide el actuador (AUTO/MANUAL), guarda el CSV | `/pantilt/comando`, `/actuador/objetivo`, `/actuador/modo`, `/actuador/estado`, `/pantilt/error`, `/pantilt/estado`, `/pantilt/imagen`, `/pantilt/rostro` | `/pantilt/detecciones`, `/joint_states`, `/image_raw`, `/control_remoto/manual`, `/control_remoto/angulo` |
| `servos` | mueve pan/tilt (PWM por hardware) y el actuador | `/joint_states`, `/pantilt/angulos`, `/actuador/angulo` | `/pantilt/comando`, `/actuador/objetivo` |
| `control_remoto` (ESP32, micro-ROS) | touch: AUTO/MANUAL y ángulo del actuador | `/control_remoto/manual`, `/control_remoto/angulo` | `/actuador/modo`, `/actuador/angulo`, `/pantilt/estado` |
| `robot_state_publisher` | convierte los ángulos en la pose del modelo 3D | `/tf`, `/robot_description` | `/joint_states` |

Servicio: `/pantilt/recentrar` (std_srvs/Trigger) suelta el objetivo y vuelve al centro.

---

## 1. Tercer servo (actuador)

**Conexión** (el SG90 tiene 3 cables):

| Cable del servo | Va a |
|---|---|
| naranjo / amarillo (señal) | **GPIO18 = pin físico 12** |
| rojo (+5 V) | 5 V de la **fuente externa** de los servos (no del pin 5 V de la Pi) |
| café / negro (GND) | GND de la fuente **y** un GND de la Pi (tierra común) |

GPIO18 queda libre porque el PWM por hardware usa GPIO12/13
(`dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4`). **No** quites `pin=12` y
`pin2=13` del overlay: sin ellos el PWM toma GPIO18/19 y choca con el actuador.

**Qué simula:** un actuador que se activa cuando la cámara está apuntando al
objetivo (por ejemplo, un disparo de foto, una "torreta" o un saludo):

- `act_modo: "mantener"` (por defecto): se activa (90° → 120°, o hacia 60° si `act_activo: 60`) cuando el rostro
  lleva `act_tiempo_centrado` = 1 s centrado, y vuelve a reposo cuando el rostro
  sale del centro por más de 0.5 s o se pierde el objetivo.
- `act_modo: "pulso"`: se activa 1 s una sola vez por cada vez que centra.

Usa lgpio (pulsos de 50 Hz por software) y corta el pulso después de moverse (no tiembla). Los ángulos y
tiempos están en `config/pantilt.yaml`.

**Límites del actuador:** reposo (centro) 90°, mínimo 60°, máximo 120°
(`act_reposo`, `act_min`, `act_max`): puede actuar hacia los dos lados. En AUTO el
seguimiento lo lleva a `act_activo` (120°; pon 60 para el otro lado). Cualquier
ángulo fuera de 60°-120° se recorta antes de mandarlo al servo, venga del control,
de la ESP32 o de `calibrar`.

### Control remoto táctil ESP32 (bonificación micro-ROS)

Una **ESP32-2424S012C** (pantalla redonda táctil) es un nodo de ROS 2 con
micro-ROS: con el touch se pasa de **AUTO** (el actuador lo mueve el seguimiento)
a **MANUAL** (lo mueve el arco táctil, 60°-120°, reposo 90°). La Raspberry decide quién manda,
recorta el ángulo, lo registra en el CSV (`modo_actuador`, `act_angulo`) y vuelve
sola a AUTO si la ESP32 deja de dar señales por `remoto_timeout` = 3 s.
Firmware, agente y pasos: carpeta **`control_remoto_esp32`** (su README).

```bash
ros2 launch pantilt_ros pantilt.launch.py microros:=true     # + agente micro-ROS (UDP 8888)
```

El resumen del CSV agrega `modo_manual_veces`, `tiempo_modo_manual`,
`comandos_manuales` y `control_remoto_perdido`.

---

## 2. Instalación en la Raspberry Pi 5 (Ubuntu + ROS 2 Lyrical)

```bash
# 2.1 Paquetes de ROS 2 y del sistema
sudo apt update
sudo apt install ros-lyrical-vision-msgs ros-lyrical-robot-state-publisher \
                 ros-lyrical-rviz2 ros-lyrical-joint-state-publisher-gui \
                 python3-colcon-common-extensions python3-venv \
                 python3-gpiozero python3-lgpio v4l-utils

# 2.2 Espacio de trabajo
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
unzip ~/Descargas/pantilt_ros.zip        # queda ~/ros2_ws/src/pantilt_ros

# 2.3 Entorno de Python para YOLO (ve también los paquetes de ROS)
python3 -m venv --system-site-packages ~/venv_pantilt
source ~/venv_pantilt/bin/activate
pip install ultralytics ncnn "opencv-python>=4.10,<5"
#   OpenCV 5 no trae CascadeClassifier (Haar): por eso "<5".

# 2.4 Modelo YOLO11n-face exportado a NCNN -> ~/modelos/yolov11n-face_ncnn_model
#     (descarga el .pt, instala pnnx si falta, exporta y prueba el modelo)
python3 ~/ros2_ws/src/pantilt_ros/scripts/exportar_ncnn.py
#     o, si ya tienes la carpeta exportada:  mkdir -p ~/modelos && cp -r yolov11n-face_ncnn_model ~/modelos/

# 2.5 Compilar
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
python3 -m colcon build                  # con el venv ACTIVADO
source install/setup.bash
```

> Compila con `python3 -m colcon build` y el venv activado: así los nodos se
> instalan con el Python del venv y encuentran ultralytics y ncnn.
> Cada vez que cambies un `.py` o el `.yaml`, vuelve a ejecutar `python3 -m colcon build`.

Para no escribir lo mismo en cada terminal, agrega al final de `~/.bashrc`:

```bash
source /opt/ros/lyrical/setup.bash
source ~/venv_pantilt/bin/activate
source ~/ros2_ws/install/setup.bash
```

**PWM por hardware** (igual que antes): la línea
`dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4` en `/boot/firmware/config.txt`
bajo `[all]`, y después de cada reinicio:

```bash
sudo ~/ros2_ws/src/pantilt_ros/scripts/habilitar_pwm.sh
```

Si el actuador da error de permisos con `/dev/gpiochip*`, revisa con
`ls -l /dev/gpiochip*` qué grupo tiene y agrega tu usuario a ese grupo
(`sudo usermod -aG <grupo> $USER`, y cierra sesión).

---

## 3. Parámetros y calibración

Todos están en `config/pantilt.yaml`, con los mismos nombres que `config.py`
de la versión sin ROS. **Copia ahí los valores que te funcionaron** (FOV medido,
zona muerta, `invertir_pan`, límites del tilt, ruta del modelo). Después de
editar: `python3 -m colcon build`.

### Calibrar los 3 servos (`calibrar.py`)

Con `pantilt.launch.py` **cerrado** (usan los mismos pines):

```bash
ros2 launch pantilt_ros gemelo.launch.py      # terminal 1: RViz (opcional)
ros2 run pantilt_ros calibrar                 # terminal 2: comandos
```

| Comando | Qué hace |
|---|---|
| `p 100`, `t 80`, `a 110` | mueve pan / tilt / actuador a ese ángulo |
| `p+`, `p- 5`, `t+`, `a-` | mueve ±1° (o lo que indiques) |
| `c` | todo al centro (actuador a 90°) |
| `x` | actuador reposo ↔ activo |
| `b` | barrido de pan y tilt dentro de los límites |
| `r` | relaja los servos (sin pulso) |
| `pc`, `tc` | marca la posición actual como centro de pan / tilt |
| `pmin`, `pmax`, `tmin`, `tmax` | marca la posición actual como límite |
| `ar`, `aa` | marca la posición actual del actuador como reposo / activo |
| `ip`, `it` | invierte pan / tilt (si el gemelo gira al revés que la cámara real) |
| `v` | muestra los valores |
| `g` | guarda lo marcado en `config/pantilt.yaml` (deja una copia `.bak`) |
| `q` | sale y deja todo al centro |

Lee los valores de `~/ros2_ws/src/pantilt_ros/config/pantilt.yaml` y guarda ahí
mismo; después de guardar: `cd ~/ros2_ws && python3 -m colcon build`.
El actuador nunca sale de 60°-120°: `a 150` lo deja en 120° y `a 30` en 60°. Mientras calibras,
el gemelo en RViz se mueve igual que los servos, así se puede comprobar que
giran hacia el mismo lado. Sin hardware:
`ros2 run pantilt_ros calibrar --ros-args -p servos:=sim -p act_backend:=sim`.

---

## 4. Ejecutar

```bash
ros2 launch pantilt_ros pantilt.launch.py
```

Abre RViz con el gemelo. Al terminar (Ctrl+C) los servos vuelven al centro y
el nodo `control` imprime las métricas y guarda los CSV en `~/pantilt_logs/`.

Opciones (las vacías usan lo del YAML):

```bash
ros2 launch pantilt_ros pantilt.launch.py rviz:=false          # sin RViz (para medir fps)
ros2 launch pantilt_ros pantilt.launch.py kalman:=true         # bonificación: Kalman
ros2 launch pantilt_ros pantilt.launch.py detector:=haar       # bonificación: Haar
ros2 launch pantilt_ros pantilt.launch.py act_modo:=pulso
ros2 launch pantilt_ros pantilt.launch.py servos:=sim act_backend:=sim fuente:=video.mp4   # sin hardware
```

**Simulación completa sin hardware (cámara virtual):**

```bash
ros2 launch pantilt_ros pantilt.launch.py servos:=sim act_backend:=sim fuente:=sim:$HOME/video_con_rostros.mp4
```

Con `fuente:=sim:<video>` el video se pone en el centro de una escena con
grilla y la cámara virtual recorta lo que vería según los ángulos del gemelo.
El lazo queda cerrado: el gemelo gira hacia el rostro, el rostro se centra, el
actuador se activa y, si el rostro desaparece, vuelve al centro. Sirve para
mostrar el sistema funcionando cuando no hay Raspberry o servos a mano (con
`fuente:=video.mp4`, en cambio, la imagen no responde a los servos).

### El gemelo virtual en RViz

El modelo usa las **piezas impresas** (`meshes/base.stl`, `tilt.stl`, `stand_camara.stl`);
los SG90, la webcam y la barra del actuador se dibujan como cajas. El servo actuador va en
el bolsillo de atrás del stand, con el eje abajo apuntando hacia la cámara, y la barra
horizontal está enganchada por el centro (largo en `BARRA_LARGO`, 35 mm). Las posiciones de los
ejes están en `scripts/generar_urdf.py` (en mm, medidas sobre los STL): si algo no calza,
cambia la medida ahí, ejecuta `python3 scripts/generar_urdf.py` y vuelve a compilar.

- **Modelo 3D** de la torreta (base, servo pan, soporte en U, servo tilt,
  webcam y el servo actuador con su barra roja). Se mueve con los ángulos de
  `/joint_states`, que publica el nodo `servos` 50 veces por segundo.
- **Barra roja**: el actuador; horizontal en reposo (90°), gira sobre su centro hasta 60° o 120°.
- **Flecha**: dirección desde la cámara hacia el rostro seguido (verde =
  centrado, naranja = corrigiendo). Desaparece si no hay objetivo.
- **Panel "Camara (anotada)"**: la imagen con los rostros, el objetivo, la
  zona muerta, el estado y "ACTUADOR ACTIVO".
- **Ejes TF** de `base_link`, `camara_link` y `actuador_link`.

Si en RViz el modelo gira al lado contrario que la cámara real, cambia
`invertir_pan` / `invertir_tilt` (deben ser los mismos que hacen que el
seguimiento real funcione; el gemelo usa esos mismos signos).

Solo el modelo, sin hardware, para mostrarlo con deslizadores:

```bash
ros2 launch pantilt_ros gemelo.launch.py sliders:=true
```

RViz en otro computador (misma red, mismo `ROS_DOMAIN_ID`) mientras la Pi corre
`pantilt.launch.py rviz:=false`:

```bash
ros2 launch pantilt_ros gemelo.launch.py rsp:=false
```

---

## 5. Comandos útiles para la evaluación

```bash
ros2 node list
ros2 topic list
ros2 topic hz /image_raw                 # fps de la cámara
ros2 topic hz /pantilt/detecciones       # fps del detector (≥ 8)
ros2 topic echo /pantilt/error           # error ex, ey en px (z = 1 si está centrado)
ros2 topic echo /pantilt/estado
ros2 topic echo /actuador/estado
ros2 topic echo /joint_states
ros2 service call /pantilt/recentrar std_srvs/srv/Trigger
rqt_graph                                # dibujo de nodos y tópicos (para la presentación)
ros2 bag record /pantilt/error /pantilt/estado /joint_states /actuador/estado
ros2 run rqt_plot rqt_plot /pantilt/error/point/x /pantilt/error/point/y
```

Analizar el CSV con los mismos gráficos de antes:

```bash
python3 ~/ros2_ws/src/pantilt_ros/scripts/analizar_log.py ~/pantilt_logs/<archivo>.csv
```

El resumen (`*_resumen.csv`) trae las mismas métricas de antes más
`activaciones_actuador` y `tiempo_actuador_activo`.

---

## 6. Problemas comunes

| Síntoma | Causa / solución |
|---|---|
| `No module named 'ultralytics'` | el venv no estaba activado al compilar: actívalo y `python3 -m colcon build` otra vez |
| `cv2 has no attribute CascadeClassifier` | se instaló OpenCV 5: `pip install "opencv-python>=4.10,<5"` |
| `No encuentro el modelo` | revisa `modelo:` en `config/pantilt.yaml` y vuelve a compilar |
| La Pi se congela / se cierra por falta de memoria | Ubuntu no trae swap: crea uno de 2 GB (ver abajo). Prueba también `rviz:=false` |
| Menos fps que sin ROS | prueba `rviz:=false`; RViz con la imagen usa CPU de la Pi |
| Los servos no se mueven | `sudo .../habilitar_pwm.sh` después de cada reinicio |
| El actuador no se mueve | señal en GPIO18 (pin 12), GND común con la Pi, 5 V de la fuente externa |
| RViz muestra el modelo blanco / "No transform" | falta `robot_state_publisher` o el nodo `servos` no está corriendo |

### Swap en Ubuntu (Raspberry Pi)

```bash
sudo fallocate -l 2G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
free -h        # debe aparecer Swap: 2.0Gi
```

Solo el nodo `detector` carga YOLO/PyTorch; los demás nodos usan una versión
liviana de `ultralytics` (ver `pantilt_ros/nucleo/__init__.py`), así cada uno
ocupa unos pocos MB en vez de cientos.

