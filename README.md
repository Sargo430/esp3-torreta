# Cámara pan/tilt que sigue rostros — ROS 2 + gemelo virtual + control remoto micro-ROS

Raspberry Pi 5 + webcam USB + 3 servos SG90. Detecta rostros con **YOLO11n-face
(NCNN)**, elige un objetivo y lo sigue con pan/tilt. Si lo pierde, vuelve al centro
y espera. Corre sobre **ROS 2 Lyrical**, tiene un **gemelo virtual en RViz** y un
**control remoto táctil ESP32 con micro-ROS** para el tercer servo (actuador).

## Estructura del repositorio

```
ros2_ws/                          ← raíz del repo
├── src/
│   └── pantilt_ros/              paquete ROS 2: nodos, URDF, RViz, launch, config
├── firmware/
│   └── control_remoto_esp32/     ESP-IDF: ESP32-2424S012C con micro-ROS y LVGL
├── dependencias.repos            paquetes externos (vision_msgs)
├── .gitignore
└── README.md
```

Instrucciones detalladas: [`src/pantilt_ros/README.md`](src/pantilt_ros/README.md) y
[`firmware/control_remoto_esp32/README.md`](firmware/control_remoto_esp32/README.md).

## Inicio rápido (Raspberry Pi 5, Ubuntu + ROS 2 Lyrical)

```bash
git clone <URL-del-repo> ~/ros2_ws
cd ~/ros2_ws
sudo apt install python3-vcstool ros-dev-tools
vcs import src < dependencias.repos            # vision_msgs (si no está por apt)

# 1) vision_msgs, sin el venv
source /opt/ros/lyrical/setup.bash
colcon build --packages-select vision_msgs

# 2) entorno de YOLO y paquete pantilt_ros
python3 -m venv --system-site-packages ~/yolo_env
source ~/yolo_env/bin/activate
pip install ultralytics ncnn "opencv-python>=4.10,<5"
python3 src/pantilt_ros/scripts/exportar_ncnn.py           # modelo -> ~/modelos
python3 -m colcon build --packages-select pantilt_ros
source install/setup.bash

# 3) ejecutar
sudo src/pantilt_ros/scripts/habilitar_pwm.sh               # después de cada reinicio
ros2 launch pantilt_ros pantilt.launch.py                   # + microros:=true con la ESP32
```

## Qué no está en el repo (y cómo obtenerlo)

| Qué | Cómo |
|---|---|
| `build/`, `install/`, `log/` | se generan con `colcon build` |
| `vision_msgs` | `vcs import src < dependencias.repos` |
| Modelo YOLO (`*_ncnn_model/`, `*.pt`) | `src/pantilt_ros/scripts/exportar_ncnn.py` |
| Registros CSV de las sesiones | se guardan en `~/pantilt_logs/` |
| WiFi e IP de la Pi para la ESP32 | copiar `sdkconfig.wifi.ejemplo` a `sdkconfig.wifi` |
