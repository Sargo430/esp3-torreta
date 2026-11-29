"""Genera urdf/pantilt.urdf (gemelo con las piezas STL):  python3 scripts/generar_urdf.py

Genera pantilt.urdf a partir de las medidas de los STL (mm, coordenadas de cada pieza).
Todas las piezas se exportaron con la misma orientación; el frente de la cámara es -X
de las piezas, así que se giran 180° (yaw) para que en ROS el frente sea +X."""
import math

PI = math.pi
def R(p):            # pieza (mm) -> ROS (m), con giro de 180° en Z
    x, y, z = p
    return (-x / 1000, -y / 1000, z / 1000)
def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def add(a, b): return tuple(x + y for x, y in zip(a, b))
def f(v): return " ".join(f"{x:.5f}" for x in v)

# ---- medidas tomadas de los STL (mm) ----
# base.stl: bolsillo del servo pan (cuerpo) x[-24.2, 0.9] y[-27.7, -15.1]; repisa de las pestañas z=2.9
PAN_B = (-6.7, -21.4, 18.0)        # eje del servo pan, a la altura de la bocina (estimado SG90)
BASE_FONDO_Z = -18.1
O_B = (PAN_B[0], PAN_B[1], BASE_FONDO_Z)   # origen de base_link: bajo el eje pan, en el piso
SERVO_PAN_CENTRO_B = (-12.2, -21.4, -1.75) # cuerpo SG90 (22.8 x 12.2 x 22.7)
# tilt.stl: agujero de la bocina pan en el piso del soporte
PAN_T = (-8.99, -12.0, -48.65)
TILT_T = (-3.7, -12.0, -32.6)      # eje del servo tilt (agujero de 7,3 mm en la pared y=+7)
SERVO_TILT_CENTRO_T = (-9.0, -38.15, -32.6)
# stand_camara.stl: agujeros de las placas (y=15: 7,3 mm lado servo; y=43: 4,95 mm)
TILT_S = (-40.92, 29.14, -97.62)
CAMARA_S = (-65.0, 29.14, -42.6)   # lente de la webcam, sobre la aleta (x -53.9..-50.9, tope z=-56.6)
# marco del actuador: pared x[-28.46, -25.0] con agujero tipo cerradura (círculo de 12 mm con
# centro y=29.14 z=-75.14) y por detrás un bolsillo de 12 x 22.7 mm (x[-25.0, -21.96]).
# El SG90 entra por atrás, su cara superior apoya en la pared y el eje (abajo) sale hacia la cámara.
ACT_PARED_X = -25.0                 # cara superior del SG90 apoyada aquí
ACT_S = (-31.0, 29.14, -75.14)      # bocina del actuador (eje ~6 mm delante de la pared)
SERVO_ACT_CENTRO_S = (ACT_PARED_X + 22.7 / 2, 29.14, -69.86)   # cuerpo SG90 en el bolsillo
SERVO_ACT_PESTANAS_S = (ACT_PARED_X + 4.3 + 1.25, 29.14, -69.86)
BARRA_LARGO = 35.0                  # barra horizontal, enganchada al centro (mm)

# ---- uniones ----
pan_joint = R(sub(PAN_B, O_B))
base_mesh = R(sub((0, 0, 0), O_B))
tilt_mesh = R(sub((0, 0, 0), PAN_T))            # en pan_link
tilt_joint = R(sub(TILT_T, PAN_T))
stand_mesh = R(sub((0, 0, 0), TILT_S))          # en tilt_link
camara_joint = R(sub(CAMARA_S, TILT_S))
act_joint = R(sub(ACT_S, TILT_S))
servo_pan = R(sub(SERVO_PAN_CENTRO_B, O_B))
servo_tilt = R(sub(SERVO_TILT_CENTRO_T, PAN_T))
servo_act = R(sub(SERVO_ACT_CENTRO_S, TILT_S))
servo_act_pest = R(sub(SERVO_ACT_PESTANAS_S, TILT_S))
torre_act = R(sub((ACT_PARED_X - 2.5, ACT_S[1], ACT_S[2]), TILT_S))   # torre de engranajes en la cerradura
eje_pan_z = (9.6 + PAN_B[2]) / 2 - BASE_FONDO_Z     # cilindro del eje entre la cúpula y la bocina

M = "package://pantilt_ros/meshes"
urdf = f"""<?xml version="1.0"?>
<!--
  Gemelo virtual con las piezas 3D impresas (meshes/*.stl, en mm -> escala 0.001).
  Convención ROS (REP 103): x adelante, y izquierda, z arriba. Medidas en metros.
  Las piezas se giran 180° (rpy z = pi) porque en el CAD la cámara mira hacia -X.

  base_link ── pan_joint (z) ── pan_link ── tilt_joint (y) ── tilt_link ──┬── camara_link
     base.stl                     tilt.stl                stand_camara.stl  └── actuador_joint (x) ── actuador_link (barra)

  Los servos SG90 y la barra del actuador se dibujan como cajas (no hay STL de ellos).
  Generado por scripts/generar_urdf.py: para ajustar una posición, cambia las medidas ahí.
-->
<robot name="camara_pantilt">

  <material name="pieza"><color rgba="0.92 0.92 0.90 1"/></material>
  <material name="servo"><color rgba="0.10 0.35 0.75 1"/></material>
  <material name="camara"><color rgba="0.08 0.08 0.08 1"/></material>
  <material name="lente"><color rgba="0.25 0.45 0.65 1"/></material>
  <material name="actuador"><color rgba="0.85 0.15 0.15 1"/></material>

  <!-- ===================== BASE (base.stl) + servo pan ===================== -->
  <link name="base_link">
    <visual>
      <origin xyz="{f(base_mesh)}" rpy="0 0 {PI:.5f}"/>
      <geometry><mesh filename="{M}/base.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="pieza"/>
    </visual>
    <visual>  <!-- servo pan (SG90) -->
      <origin xyz="{f(servo_pan)}"/>
      <geometry><box size="0.0228 0.0122 0.0227"/></geometry>
      <material name="servo"/>
    </visual>
    <visual>  <!-- eje del servo pan -->
      <origin xyz="0 0 {eje_pan_z / 1000:.5f}"/>
      <geometry><cylinder radius="0.0025" length="{(PAN_B[2] - 9.6) / 1000:.5f}"/></geometry>
      <material name="pieza"/>
    </visual>
  </link>

  <joint name="pan_joint" type="revolute">
    <parent link="base_link"/>
    <child link="pan_link"/>
    <origin xyz="{f(pan_joint)}"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.5708" upper="1.5708" effort="0.18" velocity="6.0"/>
  </joint>

  <!-- ===================== SOPORTE TILT (tilt.stl) + servo tilt ===================== -->
  <link name="pan_link">
    <visual>
      <origin xyz="{f(tilt_mesh)}" rpy="0 0 {PI:.5f}"/>
      <geometry><mesh filename="{M}/tilt.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="pieza"/>
    </visual>
    <visual>  <!-- servo tilt (SG90 horizontal, eje a lo largo de y) -->
      <origin xyz="{f(servo_tilt)}"/>
      <geometry><box size="0.0228 0.0227 0.0122"/></geometry>
      <material name="servo"/>
    </visual>
  </link>

  <joint name="tilt_joint" type="revolute">
    <parent link="pan_link"/>
    <child link="tilt_link"/>
    <origin xyz="{f(tilt_joint)}"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.5708" upper="1.5708" effort="0.18" velocity="6.0"/>
  </joint>

  <!-- ===================== STAND DE LA CÁMARA (stand_camara.stl) + servo actuador ===================== -->
  <link name="tilt_link">
    <visual>
      <origin xyz="{f(stand_mesh)}" rpy="0 0 {PI:.5f}"/>
      <geometry><mesh filename="{M}/stand_camara.stl" scale="0.001 0.001 0.001"/></geometry>
      <material name="pieza"/>
    </visual>
    <visual>  <!-- servo actuador (SG90 vertical en el bolsillo de atrás, eje abajo, apuntando a la cámara) -->
      <origin xyz="{f(servo_act)}"/>
      <geometry><box size="0.0227 0.0122 0.0228"/></geometry>
      <material name="servo"/>
    </visual>
    <visual>  <!-- pestañas del servo actuador -->
      <origin xyz="{f(servo_act_pest)}"/>
      <geometry><box size="0.0025 0.0122 0.0322"/></geometry>
      <material name="servo"/>
    </visual>
    <visual>  <!-- torre de engranajes que pasa por el agujero de la pared -->
      <origin xyz="{f(torre_act)}" rpy="0 1.5708 0"/>
      <geometry><cylinder radius="0.0058" length="0.005"/></geometry>
      <material name="servo"/>
    </visual>
  </link>

  <!-- ===================== CÁMARA (webcam sobre la aleta) ===================== -->
  <joint name="camara_joint" type="fixed">
    <parent link="tilt_link"/>
    <child link="camara_link"/>
    <origin xyz="{f(camara_joint)}"/>
  </joint>

  <!-- camara_link: x = eje óptico (hacia donde mira), y izquierda, z arriba -->
  <link name="camara_link">
    <visual>
      <origin xyz="-0.013 0 0"/>
      <geometry><box size="0.026 0.075 0.028"/></geometry>
      <material name="camara"/>
    </visual>
    <visual>
      <origin xyz="0.001 0 0" rpy="0 1.5708 0"/>
      <geometry><cylinder radius="0.008" length="0.004"/></geometry>
      <material name="lente"/>
    </visual>
  </link>

  <!-- ===================== ACTUADOR (barra horizontal) ===================== -->
  <joint name="actuador_joint" type="revolute">
    <parent link="tilt_link"/>
    <child link="actuador_link"/>
    <origin xyz="{f(act_joint)}"/>
    <axis xyz="1 0 0"/>  <!-- eje del servo apuntando hacia la cámara -->
    <limit lower="-0.5236" upper="0.5236" effort="0.18" velocity="6.0"/>  <!-- 60°..120° (reposo 90°) -->
  </joint>

  <link name="actuador_link">
    <visual>  <!-- bocina -->
      <origin xyz="0 0 0" rpy="0 1.5708 0"/>
      <geometry><cylinder radius="0.0035" length="0.003"/></geometry>
      <material name="pieza"/>
    </visual>
    <visual>  <!-- barra horizontal, enganchada al centro -->
      <origin xyz="0.0025 0 0"/>
      <geometry><box size="0.003 {BARRA_LARGO / 1000:.4f} 0.006"/></geometry>
      <material name="actuador"/>
    </visual>
  </link>

</robot>
"""
if __name__ == "__main__":
    import sys
    from pathlib import Path
    salida = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "urdf" / "pantilt.urdf"
    salida.write_text(urdf, encoding="utf-8")
    print(f"Escrito {salida}")
    print("Recuerda compilar:  cd ~/ros2_ws && python3 -m colcon build --packages-select pantilt_ros")
