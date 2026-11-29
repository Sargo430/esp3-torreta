from glob import glob

from setuptools import setup

PAQUETE = "pantilt_ros"

setup(
    name=PAQUETE,
    version="1.0.0",
    packages=[PAQUETE, f"{PAQUETE}.nucleo"],
    package_data={f"{PAQUETE}.nucleo": ["*.xml"]},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PAQUETE}"]),
        (f"share/{PAQUETE}", ["package.xml"]),
        (f"share/{PAQUETE}/launch", glob("launch/*.launch.py")),
        (f"share/{PAQUETE}/urdf", glob("urdf/*.urdf")),
        (f"share/{PAQUETE}/meshes", glob("meshes/*.stl")),
        (f"share/{PAQUETE}/rviz", glob("rviz/*.rviz")),
        (f"share/{PAQUETE}/config", glob("config/*.yaml")),
        (f"share/{PAQUETE}/scripts", glob("scripts/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Estudiante",
    maintainer_email="tu_correo@ejemplo.com",
    description="Cámara pan/tilt que sigue rostros con YOLO y gemelo virtual en RViz",
    license="MIT",
    entry_points={
        "console_scripts": [
            f"camara = {PAQUETE}.camara_node:main",
            f"detector = {PAQUETE}.detector_node:main",
            f"control = {PAQUETE}.control_node:main",
            f"servos = {PAQUETE}.servos_node:main",
            f"calibrar = {PAQUETE}.calibrar:main",
        ],
    },
)
