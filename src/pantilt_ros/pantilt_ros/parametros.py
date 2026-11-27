"""
Parámetros de ROS 2 <-> Config.

Cada campo de Config (nucleo/config.py) se declara como parámetro del nodo con
el mismo nombre y su valor por defecto. Así todos los nodos leen el mismo
archivo config/pantilt.yaml y se puede cambiar cualquier valor con
    ros2 launch pantilt_ros pantilt.launch.py ...   o   --ros-args -p kp:=0.8

Los campos que en Config pueden ser None se declaran con un valor "vacío"
(-1 para números, "" para texto) que significa None.
"""
import dataclasses
import os
import typing

from rcl_interfaces.msg import ParameterDescriptor

from pantilt_ros import nucleo  # noqa: F401  (agrega el núcleo a sys.path)
from config import Config

VACIO = {int: -1, float: -1.0, str: ""}


def _tipo_base(tipo):
    args = [a for a in typing.get_args(tipo) if a is not type(None)]
    return args[0] if args else tipo


def _convertir(valor, tipo):
    if tipo is bool:
        if isinstance(valor, str):
            return valor.strip().lower() in ("true", "1", "si", "sí", "yes")
        return bool(valor)
    if tipo is int:
        return int(valor)
    if tipo is float:
        return float(valor)
    if tipo is str:
        return str(valor)
    return valor


def cargar_config(nodo):
    """Declara un parámetro por cada campo de Config y devuelve la Config resultante."""
    cfg = Config()
    tipos = typing.get_type_hints(Config)
    desc = ParameterDescriptor(dynamic_typing=True)   # acepta 1 o 1.0 en el YAML
    for campo in dataclasses.fields(Config):
        tipo = _tipo_base(tipos[campo.name])
        defecto = getattr(cfg, campo.name)
        es_opcional = defecto is None
        nodo.declare_parameter(campo.name, VACIO.get(tipo, "") if es_opcional else defecto, desc)
        valor = nodo.get_parameter(campo.name).value
        if valor is None or (es_opcional and valor in (-1, -1.0, "")):
            valor = None
        else:
            valor = _convertir(valor, tipo)
        setattr(cfg, campo.name, valor)
    for campo in ("modelo", "carpeta_logs", "fuente"):
        v = getattr(cfg, campo)
        if isinstance(v, str) and v.startswith("~"):
            setattr(cfg, campo, os.path.expanduser(v))
    return cfg
