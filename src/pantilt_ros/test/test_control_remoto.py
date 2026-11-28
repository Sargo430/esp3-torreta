"""Pruebas del árbitro AUTO / MANUAL (sin ROS):  python3 -m pytest test/"""
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pantilt_ros.control_remoto import ArbitroActuador  # noqa: E402


def cfg():
    return SimpleNamespace(act_reposo=90.0, act_activo=120.0, act_min=60.0, act_max=120.0,
                           remoto_timeout=3.0)


def test_auto_sigue_al_seguimiento():
    a = ArbitroActuador(cfg())
    assert a.decidir(False, 0.0) == (90.0, "AUTO", "")
    assert a.decidir(True, 0.1)[0] == 120.0
    assert a.activo()


def test_manual_con_limites():
    a = ArbitroActuador(cfg())
    a.recibir_manual(True, 1.0)
    assert a.decidir(True, 1.0) == (90.0, "MANUAL", "MANUAL_ON")   # el seguimiento ya no manda
    a.recibir_angulo(150.0, 1.1)
    assert a.decidir(True, 1.1)[0] == 120.0                         # recortado
    a.recibir_angulo(30.0, 1.2)
    assert a.decidir(False, 1.2)[0] == 60.0                         # recortado al otro lado
    assert a.activo()                                               # 60° también es "actuando"
    a.recibir_angulo(105.0, 1.3)
    assert a.decidir(False, 1.3)[0] == 105.0
    assert a.comandos_manuales == 3


def test_volver_a_auto_y_timeout():
    a = ArbitroActuador(cfg())
    a.recibir_manual(True, 0.0)
    a.decidir(False, 0.0)
    a.recibir_manual(False, 2.0)
    assert a.decidir(True, 2.0) == (120.0, "AUTO", "MANUAL_OFF")
    a.recibir_manual(True, 3.0)
    a.decidir(False, 3.0)
    a.recibir_angulo(110.0, 4.0)
    assert a.decidir(False, 6.9) == (110.0, "MANUAL", "")           # 2.9 s sin mensajes: sigue
    ang, modo, ev = a.decidir(False, 7.1)                            # 3.1 s: ESP32 perdida
    assert (ang, modo, ev) == (90.0, "AUTO", "REMOTO_PERDIDO")
    assert not a.activo()
    assert a.perdidas_remoto == 1
    a.cerrar(8.0)
    assert abs(a.t_manual - (2.0 + 4.1)) < 1e-9
