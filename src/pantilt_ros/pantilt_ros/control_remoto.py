"""
Quién manda el actuador: el seguimiento (AUTO) o el control remoto táctil (MANUAL).

El control remoto es la ESP32-2424S012C con micro-ROS. Publica:
  /control_remoto/manual  (std_msgs/Bool)     true = quiere el modo manual   (2 veces por segundo)
  /control_remoto/angulo  (std_msgs/Float32)  ángulo pedido con el arco táctil (60°-120°)

Reglas:
  - MANUAL solo mientras la ESP32 lo pida y siga dando señales de vida: si pasan
    `remoto_timeout` segundos sin mensajes, se vuelve a AUTO (un control
    desconectado nunca se queda con el actuador).
  - En MANUAL el ángulo es el último pedido por el touch.
  - En AUTO es act_activo cuando el seguimiento lo activa (rostro centrado) y
    act_reposo si no. En MANUAL puede ir a cualquier lado del reposo (60° o 120°).
  - Siempre se recorta a [act_min, act_max] (60°-120°, reposo 90°).

Sin ROS: se puede probar con pruebas unitarias (ver tests/).
"""

AUTO, MANUAL = "AUTO", "MANUAL"


class ArbitroActuador:
    def __init__(self, cfg):
        self.cfg = cfg
        self.timeout = cfg.remoto_timeout
        self.modo = AUTO
        self.t_ultimo = None          # último mensaje del control remoto
        self.pide_manual = False
        self.angulo_manual = self.limitar(cfg.act_reposo)
        self.objetivo = self.limitar(cfg.act_reposo)
        # métricas
        self.comandos_manuales = 0
        self.cambios_a_manual = 0
        self.perdidas_remoto = 0
        self.t_manual = 0.0
        self._t_desde = None

    def limitar(self, angulo):
        return min(max(float(angulo), self.cfg.act_min), self.cfg.act_max)

    @property
    def remoto_conectado(self):
        return self.t_ultimo is not None

    # ---------------------------------------------------------- mensajes
    def recibir_manual(self, manual, t):
        self.t_ultimo = t
        self.pide_manual = bool(manual)

    def recibir_angulo(self, angulo, t):
        self.t_ultimo = t
        ang = self.limitar(angulo)
        if self.modo == MANUAL and abs(ang - self.angulo_manual) > 0.05:
            self.comandos_manuales += 1
        self.angulo_manual = ang

    # ---------------------------------------------------------- decisión
    def decidir(self, activo_auto, t):
        """Devuelve (angulo_objetivo, modo, evento). Llamar seguido (≥ 5 Hz)."""
        evento = ""
        vivo = self.t_ultimo is not None and (t - self.t_ultimo) <= self.timeout
        if self.t_ultimo is not None and not vivo:
            evento = "REMOTO_PERDIDO" if self.modo == MANUAL else ""
            if self.modo == MANUAL:
                self.perdidas_remoto += 1
            self.t_ultimo = None          # se considera desconectado
            self.pide_manual = False

        quiere = MANUAL if (vivo and self.pide_manual) else AUTO
        if quiere != self.modo:
            if quiere == MANUAL:
                self.cambios_a_manual += 1
                self._t_desde = t
                evento = evento or "MANUAL_ON"
            else:
                if self._t_desde is not None:
                    self.t_manual += t - self._t_desde
                self._t_desde = None
                evento = evento or "MANUAL_OFF"
            self.modo = quiere

        if self.modo == MANUAL:
            self.objetivo = self.angulo_manual
        else:
            self.objetivo = self.limitar(self.cfg.act_activo if activo_auto else self.cfg.act_reposo)
        return self.objetivo, self.modo, evento

    def activo(self):
        """True si el actuador está fuera del reposo (hacia cualquiera de los dos lados)."""
        return abs(self.objetivo - self.limitar(self.cfg.act_reposo)) > 0.5

    def cerrar(self, t):
        if self.modo == MANUAL and self._t_desde is not None:
            self.t_manual += t - self._t_desde
            self._t_desde = None

    def resumen(self):
        return [("modo_manual_veces", self.cambios_a_manual, ""),
                ("tiempo_modo_manual", self.t_manual, "s"),
                ("comandos_manuales", self.comandos_manuales, ""),
                ("control_remoto_perdido", self.perdidas_remoto, "")]
