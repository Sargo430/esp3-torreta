"""
Bloqueo del objetivo entre cuadros.

elegir_objetivo() del código base elige el rostro más grande EN CADA CUADRO.
Si hay dos personas de tamaño parecido, el "más grande" puede alternar entre
ellas y la cámara saltaría de una a otra. Por eso:

  - Sin objetivo: se adquiere con elegir_objetivo() (el más grande).
  - Con objetivo: en cada cuadro se busca la MISMA persona (por superposición
    IoU o por cercanía al último centro) y se ignoran los demás rostros.
    La posición esperada se corre según lo que giró la cámara, incluso en los
    cuadros en que YOLO no lo detectó.

Los rostros son los dict que entrega detectar(): caja, conf, centro, area.
"""
import math

import detectar_rostros as base


def iou(a, b):
    ax1, ay1, ax2, ay2 = a["caja"]
    bx1, by1, bx2, by2 = b["caja"]
    iw = max(0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    union = a["area"] + b["area"] - inter
    return inter / union if union > 0 else 0.0


def tamano(r):
    x1, y1, x2, y2 = r["caja"]
    return max(x2 - x1, y2 - y1)


class SelectorObjetivo:
    def __init__(self, iou_min=0.15, distancia_max=1.5):
        self.iou_min = iou_min
        self.distancia_max = distancia_max
        self.objetivo = None      # último dict asociado al objetivo
        self.id = 0               # cuántos objetivos se han adquirido
        self.cuadros_sin_ver = 0

    @property
    def bloqueado(self):
        return self.objetivo is not None

    def liberar(self):
        self.objetivo = None
        self.cuadros_sin_ver = 0
        self._mov = 0.0

    @staticmethod
    def _correr(r, dx, dy):
        x1, y1, x2, y2 = r["caja"]
        return dict(r, caja=(x1 + dx, y1 + dy, x2 + dx, y2 + dy),
                    centro=(r["centro"][0] + dx, r["centro"][1] + dy))

    def _asociar(self, rostros, mov):
        prev = self.objetivo                     # ya corrido a donde debería estar
        pcx, pcy = prev["centro"]
        tam = tamano(prev)
        # Ventana de búsqueda: ~1 tamaño de rostro (evita confundirlo con otra persona),
        # más lo que se movió la cámara (la predicción del giro no es exacta),
        # más un margen si lleva algunos cuadros sin verse (la persona pudo moverse).
        limite = (self.distancia_max * tam + 0.5 * mov
                  + 0.1 * tam * min(self.cuadros_sin_ver, 5))
        mejor, mejor_score = None, float("-inf")
        for r in rostros:
            s_iou = iou(prev, r)
            dist = math.hypot(r["centro"][0] - pcx, r["centro"][1] - pcy)
            if s_iou < self.iou_min and dist > limite:
                continue
            ratio = min(r["area"], prev["area"]) / max(r["area"], prev["area"], 1)
            score = s_iou + max(0.0, 1 - dist / (limite + 1e-6)) + 0.5 * ratio
            if score > mejor_score:
                mejor, mejor_score = r, score
        return mejor

    def actualizar(self, rostros, desplazamiento=(0.0, 0.0)):
        """Devuelve el dict del objetivo en este cuadro (uno de `rostros`) o None.

        desplazamiento: (dx, dy) en px que se espera que se haya movido la imagen por el
        último giro de los servos (ControladorPanTilt.desplazamiento_esperado()).
        """
        if not self.bloqueado:
            r = base.elegir_objetivo(rostros)
            if r is not None:
                self.objetivo, self.cuadros_sin_ver = r, 0
                self.id += 1
            return r

        # La cámara se mueve aunque el rostro no se haya detectado en este cuadro:
        # la posición esperada se corre SIEMPRE, así no se pierde el rastro al girar.
        dx, dy = desplazamiento
        self.objetivo = self._correr(self.objetivo, dx, dy)
        self._mov = getattr(self, "_mov", 0.0) * 0.5 + math.hypot(dx, dy)

        r = self._asociar(rostros, self._mov) if rostros else None
        if r is None:
            self.cuadros_sin_ver += 1
            return None
        self.objetivo, self.cuadros_sin_ver = r, 0
        return r
