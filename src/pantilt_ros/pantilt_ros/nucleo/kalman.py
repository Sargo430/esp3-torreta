"""
Filtro de Kalman de velocidad constante para la dirección del rostro (un eje).

Estado:  x = [θ, ω]   (ángulo absoluto del rostro en grados y su velocidad en °/s)
Modelo:  θ(t+dt) = θ(t) + ω·dt     ω(t+dt) = ω(t) + ruido de aceleración
Medida:  z = θ + ruido                (lo que entrega YOLO, ya convertido a grados)

Para qué sirve en el seguimiento
--------------------------------
Sin predicción, la cámara apunta a donde ESTABA el rostro cuando se tomó la
foto; si la persona camina, la cámara siempre va detrás. Con Kalman se estima
también la velocidad y se apunta a donde ESTARÁ el rostro cuando el servo llegue:

    objetivo = θ̂ + ω̂ · (tiempo desde la foto + tiempo que tarda el servo)

Además el filtro suaviza el ruido de las cajas de YOLO (reemplaza al filtro EMA).

Parámetros
----------
q : intensidad del ruido de aceleración [(°/s²)²]. Mayor = reacciona más rápido
    a cambios de dirección, pero filtra menos el ruido.
r : varianza del ruido de medida [°²]. Mayor = confía menos en cada detección.
"""


class KalmanEje:
    def __init__(self, q=400.0, r=0.15, v_max=90.0):
        self.q, self.r, self.v_max = q, r, v_max
        self.x = None              # [θ, ω]
        self.P = None              # covarianza 2x2 como [[a, b], [b, c]]
        self.t = None

    def reiniciar(self):
        self.x = self.P = self.t = None

    @property
    def iniciado(self):
        return self.x is not None

    def _predecir_a(self, t):
        dt = t - self.t
        if dt <= 0:
            return
        th, w = self.x
        a, b, c = self.P[0][0], self.P[0][1], self.P[1][1]
        # x = F x
        self.x = [th + w * dt, w]
        # P = F P Fᵀ + Q   (F = [[1, dt], [0, 1]])
        a2 = a + 2 * dt * b + dt * dt * c
        b2 = b + dt * c
        c2 = c
        q = self.q
        a2 += q * dt ** 4 / 4
        b2 += q * dt ** 3 / 2
        c2 += q * dt ** 2
        self.P = [[a2, b2], [b2, c2]]
        self.t = t

    def actualizar(self, z, t):
        """Incorpora una medida z (grados) tomada en el instante t."""
        if self.x is None:
            self.x = [z, 0.0]
            self.P = [[self.r, 0.0], [0.0, 100.0]]   # velocidad desconocida al inicio
            self.t = t
            return
        if t > self.t:
            self._predecir_a(t)
        a, b, c = self.P[0][0], self.P[0][1], self.P[1][1]
        s = a + self.r                   # innovación: H P Hᵀ + R
        k0, k1 = a / s, b / s            # ganancia de Kalman
        y = z - self.x[0]
        w = self.x[1] + k1 * y
        w = max(-self.v_max, min(self.v_max, w))
        self.x = [self.x[0] + k0 * y, w]
        self.P = [[(1 - k0) * a, (1 - k0) * b], [(1 - k0) * b, c - k1 * b]]

    def posicion(self):
        return self.x[0]

    def velocidad(self):
        return self.x[1]

    def prediccion(self, horizonte):
        """Ángulo estimado `horizonte` segundos después de la última medida."""
        return self.x[0] + self.x[1] * horizonte
