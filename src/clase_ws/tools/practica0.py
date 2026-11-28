#!/usr/bin/env python3
"""Práctica 0 (sin ROS): discretización del modelo y lazo digital.

  python3 tools/practica0.py            # tablas en la terminal
  python3 tools/practica0.py --plot     # además, figuras (necesita matplotlib)

1) Error de Euler, trapezoidal y exacta en el círculo del ejemplo 2.5
   (v = 0.5 m/s, w = 1 rad/s), medido tras media vuelta.
2) Control de orientación w = K*e con ZOH: e(k+1) = (1 - K*Ts) e(k).
"""
import math
import sys


def paso(q, v, w, Ts, metodo):
    x, y, phi = q
    if metodo == 'euler':                                   # ec. 2.5
        return x + v * Ts * math.cos(phi), y + v * Ts * math.sin(phi), phi + w * Ts
    if metodo == 'trapezoidal':                             # ec. 2.6
        m = phi + w * Ts / 2
        return x + v * Ts * math.cos(m), y + v * Ts * math.sin(m), phi + w * Ts
    if metodo == 'exacta':                                  # ec. 2.7 (forma con sinc)
        h = w * Ts / 2
        ds = v * Ts * (math.sin(h) / h if abs(h) > 1e-9 else 1.0)
        return x + ds * math.cos(phi + h), y + ds * math.sin(phi + h), phi + w * Ts
    raise ValueError(metodo)


def integrar(Ts, metodo, v=0.5, w=1.0, T=math.pi):
    n = round(T / Ts)
    Ts = T / n
    q = (0.0, 0.0, 0.0)
    tray = [q]
    for _ in range(n):
        q = paso(q, v, w, Ts, metodo)
        tray.append(q)
    xa, ya = v / w * math.sin(w * T), v / w * (1 - math.cos(w * T))   # solución analítica
    return math.hypot(q[0] - xa, q[1] - ya), tray


def lazo_orientacion(K, Ts, e0=1.0, pasos=12, w_max=None):
    """Error de orientación del lazo digital w = K*e (opcionalmente saturado)."""
    e, serie = e0, [e0]
    for _ in range(pasos):
        w = K * e
        if w_max is not None:
            w = max(-w_max, min(w_max, w))
        e = e - Ts * w               # phi(k+1) = phi(k) + Ts*w ; e = phi_ref - phi
        serie.append(e)
    return serie


def main():
    print('1) Error de posición tras media vuelta (v = 0.5 m/s, w = 1 rad/s)\n')
    print(f"{'Ts [s]':>8} {'Euler [mm]':>12} {'Trapezoidal [mm]':>18} {'Exacta [mm]':>12}")
    for Ts in (0.01, 0.033, 0.1, 0.3):
        errs = [integrar(Ts, m)[0] * 1000 for m in ('euler', 'trapezoidal', 'exacta')]
        print(f'{Ts:>8} {errs[0]:>12.3f} {errs[1]:>18.4f} {errs[2]:>12.6f}')

    print('\n2) Lazo de orientación w = K*e con ZOH (e0 = 1 rad)\n')
    for K, Ts in ((5, 0.03), (20, 0.033), (15, 0.1), (20, 0.1), (25, 0.1)):
        s = lazo_orientacion(K, Ts)
        print(f'K = {K:>3}, Ts = {Ts:<5} K*Ts = {K * Ts:4.2f}  polo z = {1 - K * Ts:+5.2f}  '
              f"e(k): {' '.join(f'{x:+.2f}' for x in s[:8])}")

    if '--plot' in sys.argv:
        import matplotlib.pyplot as plt
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.5))
        Ts = 0.3
        for m in ('euler', 'trapezoidal', 'exacta'):
            _, tray = integrar(Ts, m, T=2 * math.pi)
            a1.plot([p[0] for p in tray], [p[1] for p in tray], marker='o', ms=3, label=m)
        a1.set_title(f'Círculo con Ts = {Ts} s')
        a1.axis('equal')
        a1.legend()
        for K in (5, 15, 20, 25):
            a2.plot(lazo_orientacion(K, 0.1, pasos=20), marker='o', ms=3, label=f'K·Ts = {K * 0.1:.1f}')
        a2.set_ylim(-3, 3)
        a2.set_title('Error de orientación, Ts = 0.1 s')
        a2.set_xlabel('k')
        a2.legend()
        plt.tight_layout()
        plt.show()


if __name__ == '__main__':
    main()
