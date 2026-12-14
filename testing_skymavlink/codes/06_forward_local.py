# decola, anda 2 metros pra frente usando NED local (ele mesmo é o 0) e pousa

"""06 — goto_local(). VOA.

Depois do takeoff, a posição atual vira o "zero". "Frente" é pra onde o
nariz do drone está apontando, então converte 2 m pra frente em quanto é
pro norte e quanto é pro leste usando o yaw, e manda ele ir pra lá.

NED: +N norte, +E leste, +D pra baixo (altura é negativa).
"""

import math

from skymavlink import SkyMAVLink

ENDPOINT = 'serial:/dev/ttyAMA0:921600'    # Rasp -> FC por UART (TX/RX na TELEM)
# ENDPOINT = 'serial:/dev/ttyACM0:115200'   # Rasp -> FC direto por USB
# ENDPOINT = 'udpout:127.0.0.1:14552'       # Rasp, atrás do mavp2p
# ENDPOINT = 'tcp:127.0.0.1:5760'           # SITL
ALT = 1.5         # m acima do chão
DIST = 2.0        # m pra frente

with SkyMAVLink(ENDPOINT) as mav:
    try:
        mav.wait_for_connection()
        mav.wait_for_position(timeout=60)
        mav.set_mode('GUIDED')

        print('arme o drone manualmente (rádio/GCS) — aguardando…')
        mav.wait_until(lambda: mav.is_armed(), timeout=120, description='arm manual')

        mav.takeoff(ALT, timeout=30)
        mav.sleep(2)

        # ── ele mesmo é o zero ───────────────────────────────────────────────
        n0, e0, d0 = mav.get_pose_local()
        yaw = mav.get_attitude()[2]                  # rad, 0 = norte, horário
        print(f'zero: N={n0:.2f} E={e0:.2f}  yaw={math.degrees(yaw) % 360:.0f}°')

        # 2 m pra frente → quanto é em norte e em leste
        alvo_n = n0 + DIST * math.cos(yaw)
        alvo_e = e0 + DIST * math.sin(yaw)

        mav.goto_local(alvo_n, alvo_e, d0, tolerance_m=0.25, timeout=30)

        pn, pe, _ = mav.get_pose_local()
        andou = math.hypot(pn - n0, pe - e0)
        print(f'andou {andou:.2f} m  (alvo {DIST:.2f} m)')
        mav.sleep(3)

        mav.land(timeout=60)
        print('pousou')
    finally:
        mav.stop()
        if mav.is_armed():
            mav.land()
