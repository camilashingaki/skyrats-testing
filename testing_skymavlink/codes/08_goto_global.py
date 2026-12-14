# decola, vai até uma coordenada GPS que você escreve aqui embaixo e pousa lá

"""08 — goto_global(). VOA. Precisa de GPS com fix.

Antes de rodar: rode o 05_global_position.py com o drone parado no lugar de
destino, anote LAT e LON e cole aqui embaixo.

Trava de segurança: se o destino estiver a mais de DIST_MAX metros de onde o
drone decolou, ele NÃO vai (pra não sair voando por causa de um número digitado
errado) — pousa direto.
"""

from skymavlink import SkyMAVLink

ENDPOINT = 'serial:/dev/ttyAMA0:921600'    # Rasp -> FC por UART (TX/RX na TELEM)
# ENDPOINT = 'serial:/dev/ttyACM0:115200'   # Rasp -> FC direto por USB
# ENDPOINT = 'udpout:127.0.0.1:14552'       # Rasp, atrás do mavp2p
# ENDPOINT = 'tcp:127.0.0.1:5760'           # SITL

LAT =     
LON =     

ALT = 1.5         # m acima do home
DIST_MAX = 20.0   # m — destino mais longe que isso é recusado

if LAT is None or LON is None:
    raise SystemExit('preenche LAT e LON lá em cima antes de rodar')

with SkyMAVLink(ENDPOINT) as mav:
    try:
        mav.wait_for_connection()
        print('esperando fix de GPS…')
        mav.wait_ready(timeout=120, require_gps=True)
        mav.wait_for_position(timeout=60)
        mav.set_mode('GUIDED')

        lat0, lon0 = mav.get_global_position()
        dist = mav._horizontal_distance_m(lat0, lon0, LAT, LON)
        print(f'destino a {dist:.1f} m daqui')
        if dist > DIST_MAX:
            raise SystemExit(f'destino a {dist:.1f} m, mais que {DIST_MAX} m — confere LAT/LON')

        print('arme o drone manualmente (rádio/GCS) — aguardando…')
        mav.wait_until(lambda: mav.is_armed(), timeout=120, description='arm manual')

        mav.takeoff(ALT, timeout=30)
        mav.sleep(2)

        # ── vai pro lugar ────────────────────────────────────────────────────
        print(f'indo pra LAT={LAT:.7f} LON={LON:.7f}')
        mav.goto_global(LAT, LON, ALT,
                        horizontal_tolerance_m=0.5, vertical_tolerance_m=0.5, timeout=60)

        lat1, lon1, _ = mav.get_pose_global()
        erro = mav._horizontal_distance_m(lat1, lon1, LAT, LON)
        print(f'chegou: LAT={lat1:.7f} LON={lon1:.7f}  erro={erro:.2f} m')
        mav.sleep(3)

        mav.land(timeout=60)
        print('pousou')
    finally:
        mav.stop()
        if mav.is_armed():
            mav.land()
