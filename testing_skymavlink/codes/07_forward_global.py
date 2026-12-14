# decola, calcula a coordenada GPS 2 metros à frente e vai pra ela, depois pousa

"""07 — get_pose_global() + goto_global(). VOA. Precisa de GPS com fix.

Depois do takeoff, pega a posição global atual (lat, lon) e o yaw. "Frente" é
pra onde o nariz aponta: separa os 2 m em norte/leste e converte metros em
graus de latitude/longitude. Aí manda ele pra essa coordenada.

Atenção: o GPS comum erra 1–2 m, então num deslocamento de 2 m o resultado
pode sair torto. Isso é limite do GPS, não do código.
"""

import math

from skymavlink import SkyMAVLink

ENDPOINT = 'serial:/dev/ttyAMA0:921600'    # Rasp -> FC por UART (TX/RX na TELEM)
# ENDPOINT = 'serial:/dev/ttyACM0:115200'   # Rasp -> FC direto por USB
# ENDPOINT = 'udpout:127.0.0.1:14552'       # Rasp, atrás do mavp2p
# ENDPOINT = 'tcp:127.0.0.1:5760'           # SITL
ALT = 1.5             # m acima do home
DIST = 2.0            # m pra frente
RAIO_TERRA = 6_371_000.0

with SkyMAVLink(ENDPOINT) as mav:
    try:
        mav.wait_for_connection()
        print('esperando fix de GPS…')
        mav.wait_ready(timeout=120, require_gps=True)
        mav.wait_for_position(timeout=60)
        mav.set_mode('GUIDED')

        print('arme o drone manualmente (rádio/GCS) — aguardando…')
        mav.wait_until(lambda: mav.is_armed(), timeout=120, description='arm manual')

        mav.takeoff(ALT, timeout=30)
        mav.sleep(3)

        # ── posição global atual ─────────────────────────────────────────────
        mav.wait_until(lambda: mav.get_pose_global() is not None, timeout=10,
                       description='posição global')
        lat0, lon0, alt0 = mav.get_pose_global()
        yaw = mav.get_attitude()[2]                  # rad, 0 = norte, horário
        print(f'agora: LAT={lat0:.7f} LON={lon0:.7f} alt={alt0:.2f} m  '
              f'yaw={math.degrees(yaw) % 360:.0f}°')

        # ── 2 m pra frente → norte/leste em metros → graus ───────────────────
        d_norte = DIST * math.cos(yaw)
        d_leste = DIST * math.sin(yaw)
        lat_alvo = lat0 + math.degrees(d_norte / RAIO_TERRA)
        lon_alvo = lon0 + math.degrees(d_leste / (RAIO_TERRA * math.cos(math.radians(lat0))))
        print(f'alvo:  LAT={lat_alvo:.7f} LON={lon_alvo:.7f}')

        mav.goto_global(lat_alvo, lon_alvo, ALT,
                        horizontal_tolerance_m=0.5, vertical_tolerance_m=0.5, timeout=30)

        lat1, lon1, _ = mav.get_pose_global()
        andou = mav._horizontal_distance_m(lat0, lon0, lat1, lon1)
        print(f'chegou: LAT={lat1:.7f} LON={lon1:.7f}  andou {andou:.2f} m (alvo {DIST:.2f} m)')
        mav.sleep(3)

        mav.land(timeout=60)
        print('pousou')
    finally:
        mav.stop()
        if mav.is_armed():
            mav.land()
