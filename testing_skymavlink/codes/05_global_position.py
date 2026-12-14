# só mostra na tela a posição global (GPS) do drone, sem voar

"""05 — get_pose_global(). NÃO VOA. Não arma, não muda modo, só lê.

Imprime latitude, longitude e altura acima do home a cada 1 s, até Ctrl+C.
Use pra anotar as coordenadas de um lugar e colar no 08_goto_global.py.

get_pose_global() devolve (lat, lon, alt_relativa) ou None se o GPS ainda
não mandou dados recentes. lat/lon em graus decimais, alt em metros acima do
ponto de home (onde ele armou/ligou), não acima do nível do mar.
"""

from skymavlink import SkyMAVLink

ENDPOINT = 'serial:/dev/ttyAMA0:921600'    # Rasp -> FC por UART (TX/RX na TELEM)
# ENDPOINT = 'serial:/dev/ttyACM0:115200'   # Rasp -> FC direto por USB
# ENDPOINT = 'udpout:127.0.0.1:14552'       # Rasp, atrás do mavp2p
# ENDPOINT = 'tcp:127.0.0.1:5760'           # SITL

with SkyMAVLink(ENDPOINT) as mav:
    mav.wait_for_connection()
    print('esperando fix de GPS…')
    mav.wait_ready(timeout=120, require_gps=True)

    try:
        while True:
            pose = mav.get_pose_global() #devolve uma tupla
            fix, sats = mav.get_gps_fix()
            if pose is None:
                print(f'sem posição global ainda  (fix={fix}, satélites={sats})')
            else:
                lat, lon, alt = pose
                print(f'LAT = {lat:.7f}   LON = {lon:.7f}   alt={alt:.2f} m   '
                      f'(fix={fix}, satélites={sats})')
            mav.sleep(1)
    except KeyboardInterrupt:
        print('\nfim')
