# -*- coding: utf-8 -*-
"""
GPS kayıt aracı. Pist veya hedef rotasını CSV'ye kaydeder.

Kullanım:
    python konum.py pist.csv
    python konum.py hedef.csv
    python konum.py            (varsayılan: gps_log.csv)

İpucu: MIN_STEP_M > 0 yaparsan noktalar ~eşit aralıklı kaydedilir.
Bu, takip kodundaki metre-bazlı lookahead'i daha kararlı yapar
(araç dururken/yavaşken üst üste binen yüzlerce nokta oluşmaz).
"""

import csv
import os
import sys
import math
import time
from pymavlink import mavutil

PORT       = '/dev/ttyACM0'   # USB: /dev/ttyACM0 veya /dev/ttyUSB0
BAUD       = 115200           # USB'de genelde önemsiz; autopilot ayarına göre değiştir
MIN_STEP_M = 0.0              # 0 = her GPS mesajını yaz. Örn. 0.5 = 50 cm'de bir yaz

csv_filename = sys.argv[1] if len(sys.argv) > 1 else 'gps_log.csv'


def haversine(lat1, lon1, lat2, lon2):
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


connection = mavutil.mavlink_connection(PORT, baud=BAUD)

file_exists = os.path.isfile(csv_filename)
log_file = open(csv_filename, 'a', newline='')
writer = csv.writer(log_file)
if not file_exists:
    writer.writerow(['timestamp', 'lat', 'lon', 'alt_m', 'heading'])

print(f"[INFO] Kayıt: {csv_filename}  (durdurmak için Ctrl+C)")

latest_heading = 0.0
last_lat = last_lon = None
count = 0

try:
    while True:
        msg = connection.recv_match(type=['GLOBAL_POSITION_INT', 'VFR_HUD'], blocking=True)
        if not msg:
            continue

        if msg.get_type() == 'VFR_HUD':
            latest_heading = msg.heading

        elif msg.get_type() == 'GLOBAL_POSITION_INT':
            lat = msg.lat / 1e7
            lon = msg.lon / 1e7
            alt = msg.alt / 1000.0

            if MIN_STEP_M > 0 and last_lat is not None:
                if haversine(last_lat, last_lon, lat, lon) < MIN_STEP_M:
                    continue
            last_lat, last_lon = lat, lon

            count += 1
            writer.writerow([f"{time.time():.2f}", f"{lat:.7f}",
                             f"{lon:.7f}", f"{alt:.2f}", f"{latest_heading:.2f}"])
            log_file.flush()
            print(f"[{count}] LAT:{lat:.7f} LON:{lon:.7f} ALT:{alt:.2f} HDG:{latest_heading:.2f}")

except KeyboardInterrupt:
    print(f"\n[INFO] Durduruldu. {count} nokta -> {csv_filename}")
finally:
    log_file.close()