import csv
import os
from pymavlink import mavutil
import time

# MAVLink bağlantısını kur (Linux için USB genelde /dev/ttyACM0 veya /dev/ttyUSB0 olur)
connection = mavutil.mavlink_connection('/dev/ttyACM0', baud=115200)

csv_filename = 'gps_log.csv'
file_exists = os.path.isfile(csv_filename)

# CSV dosyasını ekleme (append) modunda aç
log_file = open(csv_filename, 'a', newline='')
csv_writer = csv.writer(log_file)

# Dosya yeni oluşturuluyorsa başlık satırını yaz
if not file_exists:
    csv_writer.writerow(['timestamp', 'lat', 'lon', 'alt_m', 'heading'])

# Son bilinen değerleri saklamak için
latest_heading = 0.0

try:
    while True:
        # Mesaj oku
        msg = connection.recv_match(type=['GLOBAL_POSITION_INT', 'VFR_HUD'], blocking=True)
        if not msg:
            continue

        # Yön açısı (heading) VFR_HUD mesajı ile güncellenir
        if msg.get_type() == 'VFR_HUD':
            latest_heading = msg.heading

        # GLOBAL_POSITION_INT mesajı geldiğinde CSV'ye yeni bir satır olarak yazılır
        elif msg.get_type() == 'GLOBAL_POSITION_INT':
            lat = msg.lat / 1e7    # mikro derece -> derece
            lon = msg.lon / 1e7
            alt = msg.alt / 1000.0 # mm -> metre

            timestamp = time.time()

            # Tüm verileri tek bir CSV satırı olarak yaz
            csv_writer.writerow([f"{timestamp:.2f}", f"{lat:.7f}", f"{lon:.7f}", f"{alt:.2f}", f"{latest_heading:.2f}"])
            log_file.flush()
            
            print(f"CSV'ye yazıldı -> LAT: {lat:.7f}, LON: {lon:.7f}, ALT: {alt:.2f}m, HEADING: {latest_heading:.2f}°")

except KeyboardInterrupt:
    print("Program durduruldu.")
finally:
    log_file.close()
