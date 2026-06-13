import socket
import csv
import math
import time
import random
import cv2
import numpy as np
from pymavlink import mavutil

def haversine(lat1, lon1, lat2, lon2):
    R = 6371000
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)
    a = math.sin(d_phi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(d_lambda/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    return R * c

def read_waypoints(csv_path):
    waypoints = []
    with open(csv_path, newline='') as csvfile:
        reader = csv.reader(csvfile)
        next(reader)
        for row in reader:
                try:
                    # gps_log.csv sütunları: timestamp, lat, lon, alt_m, heading
                    lat, lon, heading = float(row[1]), float(row[2]), float(row[4])
                    waypoints.append((lat, lon, heading))
                except (ValueError, IndexError):
                    pass
    return waypoints

def calculate_steering_smooth(current_lat, current_lon, current_heading, target_lat, target_lon, idx):
    y = math.sin(math.radians(target_lon - current_lon)) * math.cos(math.radians(target_lat))
    x = math.cos(math.radians(current_lat)) * math.sin(math.radians(target_lat)) - \
        math.sin(math.radians(current_lat)) * math.cos(math.radians(target_lat)) * math.cos(math.radians(target_lon - current_lon))
    target_bearing = (math.degrees(math.atan2(y, x)) + 360) % 360

    diff = target_bearing - current_heading
    if diff > 180:
        diff -= 360
    if diff < -180:
        diff += 360

    max_angle = 54
    if idx < 5:
        max_angle = 24

    angle_ratio = max(-1, min(1, diff / max_angle))
    # Direksiyon aralığı 1201 - 1401 (Merkez 1301)
    steering_val = int(1301 + angle_ratio * 100)
    return max(1201, min(1401, steering_val))

def send_steering(sock, steering):
    if abs(steering - 1301) < 2:
        steering += random.choice([-1, 0, 1])
        steering = max(1201, min(1401, steering))
    cmd_steering = f"SN{steering}\n"
    sock.send(cmd_steering.encode())
    time.sleep(0.05)

def send_speed(sock, speed):
    cmd_speed = f"SN{speed}\n"
    sock.send(cmd_speed.encode())
    time.sleep(0.05)

def latlon_to_xy(lat, lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h):
    x = int((lon - lon_min) / (lon_max - lon_min) * img_w)
    y = int((lat_max - lat) / (lat_max - lat_min) * img_h)
    return x, y

def main():
    TCP_IP = "192.168.1.126"
    TCP_PORT = 12345
    MAV_SERIAL = "/dev/ttyACM0"  # USB portunu buraya yazın, genelde /dev/ttyACM0 veya /dev/ttyUSB0 olur
    MAV_BAUD = 57600

    waypoints = read_waypoints("gps_log.csv")
    if not waypoints:
        print("[ERROR] Waypoints boş veya bulunamadı.")
        return

    lats = [wp[0] for wp in waypoints]
    lons = [wp[1] for wp in waypoints]
    lat_min, lat_max = min(lats), max(lats)
    lon_min, lon_max = min(lons), max(lons)

    img_w, img_h = 800, 600
    map_img = np.zeros((img_h, img_w, 3), dtype=np.uint8)
    map_img[:] = (30, 30, 30)

    for lat, lon, _ in waypoints:
        x, y = latlon_to_xy(lat, lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
        cv2.circle(map_img, (x, y), 3, (0, 255, 255), -1)

    mav = mavutil.mavlink_connection(MAV_SERIAL, baud=MAV_BAUD)
    print("[INFO] MAVLink bağlantısı kuruldu.")

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((TCP_IP, TCP_PORT))
    print("[INFO] TCP bağlantısı kuruldu.")

    speed_forward = 600
    send_speed(sock, speed_forward)

    idx = 0
    lookahead = 5

    # --- İlk Konuma Bakıp En Yakın Hedefi Bulma (Büyük Zıplamaları Geçme) ---
    print("[INFO] İlk konum belirleniyor, lütfen bekleyin...")
    init_msg_received = False
    for _ in range(15):
        msg = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
        if msg is not None:
            init_lat = msg.lat / 1e7
            init_lon = msg.lon / 1e7
            init_msg_received = True
            break

    if init_msg_received:
        min_dist = float('inf')
        for i, wp in enumerate(waypoints):
            d = haversine(init_lat, init_lon, wp[0], wp[1])
            if d < min_dist:
                min_dist = d
                idx = i
        print(f"[INFO] İlk konuma bakıldı. Araç diğer tarafa gidemeyeceği için en yakın hedeften ({idx+1}. nokta) başlanıyor. (Mesafe: {min_dist:.2f}m)")
    else:
        print("[WARN] İlk GPS verisi alınamadı, mecburen 1. noktadan başlanıyor.")

    try:
        last_valid_lat = None
        last_valid_lon = None
        
        while idx < len(waypoints):
            msg = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
            if msg is None:
                continue

            current_lat = msg.lat / 1e7
            current_lon = msg.lon / 1e7
            current_heading = (msg.hdg / 100) if msg.hdg != 65535 else 0

            # GPS'te saçma sıçramalar varsa (örn. bir anda 10 metre) filtrele
            if last_valid_lat is not None:
                jump_dist = haversine(last_valid_lat, last_valid_lon, current_lat, current_lon)
                if jump_dist > 10.0:  # Bir döngüde 10 metreden fazla zıplayamaz
                    print(f"[WARN] GPS Zıplaması algılandı ({jump_dist:.2f}m), bu veri atlanıyor!")
                    continue
            
            last_valid_lat = current_lat
            last_valid_lon = current_lon

            target_idx = min(idx + lookahead, len(waypoints) - 1)
            target_lat, target_lon, _ = waypoints[target_idx]

            dist = haversine(current_lat, current_lon, target_lat, target_lon)

            # Ekranın her döngüde güncellenmesi için çizim kodlarını continue öncesine aldık
            img = map_img.copy()
            car_x, car_y = latlon_to_xy(current_lat, current_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            tgt_x, tgt_y = latlon_to_xy(target_lat, target_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)

            cv2.circle(img, (car_x, car_y), 8, (0, 0, 255), -1)
            cv2.circle(img, (tgt_x, tgt_y), 8, (0, 255, 0), 2)

            heading_len = 30
            heading_rad = math.radians(current_heading)
            hx = int(car_x + heading_len * math.sin(heading_rad))
            hy = int(car_y - heading_len * math.cos(heading_rad))
            cv2.line(img, (car_x, car_y), (hx, hy), (0, 0, 255), 2)

            cv2.imshow("Arac ve Rota", img)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                break

            # Hedefe varma eşiği (eski haline 1.5 olarak getirildi)
            if dist < 1.5:
                print(f"[INFO] Nokta {idx+1} ({target_lat}, {target_lon}) aşıldı, sıradaki hedefe geçiliyor.")
                idx += 1
                continue

            steering = calculate_steering_smooth(current_lat, current_lon, current_heading, target_lat, target_lon, idx)

            # --- 1201-1401 özel direksiyon kontrolü ---
            if 1201 <= idx <= 1401:
                if idx < 1301:
                    steering = 1261   # sola
                elif idx == 1301:
                    steering = 1301  # düz
                else:
                    steering = 1341  # sağa

            send_steering(sock, steering)

            print(f"[DEBUG] Konum: ({current_lat:.7f},{current_lon:.7f}), Heading: {current_heading:.1f}, "
                  f"Hedef idx: {target_idx}, Uzaklık: {dist:.2f}m, Direksiyon: {steering}")

    except KeyboardInterrupt:
        print("[INFO] Program kullanıcı tarafından durduruldu.")

    finally:
        send_steering(sock, 1301)
        send_speed(sock, 500)
        sock.close()
        mav.close()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
