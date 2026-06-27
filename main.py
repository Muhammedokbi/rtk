# -*- coding: utf-8 -*-
"""
Otonom araç rota takibi (geliştirilmiş sürüm)

Yenilikler:
  * pist.csv + hedef.csv yüklenir, sürüş ÖNCESİ doğrulama yapılır
    (zıplama / üst üste binme kontrolü + harita önizleme)
  * Lookahead artık METRE bazlı (nokta sayısı değil) -> kayıt hızından bağımsız
  * Virajda lookahead otomatik kısalır (köşe kesmeyi azaltır)
  * Direksiyonda low-pass yumuşatma + küçük türev sönümleme -> yalpalama azalır
  * Başlangıç konumu çoklu örnek + yön + "en erken index" ile çözülür
    -> loop'ta (başlangıç ≈ bitiş) "son noktayı işaretleme" hatası giderilir
  * Geçersiz yön gelince 0'a düşmez, son geçerli yön kullanılır

Kayıt için:  python konum.py pist.csv   ve   python konum.py hedef.csv
Çalıştırma:  python main.py
"""

import socket
import csv
import math
import time
import random
import cv2
import numpy as np
from pymavlink import mavutil
import threading

# ======================= AYARLAR =======================
TCP_IP     = "192.168.1.126"
TCP_PORT   = 12345
MAV_SERIAL = "/dev/ttyACM0"   # USB: /dev/ttyACM0 veya /dev/ttyUSB0
MAV_BAUD   = 57600            # autopilot serial ayarınla aynı olmalı

PIST_CSV   = "pist.csv"       # Referans şerit/pist (doğrulama için)
HEDEF_CSV  = "hedef.csv"      # Aracın takip edeceği hedef rota
DRIVE_CSV  = HEDEF_CSV        # Hangi dosya SÜRÜLECEK? Pist'i sürmek istersen: DRIVE_CSV = PIST_CSV

SHOW_PREVIEW  = True          # Sürüş öncesi doğrulama haritası (headless ise False yap)
SHOW_LIVE_MAP = True          # Sürüş sırasında canlı harita

# --- Direksiyon ---
STEER_CENTER = 1301           # Merkez PWM
STEER_RANGE  = 100            # +-100  -> 1201..1401
STEER_SMOOTH = 0.5            # 0=anlık tepki, 1=hiç değişmez. Yalpalama varsa 0.6-0.7 dene
KD           = 0.3            # Türev sönümleme (0=kapalı). Salınım çoksa 0.3-0.8

# --- Lookahead (METRE) ---
LOOKAHEAD_M     = 3.0         # Düz yolda hedefi önümüzde kaç metrede ararız
LOOKAHEAD_MIN_M = 1.5         # Keskin virajda inilecek alt sınır
PROGRESS_WINDOW = 20          # İlerleme ararken kaç nokta ileri bakılır

# --- Doğrulama eşikleri ---
JUMP_THRESH_M    = 5.0        # İki ardışık nokta arası > bu ise "zıplama"
OVERLAP_THRESH_M = 3.0        # Hedef noktası pist'ten > bu uzaksa "örtüşmüyor"

# --- Başlangıç konumu ---
INIT_SAMPLES      = 10        # Başta toplanacak GPS örneği
INIT_MAX_SPREAD_M = 2.0       # Örnekler bundan fazla yayılırsa konum oturmamış
HEADING_WEIGHT_M  = 5.0       # Yön farkını mesafeye çevirme ağırlığı (180° = bu kadar metre ceza)
LOC_DIST_MARGIN_M = 1.5       # Başlangıç aday kümesi toleransı

# --- Hız / varış ---
SPEED_FWD  = 600
SPEED_SLOW = 550
SPEED_STOP = 500
WP_REACH_M = 1.5             # Noktaya varma eşiği

obstacle_speed = SPEED_FWD   # UDP ile güncellenir
# =======================================================


# ----------------- Yardımcı matematik -----------------
def haversine(lat1, lon1, lat2, lon2):
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


def bearing(lat1, lon1, lat2, lon2):
    y = math.sin(math.radians(lon2 - lon1)) * math.cos(math.radians(lat2))
    x = math.cos(math.radians(lat1)) * math.sin(math.radians(lat2)) - \
        math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) * \
        math.cos(math.radians(lon2 - lon1))
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def angle_diff(a, b):
    """a - b sonucunu -180..180 aralığına sıkıştırır."""
    return (a - b + 180.0) % 360.0 - 180.0


# ----------------- CSV okuma -----------------
def read_waypoints(csv_path):
    wps = []
    try:
        with open(csv_path, newline='') as f:
            reader = csv.reader(f)
            next(reader, None)  # başlık satırı
            for row in reader:
                try:
                    lat, lon, hdg = float(row[1]), float(row[2]), float(row[4])
                    wps.append((lat, lon, hdg))
                except (ValueError, IndexError):
                    pass
    except FileNotFoundError:
        print(f"[WARN] {csv_path} bulunamadı.")
    return wps


# ----------------- UDP engel dinleyici -----------------
def udp_listener():
    global obstacle_speed
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", 5005))
    print("[INFO] UDP engel dinleyici başladı (Port 5005).")
    while True:
        try:
            data, _ = s.recvfrom(1024)
            m = data.decode('utf-8').strip()
            if m == "SN500":
                obstacle_speed = SPEED_STOP
            elif m == "SN550":
                obstacle_speed = SPEED_SLOW
            elif m == "SN600":
                obstacle_speed = SPEED_FWD
        except Exception:
            pass


# ----------------- Doğrulama -----------------
def find_jumps(wps, thresh):
    """Ardışık noktalar arası mesafe eşiği aşan yerleri döndürür."""
    jumps = []
    for i in range(1, len(wps)):
        d = haversine(wps[i - 1][0], wps[i - 1][1], wps[i][0], wps[i][1])
        if d > thresh:
            jumps.append((i, d))
    return jumps


def overlap_report(hedef, pist, thresh):
    """Her hedef noktası için en yakın pist noktası mesafesi (büyükse örtüşmüyor)."""
    worst, bad = 0.0, []
    for i, h in enumerate(hedef):
        nearest = min(haversine(h[0], h[1], p[0], p[1]) for p in pist)
        worst = max(worst, nearest)
        if nearest > thresh:
            bad.append((i, nearest))
    return worst, bad


def remove_jumps(wps, thresh):
    """Zıplama yapan noktaları atarak temiz bir liste döndürür."""
    if not wps:
        return wps
    clean = [wps[0]]
    for i in range(1, len(wps)):
        if haversine(clean[-1][0], clean[-1][1], wps[i][0], wps[i][1]) <= thresh:
            clean.append(wps[i])
    return clean


def validate_routes(pist, hedef):
    print("\n========== ROTA DOĞRULAMA ==========")
    jumps = {}
    for name, wps in (("PIST", pist), ("HEDEF", hedef)):
        j = find_jumps(wps, JUMP_THRESH_M)
        jumps[name] = j
        if j:
            print(f"[UYARI] {name}: {len(j)} zıplama (>{JUMP_THRESH_M}m). İlk birkaçı:")
            for i, d in j[:8]:
                print(f"        nokta {i}: {d:.2f}m")
        else:
            print(f"[OK]    {name}: zıplama yok  ({len(wps)} nokta)")

    worst, bad = overlap_report(hedef, pist, OVERLAP_THRESH_M)
    if bad:
        print(f"[UYARI] Hedef-Pist örtüşmüyor: {len(bad)} nokta pist'ten "
              f">{OVERLAP_THRESH_M}m uzakta (en kötü {worst:.2f}m).")
    else:
        print(f"[OK]    Hedef rota pist ile örtüşüyor (en kötü sapma {worst:.2f}m).")
    print("====================================\n")
    return jumps, bad


# ----------------- Harita çizim -----------------
def latlon_to_xy(lat, lon, b, w, h):
    lat_min, lat_max, lon_min, lon_max = b
    x = int((lon - lon_min) / (lon_max - lon_min + 1e-9) * (w - 20)) + 10
    y = int((lat_max - lat) / (lat_max - lat_min + 1e-9) * (h - 20)) + 10
    return x, y


def build_base_map(pist, hedef, bounds, w, h):
    img = np.full((h, w, 3), 30, dtype=np.uint8)
    for p in pist:                       # pist = gri
        x, y = latlon_to_xy(p[0], p[1], bounds, w, h)
        cv2.circle(img, (x, y), 2, (120, 120, 120), -1)
    for p in hedef:                      # hedef = sarı
        x, y = latlon_to_xy(p[0], p[1], bounds, w, h)
        cv2.circle(img, (x, y), 3, (0, 255, 255), -1)
    return img


def show_validation_preview(base, pist, hedef, jumps, bad_overlap, bounds, w, h):
    img = base.copy()
    for name, wps in (("PIST", pist), ("HEDEF", hedef)):   # zıplamalar = kırmızı
        for i, _ in jumps.get(name, []):
            x, y = latlon_to_xy(wps[i][0], wps[i][1], bounds, w, h)
            cv2.circle(img, (x, y), 9, (0, 0, 255), 2)
    for i, _ in bad_overlap:                                # örtüşmeyen hedef = turuncu
        x, y = latlon_to_xy(hedef[i][0], hedef[i][1], bounds, w, h)
        cv2.circle(img, (x, y), 7, (0, 140, 255), 2)
    cv2.putText(img, "Gri=Pist Sari=Hedef Kirmizi=Ziplama Turuncu=Ortusmuyor",
                (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(img, "Baslamak icin bir tusa bas, iptal icin ESC",
                (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    cv2.imshow("Rota Dogrulama", img)
    key = cv2.waitKey(0) & 0xFF
    cv2.destroyWindow("Rota Dogrulama")
    return key != 27   # ESC ise iptal


# ----------------- Başlangıç konumu -----------------
def get_stable_position(mav, n=INIT_SAMPLES):
    """Birden çok GPS örneği toplayıp ortalama konum + son yön + yayılmayı döndürür."""
    lats, lons, hdgs = [], [], []
    tries = 0
    while len(lats) < n and tries < n * 5:
        tries += 1
        msg = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
        if msg is None:
            continue
        lats.append(msg.lat / 1e7)
        lons.append(msg.lon / 1e7)
        if msg.hdg != 65535:
            hdgs.append(msg.hdg / 100.0)
    if not lats:
        return None
    lat0 = sum(lats) / len(lats)
    lon0 = sum(lons) / len(lons)
    hdg0 = hdgs[-1] if hdgs else None
    spread = sum(haversine(lat0, lon0, la, lo) for la, lo in zip(lats, lons)) / len(lats)
    return lat0, lon0, hdg0, spread


def localize_start(wps, lat0, lon0, hdg0):
    """En yakın noktayı bulur.
       - Yön bilgisi (varsa) yön karışıklığını çözer.
       - 'En erken index' loop'ta (başlangıç ≈ bitiş) son noktaya kilitlenmeyi önler."""
    costs = []
    for i, wp in enumerate(wps):
        d = haversine(lat0, lon0, wp[0], wp[1])
        c = d
        if hdg0 is not None:
            c += (abs(angle_diff(hdg0, wp[2])) / 180.0) * HEADING_WEIGHT_M
        costs.append((c, i))
    best_cost = min(c for c, _ in costs)
    cands = [i for c, i in costs if c <= best_cost + LOC_DIST_MARGIN_M]
    return min(cands)   # aday içinde en erken (başlangıca yakın) index


# ----------------- Rota takip yardımcıları -----------------
def advance_progress(wps, idx, cur_lat, cur_lon, window=PROGRESS_WINDOW):
    """idx'i mevcut konuma en yakın 'ileri' noktaya taşır (asla geri gitmez)."""
    best_i, best_d = idx, float('inf')
    end = min(idx + window, len(wps))
    for i in range(idx, end):
        d = haversine(cur_lat, cur_lon, wps[i][0], wps[i][1])
        if d < best_d:
            best_d, best_i = d, i
    return best_i


def path_bearing(wps, i):
    j = min(i + 1, len(wps) - 1)
    if j == i:
        return None
    return bearing(wps[i][0], wps[i][1], wps[j][0], wps[j][1])


def upcoming_curvature(wps, idx, ahead=5):
    """Önümüzdeki yolun ne kadar döndüğü (derece). Konumdan hesaplanır, yöne bağlı değil."""
    b1 = path_bearing(wps, idx)
    b2 = path_bearing(wps, min(idx + ahead, len(wps) - 1))
    if b1 is None or b2 is None:
        return 0.0
    return abs(angle_diff(b2, b1))


def lookahead_target(wps, idx, cur_lat, cur_lon, look_m):
    """idx'ten ileriye yürü, önümüzde ~look_m metredeki ilk noktayı seç."""
    tgt = idx
    for i in range(idx, len(wps)):
        d = haversine(cur_lat, cur_lon, wps[i][0], wps[i][1])
        tgt = i
        if d >= look_m:
            break
    return tgt


# ----------------- Direksiyon -----------------
def steering_command(diff, prev_diff, idx):
    """diff = hedef yönü - araç yönü (-180..180).
       P (senin formülün) + küçük türev sönümleme. Çıkış: float PWM."""
    max_angle = 54.0
    if idx < 5:           # başlangıçta çizgiye daha hızlı otursun
        max_angle = 24.0
    d_term = angle_diff(diff, prev_diff)          # hatadaki değişim
    ratio = (diff + KD * d_term) / max_angle
    ratio = max(-1.0, min(1.0, ratio))
    return STEER_CENTER + ratio * STEER_RANGE


def clamp_steer(v):
    return int(max(STEER_CENTER - STEER_RANGE, min(STEER_CENTER + STEER_RANGE, v)))


def send_steering(sock, steering):
    s = clamp_steer(steering)
    if abs(s - STEER_CENTER) < 2:                  # tam merkezde takılmayı önle
        s = clamp_steer(s + random.choice([-1, 0, 1]))
    sock.send(f"SN{s}\n".encode())
    time.sleep(0.05)


def send_speed(sock, speed):
    sock.send(f"SN{speed}\n".encode())
    time.sleep(0.05)


# ============================ MAIN ============================
def main():
    pist = read_waypoints(PIST_CSV)
    hedef = read_waypoints(HEDEF_CSV)

    if not hedef:
        print("[ERROR] hedef.csv boş veya yok.")
        return
    if not pist:
        print("[WARN] pist.csv yok -> doğrulama atlanıyor, pist=hedef alınıyor.")
        pist = hedef

    # 1) DOĞRULAMA
    jumps, bad_overlap = validate_routes(pist, hedef)

    # Harita sınırları (iki rotayı da kapsasın)
    allp = pist + hedef
    lats = [p[0] for p in allp]
    lons = [p[1] for p in allp]
    bounds = (min(lats), max(lats), min(lons), max(lons))
    W, H = 800, 600
    base = build_base_map(pist, hedef, bounds, W, H)

    # Sürüş öncesi görsel önizleme (ESC ile iptal)
    if SHOW_PREVIEW:
        if not show_validation_preview(base, pist, hedef, jumps, bad_overlap, bounds, W, H):
            print("[INFO] Kullanıcı iptal etti.")
            return

    # Sürülecek rota (zıplamaları temizleyerek)
    waypoints = remove_jumps(read_waypoints(DRIVE_CSV), JUMP_THRESH_M)
    if not waypoints:
        print("[ERROR] Sürüş rotası boş.")
        return

    # 2) BAĞLANTILAR
    mav = mavutil.mavlink_connection(MAV_SERIAL, baud=MAV_BAUD)
    print("[INFO] MAVLink bağlandı.")
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.connect((TCP_IP, TCP_PORT))
    print("[INFO] TCP bağlandı.")
    threading.Thread(target=udp_listener, daemon=True).start()
    send_speed(sock, SPEED_STOP)   # Başlangıç konumu belirlenene kadar dur

    # 3) BAŞLANGIÇ KONUMU
    print("[INFO] Başlangıç konumu belirleniyor (lütfen bekleyin)...")
    pos = get_stable_position(mav)
    idx = 0
    if pos is None:
        print("[WARN] GPS alınamadı -> 0. noktadan başlanıyor.")
    else:
        lat0, lon0, hdg0, spread = pos
        if spread > INIT_MAX_SPREAD_M:
            print(f"[WARN] GPS oturmamış (yayılma {spread:.2f}m). RTK fix yoksa "
                  f"başlangıç yanlış olabilir.")
        if hdg0 is None:
            print("[WARN] Başlangıçta geçerli yön yok -> loop ayrımı zayıf olabilir "
                  "(pusula/RTK yön bekleyin).")
        idx = localize_start(waypoints, lat0, lon0, hdg0)
        hd = "yok" if hdg0 is None else f"{hdg0:.0f}°"
        print(f"[INFO] Başlangıç noktası: #{idx}/{len(waypoints) - 1}  "
              f"(yayılma {spread:.2f}m, yön {hd})")

    # 4) SÜRÜŞ
    print("[INFO] Başlangıç konumu belirlendi, sürüş başlıyor.")
    send_speed(sock, SPEED_FWD)   # Artık hareket edebilir
    steer_state = float(STEER_CENTER)
    prev_diff = 0.0
    last_lat = last_lon = None
    last_hdg = 0.0

    try:
        while idx < len(waypoints):
            msg = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=1)
            if msg is None:
                continue

            cur_lat = msg.lat / 1e7
            cur_lon = msg.lon / 1e7
            if msg.hdg != 65535:
                cur_hdg = msg.hdg / 100.0
                last_hdg = cur_hdg
            else:
                cur_hdg = last_hdg   # geçersizse son geçerli yönü kullan (0'a düşme)

            # GPS zıplama filtresi
            if last_lat is not None:
                jd = haversine(last_lat, last_lon, cur_lat, cur_lon)
                if jd > 10.0:
                    print(f"[WARN] GPS zıplaması ({jd:.2f}m) atlandı.")
                    continue
            last_lat, last_lon = cur_lat, cur_lon

            # İlerleme + adaptif lookahead
            idx = advance_progress(waypoints, idx, cur_lat, cur_lon)
            curv = upcoming_curvature(waypoints, idx)
            look = max(LOOKAHEAD_MIN_M,
                       LOOKAHEAD_M - (min(curv, 90.0) / 90.0) * (LOOKAHEAD_M - LOOKAHEAD_MIN_M))
            tgt_idx = lookahead_target(waypoints, idx, cur_lat, cur_lon, look)
            tgt_lat, tgt_lon, _ = waypoints[tgt_idx]
            dist_tgt = haversine(cur_lat, cur_lon, tgt_lat, tgt_lon)

            # Görselleştirme
            if SHOW_LIVE_MAP:
                img = base.copy()
                cx, cy = latlon_to_xy(cur_lat, cur_lon, bounds, W, H)
                tx, ty = latlon_to_xy(tgt_lat, tgt_lon, bounds, W, H)
                cv2.circle(img, (cx, cy), 7, (0, 0, 255), -1)
                cv2.circle(img, (tx, ty), 7, (0, 255, 0), 2)
                hr = math.radians(cur_hdg)
                cv2.line(img, (cx, cy),
                         (int(cx + 28 * math.sin(hr)), int(cy - 28 * math.cos(hr))),
                         (0, 0, 255), 2)
                cv2.imshow("Arac ve Rota", img)
                if (cv2.waitKey(1) & 0xFF) == 27:
                    break

            # ENGEL KONTROLÜ
            if obstacle_speed == SPEED_STOP:
                print("[INFO] Engel! Araç bekliyor.")
                send_speed(sock, SPEED_STOP)
                continue                       # hedefleri ilerletme, engel kalksın
            elif obstacle_speed == SPEED_SLOW:
                send_speed(sock, SPEED_SLOW)
            else:
                send_speed(sock, SPEED_FWD)

            # Direksiyon
            tb = bearing(cur_lat, cur_lon, tgt_lat, tgt_lon)
            diff = angle_diff(tb, cur_hdg)
            raw = steering_command(diff, prev_diff, idx)
            prev_diff = diff

            # Son noktaya yaklaşınca tekerlekleri düz al
            if tgt_idx == len(waypoints) - 1 and dist_tgt < 4.0:
                raw = STEER_CENTER

            # Low-pass yumuşatma
            steer_state = STEER_SMOOTH * steer_state + (1 - STEER_SMOOTH) * raw
            send_steering(sock, steer_state)

            print(f"[DBG] pos({cur_lat:.7f},{cur_lon:.7f}) hdg{cur_hdg:5.1f} "
                  f"tgt#{tgt_idx} look{look:.1f} d{dist_tgt:5.2f}m "
                  f"steer{clamp_steer(steer_state)}")

            # Bitiş
            if idx >= len(waypoints) - 1 and \
               haversine(cur_lat, cur_lon, waypoints[-1][0], waypoints[-1][1]) < WP_REACH_M:
                print("[INFO] Son noktaya varıldı. Tamamlandı.")
                break

    except KeyboardInterrupt:
        print("[INFO] Kullanıcı durdurdu.")
    finally:
        send_steering(sock, STEER_CENTER)
        send_speed(sock, SPEED_STOP)
        sock.close()
        mav.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()