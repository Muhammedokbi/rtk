# -*- coding: utf-8 -*-
"""
Otonom araç rota takibi — GPS (pymavlink) + Engel Kaçış Entegrasyonu

Orijinal main.py'ye eklenenler:
  * Servo ESP ayrı TCP bağlantısı (port 12346)
  * UDP dinleyici: SN500 (dur), SN550 (yavaş), SN600 (ileri),
                   solEngel/solTemiz/sagEngel/sagTemiz (tarama sonuçları)
  * Engel algılanınca:
      DUR → servo sola → TARA_SOL → servo sağa → TARA_SAG
      → boş taraf seçilir → engeldenKC subprocess çağrılır
      → manevra biter → normal sürüş devam eder
  * Haritada engel noktaları kırmızı X ile gösterilir

GPS/rota kodu orijinal main.py ile AYNI — hiçbir şey değiştirilmedi.
"""

import socket
import csv
import math
import time
import random
import threading
import cv2
import numpy as np
from pymavlink import mavutil

# ======================= AYARLAR =======================
TCP_IP      = "192.168.1.213"
TCP_PORT    = 12345            # Motor ESP
MAV_SERIAL  = "/dev/ttyACM0"
MAV_BAUD    = 57600

SERVO_IP    = "192.168.1.218"  # Servo ESP
SERVO_PORT  = 12346

PIST_CSV    = "pist.csv"
HEDEF_CSV   = "hedef.csv"
DRIVE_CSV   = HEDEF_CSV

SHOW_PREVIEW  = True
SHOW_LIVE_MAP = True

# --- Direksiyon ---
STEER_CENTER = 1301
STEER_RANGE  = 100
STEER_SMOOTH = 0.5
KD           = 0.3

# --- Lookahead (METRE) ---
LOOKAHEAD_M     = 3.0
LOOKAHEAD_MIN_M = 1.5
PROGRESS_WINDOW = 20

# --- Doğrulama eşikleri ---
JUMP_THRESH_M    = 5.0
OVERLAP_THRESH_M = 3.0

# --- Başlangıç konumu ---
INIT_SAMPLES      = 10
INIT_MAX_SPREAD_M = 2.0
HEADING_WEIGHT_M  = 5.0
LOC_DIST_MARGIN_M = 1.5

# --- Hız ---
SPEED_FWD  = 600
SPEED_SLOW = 550
SPEED_STOP = 500
WP_REACH_M = 1.5

# --- UDP portları ---
UDP_RECV_PORT = 5005   # engel.cpp → main.py
UDP_SEND_PORT = 5006   # main.py → engel.cpp

# --- Servo komutları ---
SERVO_SOL = "SNsola\n"
SERVO_SAG = "SNsaga\n"
SERVO_ORT = "SNorta\n"

# --- Tarama zaman aşımı ---
TARA_TIMEOUT = 10.0
# =======================================================

# Global motor soketi — kaçış thread'i yeniden bağlayabilsin
motor_sock_global = None
obstacle_speed  = 600   # SPEED_FWD ile başla
engel_algilandi = False
kacis_aktif     = False

tara_sonuc      = None
tara_lock       = threading.Lock()
engel_noktalari = []
engel_lock      = threading.Lock()

# Pusula — ana döngüden güncellenir, kaçış thread'i buradan okur
son_pusula      = 0.0
pusula_lock     = threading.Lock()


# ─── Yardımcı matematik (orijinal) ───────────────────────────────────────────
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
    return (a - b + 180.0) % 360.0 - 180.0


# ─── CSV okuma (orijinal) ─────────────────────────────────────────────────────
def read_waypoints(csv_path):
    wps = []
    try:
        with open(csv_path, newline='') as f:
            reader = csv.reader(f)
            next(reader, None)
            for row in reader:
                try:
                    lat, lon, hdg = float(row[1]), float(row[2]), float(row[4])
                    wps.append((lat, lon, hdg))
                except (ValueError, IndexError):
                    pass
    except FileNotFoundError:
        print(f"[WARN] {csv_path} bulunamadı.")
    return wps


# ─── UDP dinleyici (genişletildi) ────────────────────────────────────────────
def udp_listener():
    global obstacle_speed, engel_algilandi, tara_sonuc
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", UDP_RECV_PORT))
    s.settimeout(0.02)   # 0.1 → 0.02
    print("[INFO] UDP engel dinleyici başladı (Port 5005).")
    while True:
        try:
            data, _ = s.recvfrom(1024)
            m = data.decode('utf-8').strip()
            if m == "SN500":
                # Manevra aktifken engel mesajlarını yoksay
                if not kacis_aktif:
                    obstacle_speed  = SPEED_STOP
                    engel_algilandi = True
            elif m == "SN550":
                if not kacis_aktif:
                    obstacle_speed = SPEED_SLOW
            elif m == "SN600":
                obstacle_speed = SPEED_FWD
                if not kacis_aktif:
                    engel_algilandi = False
            elif m in ("solEngel", "solTemiz", "sagEngel", "sagTemiz"):
                with tara_lock:
                    tara_sonuc = m
                print(f"[UDP] Tarama sonucu: {m}")
        except socket.timeout:
            pass
        except Exception:
            pass


# ─── UDP komut gönder (main.py → engel.cpp) ──────────────────────────────────
def udp_engel_gonder(komut: str):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(komut.encode(), ("127.0.0.1", UDP_SEND_PORT))
    s.close()


# ─── Servo ESP ────────────────────────────────────────────────────────────────
def servo_gonder(servo_sock, komut: str):
    try:
        servo_sock.sendall(komut.encode('utf-8'))
    except Exception as e:
        print(f"[SERVO HATA] {e}")


def servo_bitti_bekle(servo_sock, timeout=6.0) -> bool:
    servo_sock.settimeout(timeout)
    buf = b""
    try:
        while True:
            chunk = servo_sock.recv(64)
            if not chunk:
                break
            buf += chunk
            if b"bitti" in buf:
                print("[SERVO] 'bitti' alındı.")
                return True
    except socket.timeout:
        print("[SERVO] Timeout — devam ediliyor.")
    finally:
        servo_sock.settimeout(None)
    return False


# ─── Tarama sonucu bekle ──────────────────────────────────────────────────────
def tara_bekle(prefix: str, timeout=10.0) -> str:
    global tara_sonuc
    with tara_lock:
        tara_sonuc = None
    t0 = time.time()
    while time.time() - t0 < timeout:
        with tara_lock:
            s = tara_sonuc
        if s and s.startswith(prefix):
            return s
        time.sleep(0.05)
    print(f"[WARN] {prefix} tarama timeout → Temiz kabul edildi.")
    return prefix + "Temiz"


# ─── Engel kaçış manevrası yardımcıları ─────────────────────────────────────
def kacis_gonder(komut):
    """Motor ESP'ye kaçış komutu gönder."""
    try:
        motor_sock_global.sendall(komut.encode('utf-8'))
        time.sleep(0.05)
    except Exception as e:
        print(f"[KC HATA] {e}")

def kacis_bekle(sn):
    time.sleep(sn)

# ─── Engel kaçış akışı (thread'de çalışır) ───────────────────────────────────
def kacis_thread(servo_sock, cur_lat, cur_lon):
    global obstacle_speed, engel_algilandi, kacis_aktif, motor_sock_global

    print("\n" + "="*50)
    print("[KAÇIŞ] Akış başlıyor...")

    # Engel noktasını kaydet
    with engel_lock:
        engel_noktalari.append((cur_lat, cur_lon))

    # Pusulayı global değişkenden al
    t0 = time.time()
    hedef_yon = 0.0
    while time.time() - t0 < 3.0:
        with pusula_lock:
            hedef_yon = son_pusula
        if hedef_yon != 0.0:
            break
        time.sleep(0.1)
    print(f"[PUSULA] Hedef yön: {hedef_yon:.1f}°")

    # 1. Araç dur
    kacis_gonder(f"SN{SPEED_STOP}\n")
    udp_engel_gonder("DURAKLAT")
    time.sleep(0.3)

    # 2. SOL TARAMA
    print("[SERVO] Sola döndürülüyor...")
    servo_gonder(servo_sock, SERVO_SOL)
    servo_bitti_bekle(servo_sock, timeout=6.0)
    time.sleep(3.0)
    udp_engel_gonder("TARA_SOL")
    sol = tara_bekle("sol", TARA_TIMEOUT)
    print(f"[SONUÇ] Sol: {sol}")

    # 3. SAĞ TARAMA
    print("[SERVO] Sağa döndürülüyor...")
    servo_gonder(servo_sock, SERVO_SAG)
    servo_bitti_bekle(servo_sock, timeout=6.0)
    time.sleep(3.0)
    udp_engel_gonder("TARA_SAG")
    sag = tara_bekle("sag", TARA_TIMEOUT)
    print(f"[SONUÇ] Sağ: {sag}")

    # 4. Servo ortaya
    servo_gonder(servo_sock, SERVO_ORT)

    # 5. Karar
    print(f"[KARAR] Sol={sol}  Sağ={sag}")

    if sol == "solEngel" and sag == "sagEngel":
        print("[KARAR] Her iki taraf engelli! Önü kontrol ediliyor...")
        udp_engel_gonder("NORMAL")
        time.sleep(1.5)
        if obstacle_speed != SPEED_STOP:
            print("[KARAR] Önde engel yok, ilerleniyor.")
            kacis_gonder(f"SN{SPEED_FWD}\n")
        else:
            print("[KARAR] Önde de engel var! Araç bekliyor.")
            engel_algilandi = True   # tekrar kontrol edilsin
        kacis_aktif = False
        return

    yon = "sol" if sol == "solTemiz" else "sag"
    print(f"[KARAR] {yon.upper()} taraftan kaçış.")

    # ── KAÇIŞ MANEVRASİ (engeldenKC mantığı burada, tek soket) ──────────────

    # Ters Double Ackerman sabitleri
    ON_SOL=0; ON_ORT=100; ON_SAG=200
    ARKA_SOL=201; ARKA_ORT=300; ARKA_SAG=401
    KP=3.0; KD_PD=1.2
    DA_SOL="SN1201\n"; DA_SAG="SN1401\n"
    GERI_HIZ="SN900\n"; ILERI_HIZ="SN600\n"
    ILERI_DUR=f"SN{SPEED_STOP}\n"; GERI_DUR="SN800\n"

    # 6. Geri git (pusula ile düz)
    print(f"[KC] Geri gidiliyor... hedef={hedef_yon:.1f}°")
    kacis_gonder(GERI_HIZ)
    onceki_hata = 0.0
    t_geri = time.time()
    while time.time() - t_geri < 7.0:
        with pusula_lock:
            cur_yon = son_pusula
        if cur_yon != 0.0:
            error = ((hedef_yon - cur_yon + 180) % 360) - 180
            d_term = error - onceki_hata
            onceki_hata = error
            duzeltme = int(error * KP) + int(d_term * KD_PD)
            on_out   = max(ON_SOL,   min(ON_SAG,   ON_ORT   - duzeltme))
            arka_out = max(ARKA_SOL, min(ARKA_SAG, ARKA_ORT - duzeltme))
            kacis_gonder(f"SN{on_out}\n")
            time.sleep(0.01)
            kacis_gonder(f"SN{arka_out}\n")
        time.sleep(0.04)

    # 7. Geri dur + ortala
    kacis_gonder(GERI_DUR)
    time.sleep(0.03)
    kacis_gonder(f"SN{ON_ORT}\n")
    time.sleep(0.03)
    kacis_gonder(f"SN{ARKA_ORT}\n")
    time.sleep(0.3)
    print("[KC] Araç durduruldu.")

    # 8. Ters Double Ackerman + ileri
    da_komut = DA_SOL if yon == "sol" else DA_SAG
    print(f"[KC MANEVRA] {yon} — {da_komut.strip()} — 12 sn")
    kacis_gonder(da_komut)
    time.sleep(0.05)
    kacis_gonder(ILERI_HIZ)
    kacis_bekle(12.0)

    # 9. Düz ileri
    print("[KC DÜZ İLERİ] 6 sn")
    kacis_gonder(f"SN{ON_ORT}\n")
    time.sleep(0.02)
    kacis_gonder(f"SN{ARKA_ORT}\n")
    time.sleep(0.02)
    kacis_gonder(ILERI_HIZ)
    kacis_bekle(6.0)

    # 10. Şeride geri gir
    if yon == "sag":
        giris = DA_SOL; duzeltme_k = DA_SAG
        print(f"[KC ŞERİT] Sağdan → {DA_SOL.strip()} — 8 sn")
    else:
        giris = DA_SAG; duzeltme_k = DA_SOL
        print(f"[KC ŞERİT] Soldan → {DA_SAG.strip()} — 8 sn")
    kacis_gonder(giris)
    kacis_bekle(8.0)

    # 11. Düzeltme
    print(f"[KC DÜZELTME] {duzeltme_k.strip()} — 14 sn")
    kacis_gonder(duzeltme_k)
    kacis_bekle(14.0)

    # 12. Dur
    kacis_gonder(ILERI_DUR)
    time.sleep(0.5)
    print("[KC] Kaçış tamamlandı.")

    # 13. Normal sürüşe dön
    obstacle_speed  = SPEED_FWD
    engel_algilandi = False
    kacis_aktif     = False
    udp_engel_gonder("NORMAL")
    kacis_gonder(f"SN{SPEED_FWD}\n")
    print("[KAÇIŞ] Tamamlandı, normal sürüşe dönülüyor.")
    print("="*50 + "\n")


# ─── Doğrulama (orijinal) ────────────────────────────────────────────────────
def find_jumps(wps, thresh):
    jumps = []
    for i in range(1, len(wps)):
        d = haversine(wps[i-1][0], wps[i-1][1], wps[i][0], wps[i][1])
        if d > thresh:
            jumps.append((i, d))
    return jumps


def overlap_report(hedef, pist, thresh):
    worst, bad = 0.0, []
    for i, h in enumerate(hedef):
        nearest = min(haversine(h[0], h[1], p[0], p[1]) for p in pist)
        worst = max(worst, nearest)
        if nearest > thresh:
            bad.append((i, nearest))
    return worst, bad


def remove_jumps(wps, thresh):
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
            print(f"[UYARI] {name}: {len(j)} zıplama (>{JUMP_THRESH_M}m).")
            for i, d in j[:8]:
                print(f"        nokta {i}: {d:.2f}m")
        else:
            print(f"[OK]    {name}: zıplama yok ({len(wps)} nokta)")
    worst, bad = overlap_report(hedef, pist, OVERLAP_THRESH_M)
    if bad:
        print(f"[UYARI] Hedef-Pist örtüşmüyor: {len(bad)} nokta (en kötü {worst:.2f}m).")
    else:
        print(f"[OK]    Hedef rota pist ile örtüşüyor (en kötü {worst:.2f}m).")
    print("====================================\n")
    return jumps, bad


# ─── Harita (orijinal + engel noktaları) ─────────────────────────────────────
def latlon_to_xy(lat, lon, b, w, h):
    lat_min, lat_max, lon_min, lon_max = b
    x = int((lon - lon_min) / (lon_max - lon_min + 1e-9) * (w - 20)) + 10
    y = int((lat_max - lat) / (lat_max - lat_min + 1e-9) * (h - 20)) + 10
    return x, y


def build_base_map(pist, hedef, bounds, w, h):
    img = np.full((h, w, 3), 30, dtype=np.uint8)
    for p in pist:
        x, y = latlon_to_xy(p[0], p[1], bounds, w, h)
        cv2.circle(img, (x, y), 2, (120, 120, 120), -1)
    for p in hedef:
        x, y = latlon_to_xy(p[0], p[1], bounds, w, h)
        cv2.circle(img, (x, y), 3, (0, 255, 255), -1)
    return img


def show_validation_preview(base, pist, hedef, jumps, bad_overlap, bounds, w, h):
    img = base.copy()
    for name, wps in (("PIST", pist), ("HEDEF", hedef)):
        for i, _ in jumps.get(name, []):
            x, y = latlon_to_xy(wps[i][0], wps[i][1], bounds, w, h)
            cv2.circle(img, (x, y), 9, (0, 0, 255), 2)
    for i, _ in bad_overlap:
        x, y = latlon_to_xy(hedef[i][0], hedef[i][1], bounds, w, h)
        cv2.circle(img, (x, y), 7, (0, 140, 255), 2)
    cv2.putText(img, "Gri=Pist Sari=Hedef Kirmizi=Ziplama Turuncu=Ortusmuyor",
                (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(img, "Baslamak icin bir tusa bas, iptal icin ESC",
                (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    cv2.imshow("Rota Dogrulama", img)
    key = cv2.waitKey(0) & 0xFF
    cv2.destroyWindow("Rota Dogrulama")
    return key != 27


# ─── Başlangıç konumu (orijinal) ─────────────────────────────────────────────
def get_stable_position(mav, n=INIT_SAMPLES):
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
    costs = []
    for i, wp in enumerate(wps):
        d = haversine(lat0, lon0, wp[0], wp[1])
        c = d
        if hdg0 is not None:
            c += (abs(angle_diff(hdg0, wp[2])) / 180.0) * HEADING_WEIGHT_M
        costs.append((c, i))
    best_cost = min(c for c, _ in costs)
    cands = [i for c, i in costs if c <= best_cost + LOC_DIST_MARGIN_M]
    return min(cands)


# ─── Rota takip yardımcıları (orijinal) ──────────────────────────────────────
def advance_progress(wps, idx, cur_lat, cur_lon, window=PROGRESS_WINDOW):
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
    b1 = path_bearing(wps, idx)
    b2 = path_bearing(wps, min(idx + ahead, len(wps) - 1))
    if b1 is None or b2 is None:
        return 0.0
    return abs(angle_diff(b2, b1))


def lookahead_target(wps, idx, cur_lat, cur_lon, look_m):
    tgt = idx
    for i in range(idx, len(wps)):
        d = haversine(cur_lat, cur_lon, wps[i][0], wps[i][1])
        tgt = i
        if d >= look_m:
            break
    return tgt


# ─── Direksiyon (orijinal) ────────────────────────────────────────────────────
def steering_command(diff, prev_diff, idx):
    max_angle = 54.0
    if idx < 5:
        max_angle = 24.0
    d_term = angle_diff(diff, prev_diff)
    ratio = (diff + KD * d_term) / max_angle
    ratio = max(-1.0, min(1.0, ratio))
    return STEER_CENTER + ratio * STEER_RANGE


def clamp_steer(v):
    return int(max(STEER_CENTER - STEER_RANGE, min(STEER_CENTER + STEER_RANGE, v)))


def send_steering(sock, steering):
    s = clamp_steer(steering)
    if abs(s - STEER_CENTER) < 2:
        s = clamp_steer(s + random.choice([-1, 0, 1]))
    sock.send(f"SN{s}\n".encode())
    time.sleep(0.02)   # 0.05 → 0.02


def send_speed(sock, speed):
    sock.send(f"SN{speed}\n".encode())
    time.sleep(0.02)   # 0.05 → 0.02


# ============================ MAIN ============================================
def main():
    global obstacle_speed, engel_algilandi, kacis_aktif, motor_sock_global

    pist  = read_waypoints(PIST_CSV)
    hedef = read_waypoints(HEDEF_CSV)

    if not hedef:
        print("[ERROR] hedef.csv boş veya yok.")
        return
    if not pist:
        print("[WARN] pist.csv yok → pist=hedef alınıyor.")
        pist = hedef

    # 1) DOĞRULAMA
    jumps, bad_overlap = validate_routes(pist, hedef)
    allp   = pist + hedef
    lats   = [p[0] for p in allp]
    lons   = [p[1] for p in allp]
    bounds = (min(lats), max(lats), min(lons), max(lons))
    W, H   = 800, 600
    base   = build_base_map(pist, hedef, bounds, W, H)

    if SHOW_PREVIEW:
        if not show_validation_preview(base, pist, hedef, jumps, bad_overlap, bounds, W, H):
            print("[INFO] Kullanıcı iptal etti.")
            return

    waypoints = remove_jumps(read_waypoints(DRIVE_CSV), JUMP_THRESH_M)
    if not waypoints:
        print("[ERROR] Sürüş rotası boş.")
        return

    # 2) BAĞLANTILAR
    mav = mavutil.mavlink_connection(MAV_SERIAL, baud=MAV_BAUD)
    print("[INFO] MAVLink bağlandı.")

    motor_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    motor_sock.connect((TCP_IP, TCP_PORT))
    motor_sock_global = motor_sock
    print("[INFO] Motor ESP bağlandı.")

    servo_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    servo_sock.connect((SERVO_IP, SERVO_PORT))
    print("[INFO] Servo ESP bağlandı.")

    threading.Thread(target=udp_listener, daemon=True).start()
    send_speed(motor_sock, SPEED_STOP)

    # 3) BAŞLANGIÇ KONUMU
    print("[INFO] Başlangıç konumu belirleniyor (lütfen bekleyin)...")
    pos = get_stable_position(mav)
    idx = 0
    if pos is None:
        print("[WARN] GPS alınamadı → 0. noktadan başlanıyor.")
    else:
        lat0, lon0, hdg0, spread = pos
        if spread > INIT_MAX_SPREAD_M:
            print(f"[WARN] GPS oturmamış (yayılma {spread:.2f}m).")
        if hdg0 is None:
            print("[WARN] Başlangıçta geçerli yön yok.")
        idx = localize_start(waypoints, lat0, lon0, hdg0)
        hd  = "yok" if hdg0 is None else f"{hdg0:.0f}°"
        print(f"[INFO] Başlangıç noktası: #{idx}/{len(waypoints)-1} "
              f"(yayılma {spread:.2f}m, yön {hd})")

    # 4) SÜRÜŞ
    print("[INFO] Sürüş başlıyor.")
    send_speed(motor_sock_global, SPEED_FWD)
    steer_state = float(STEER_CENTER)
    prev_diff   = 0.0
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
                cur_hdg = last_hdg
            # Her durumda güncelle (65535 değilse)
            if cur_hdg != 0.0:
                with pusula_lock:
                    son_pusula = cur_hdg

            # GPS zıplama filtresi
            if last_lat is not None:
                jd = haversine(last_lat, last_lon, cur_lat, cur_lon)
                if jd > 10.0:
                    print(f"[WARN] GPS zıplaması ({jd:.2f}m) atlandı.")
                    continue
            last_lat, last_lon = cur_lat, cur_lon

            # ── ENGEL ALGILANDI → anında dur, kaçış thread başlat ───────────
            if engel_algilandi and not kacis_aktif:
                kacis_aktif     = True
                obstacle_speed  = SPEED_FWD   # ana döngü artık karışmaz
                engel_algilandi = False        # tekrar tetiklenmesin
                # Anında dur — thread başlamasını bekleme
                try:
                    motor_sock.sendall(f"SN{SPEED_STOP}\n".encode())
                except Exception:
                    pass
                print(f"[ENGEL] Araç durduruldu. Kaçış thread başlıyor.")
                t = threading.Thread(
                    target=kacis_thread,
                    args=(servo_sock, cur_lat, cur_lon),
                    daemon=True
                )
                t.start()

            # Kaçış sırasında GPS döngüsü çalışmaya devam eder ama
            # motor komutu gönderilmez (engeldenKC halleder)
            if kacis_aktif:
                if SHOW_LIVE_MAP:
                    img = base.copy()
                    cx, cy = latlon_to_xy(cur_lat, cur_lon, bounds, W, H)
                    cv2.circle(img, (cx, cy), 7, (0, 0, 255), -1)
                    with engel_lock:
                        for elat, elon in engel_noktalari:
                            ex, ey = latlon_to_xy(elat, elon, bounds, W, H)
                            cv2.drawMarker(img, (ex, ey), (0, 0, 255),
                                           cv2.MARKER_CROSS, 20, 2)
                            cv2.putText(img, "ENGEL", (ex+5, ey-10),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
                    cv2.putText(img, "KACIS MANEVRASI", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 165, 255), 2)
                    cv2.imshow("Arac ve Rota", img)
                    if (cv2.waitKey(1) & 0xFF) == 27:
                        break
                continue

            # ── NORMAL SÜRÜŞ ──────────────────────────────────────────────────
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
                with engel_lock:
                    for elat, elon in engel_noktalari:
                        ex, ey = latlon_to_xy(elat, elon, bounds, W, H)
                        cv2.drawMarker(img, (ex, ey), (0, 0, 255),
                                       cv2.MARKER_CROSS, 20, 2)
                        cv2.putText(img, "ENGEL", (ex+5, ey-10),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
                cv2.imshow("Arac ve Rota", img)
                if (cv2.waitKey(1) & 0xFF) == 27:
                    break

            # Engel hız kontrolü
            if obstacle_speed == SPEED_STOP:
                send_speed(motor_sock_global, SPEED_STOP)
                continue
            elif obstacle_speed == SPEED_SLOW:
                send_speed(motor_sock_global, SPEED_SLOW)
            else:
                send_speed(motor_sock_global, SPEED_FWD)

            # Direksiyon
            tb   = bearing(cur_lat, cur_lon, tgt_lat, tgt_lon)
            diff = angle_diff(tb, cur_hdg)
            raw  = steering_command(diff, prev_diff, idx)
            prev_diff = diff

            if tgt_idx == len(waypoints) - 1 and dist_tgt < 4.0:
                raw = STEER_CENTER

            steer_state = STEER_SMOOTH * steer_state + (1 - STEER_SMOOTH) * raw
            send_steering(motor_sock_global, steer_state)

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
        send_steering(motor_sock_global, STEER_CENTER)
        send_speed(motor_sock_global, SPEED_STOP)
        try:
            motor_sock_global.close()
        except Exception:
            pass
        servo_sock.close()
        mav.close()
        cv2.destroyAllWindows()

#tamam yapti klaçti ama gps kulanarak yeni rota yapsn kaçka manevrasi gibi o kirmizi nin etraninndan dolan masi için çunku geri gitti falan yapti da yanliş yerden gps ile geldigi için yanliş duz girmedi zaten yamuk girdi 
if __name__ == "__main__":
    main()
