# -*- coding: utf-8 -*-
import socket
import time
from pymavlink import mavutil

# ======================= AYARLAR =======================
TCP_IP     = "192.168.1.126"
TCP_PORT   = 12345
MAV_SERIAL = "/dev/ttyACM0"
MAV_BAUD   = 115200

# --- Ön Direksiyon (0-200) ---
ON_SOL = 0
ON_ORT = 100
ON_SAG = 200

# --- Arka Direksiyon (201-401) ---
ARKA_SOL = 201
ARKA_ORT = 300
ARKA_SAG = 401

# --- PD Kazançları (sadece geri sürüşte kullanılır) ---
KP = 3.0
KD = 1.2

# --- Hız Komutları ---
ILERI_HIZ = "SN600\n"   # 500-755 ileri
GERI_HIZ  = "SN900\n"   # 800-950 geri
ILERI_DUR = "SN500\n"   # İleri dur (ani fren YOK — sadece bu gönderilir)
GERI_DUR  = "SN800\n"   # Geri dur (sadece geri vitesten çıkarken kullanılır)

# --- Ters Double Ackerman Komutları (1201-1401) ---
DA_SOL = "SN1201\n"   # Sola manevra: ön sol + arka sağ
DA_SAG = "SN1401\n"   # Sağa manevra: ön sağ + arka sol

# --- Sürüş Süreleri (saniye) ---
GERI_SURE     = 7.0    # ← Geri gidiş süresi
MANEVRA_SURE  = 12.0   # ← Ters Double Ackerman manevra süresi
DUZILERI_SURE = 6.0    # ← Manevra sonrası düz ileri gidiş süresi
PARK_SURE     = 8.0   # ← Şeride giriş süresi (karşı DA komutu)
DUZELTME_SURE = 14.0    # ← Düzeltme süresi (şerit girişinin tersi DA komutu)
# =======================================================


def angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def pusula_oku(mav):
    msg = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
    if msg and msg.hdg != 65535:
        return msg.hdg / 100.0
    return None


def pusula_bekle(mav, deneme=50, timeout=1):
    for _ in range(deneme):
        msg = mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=timeout)
        if msg and msg.hdg != 65535:
            return msg.hdg / 100.0
    return None


def gonder(sock, komut):
    try:
        sock.sendall(komut.encode('utf-8'))
    except Exception as e:
        print(f"[SOKET HATA] {e}")


def dur(sock):
    """Sadece ileri durdurma komutu — ani fren yok, SN300 gitmiyor."""
    gonder(sock, ILERI_DUR)


def geri_dur(sock):
    """Geri vitesten çıkarken durdurma + direksiyonları ortala."""
    gonder(sock, GERI_DUR)
    time.sleep(0.03)
    gonder(sock, f"SN{ON_ORT}\n")
    time.sleep(0.03)
    gonder(sock, f"SN{ARKA_ORT}\n")


def otonom_geri_git_ve_sor():

    # ── Bağlantılar ──────────────────────────────────────────────────────────
    try:
        print("[MAVLINK] Pixhawk'a bağlanılıyor...")
        mav = mavutil.mavlink_connection(MAV_SERIAL, baud=MAV_BAUD)

        print(f"[TCP] ESP32'ye bağlanılıyor ({TCP_IP}:{TCP_PORT})...")
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(5.0)
        sock.connect((TCP_IP, TCP_PORT))
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("[OK] Bağlantılar başarıyla kuruldu.\n")
    except Exception as e:
        print(f"[HATA] Bağlantı kurulamadı: {e}")
        return

    try:
        # ── 1. GERİ VİTES: Pusula kilitle ────────────────────────────────────
        print("[PUSULA] Geri vites için yön bekleniyor...")
        target_hdg = pusula_bekle(mav)
        if target_hdg is None:
            print("[HATA] Pixhawk'tan pusula verisi alınamadı!")
            return
        print(f"[KİLİTLENDİ] Geri Vites Hedef: {target_hdg:.2f}°\n")

        gonder(sock, GERI_HIZ)
        time.sleep(0.15)

        # ── 2. GERİ SÜRÜŞ: Ön + Arka direksiyon PD ile düz tut ──────────────
        onceki_hata = 0.0
        start_time  = time.time()

        while time.time() - start_time < GERI_SURE:
            current_hdg = pusula_oku(mav)
            if current_hdg is not None:
                error  = angle_diff(target_hdg, current_hdg)
                d_term = error - onceki_hata
                onceki_hata = error

                duzeltme = int(error * KP) + int(d_term * KD)

                on_out   = max(ON_SOL,  min(ON_SAG,  ON_ORT   - duzeltme))
                arka_out = max(ARKA_SOL, min(ARKA_SAG, ARKA_ORT - duzeltme))

                gonder(sock, f"SN{on_out}\n")
                time.sleep(0.01)
                gonder(sock, f"SN{arka_out}\n")

                print(
                    f"[GERİ]  Hdg:{current_hdg:.1f}°  "
                    f"Hata:{error:+.1f}°  Ön:SN{on_out}  Arka:SN{arka_out}"
                )

            time.sleep(0.04)

        # ── 3. Geri Dur + Ortala ──────────────────────────────────────────────
        geri_dur(sock)
        time.sleep(0.3)
        print("\n[DUR] Araç durduruldu.")

        # ── 4. Kullanıcıdan Yön Al ────────────────────────────────────────────
        while True:
            secim = input("\nYön seçiniz (sol / sag): ").strip().lower()
            if secim in ["sol", "sag"]:
                break
            print("[UYARI] Sadece 'sol' veya 'sag' girin.")

        # ── 5. TERS DOUBLE ACKERMAN + İLERİ (MANEVRA_SURE saniye) ────────────
        if secim == "sol":
            da_komut = DA_SOL
        else:
            da_komut = DA_SAG

        print(f"\n[MANEVRA] {secim.upper()} — {da_komut.strip()} — {MANEVRA_SURE} sn")
        gonder(sock, da_komut)
        time.sleep(0.05)
        gonder(sock, ILERI_HIZ)
        time.sleep(MANEVRA_SURE)

        # ── 6. DÜZ İLERİ (DUZILERI_SURE saniye) ─────────────────────────────
        print(f"[DÜZ İLERİ] Tekerlekler ortada — {DUZILERI_SURE} sn")
        gonder(sock, f"SN{ON_ORT}\n")
        time.sleep(0.02)
        gonder(sock, f"SN{ARKA_ORT}\n")
        time.sleep(0.02)
        gonder(sock, ILERI_HIZ)
        time.sleep(DUZILERI_SURE)

        # ── 7. ŞERİDE GERİ GİR: Karşı DA komutu (PARK_SURE saniye) ──────────
        # Sağa çıktıysa → DA_SOL (SN1201) → araç sola dönerek şeride girer
        # Sola çıktıysa → DA_SAG (SN1401) → araç sağa dönerek şeride girer
        if secim == "sag":
            giris_komut  = DA_SOL
            duzeltme_komut = DA_SAG   # Girişin tersi
            print(f"[ŞERİT GİRİŞ] Sağdan gelindi → {DA_SOL.strip()} — {PARK_SURE} sn")
        else:
            giris_komut  = DA_SAG
            duzeltme_komut = DA_SOL   # Girişin tersi
            print(f"[ŞERİT GİRİŞ] Soldan gelindi → {DA_SAG.strip()} — {PARK_SURE} sn")

        gonder(sock, giris_komut)
        time.sleep(PARK_SURE)

        # ── 8. DÜZELTME: Girişin tersi DA komutu (DUZELTME_SURE saniye) ──────
        # SN1201 gönderildiyse → SN1401 gönder
        # SN1401 gönderildiyse → SN1201 gönder
        print(f"[DÜZELTME] {duzeltme_komut.strip()} — {DUZELTME_SURE} sn")
        gonder(sock, duzeltme_komut)
        time.sleep(DUZELTME_SURE)

        # ── 9. Dur — sadece SN500, başka hiçbir şey gönderilmez ──────────────
        print("\n[DUR] Sürüş tamamlandı.")
        dur(sock)
        time.sleep(0.5)
        print("[INFO] Tüm işlemler tamamlandı.")

    except KeyboardInterrupt:
        print("\n[KULLANICI] İptal edildi.")
        dur(sock)

    except Exception as e:
        print(f"[HATA] Beklenmeyen hata: {e}")
        dur(sock)

    finally:
        sock.close()
        mav.close()
        print("[INFO] Soketler kapatıldı.")


if __name__ == "__main__":
    otonom_geri_git_ve_sor()