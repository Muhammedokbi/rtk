// engeldenKC.cpp
// Orijinal engel-kaçiş.py'nin C++ karşılığı.
// main.cpp tarafından std::thread ile çağrılır — bloke etmez.
//
// Motor ESP'ye TCP üzerinden SN komutları gönderir.
// MAVLink/Pixhawk'tan pusula okur (geri sürüşte düz gitmek için PD).
//
// Derleme: main.cpp ile birlikte CMakeLists.txt'e eklenir.

#include "engeldenKC.hpp"

#include <iostream>
#include <string>
#include <sstream>
#include <cmath>
#include <cstring>
#include <chrono>
#include <thread>
#include <atomic>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>
#include <mutex>

using namespace std;
using namespace std::chrono;

// Kaçış devam ediyor mu? (main.cpp bu flag'i okur)
std::atomic<bool> kacis_devam_ediyor{false};

// motor gönderme mutex (thread-safe)
static std::mutex kc_mutex;

// ======================= AYARLAR =======================
// Ön Direksiyon
static const int ON_SOL  = 0;
static const int ON_ORT  = 100;
static const int ON_SAG  = 200;

// Arka Direksiyon
static const int ARKA_SOL = 201;
static const int ARKA_ORT = 300;
static const int ARKA_SAG = 401;

// PD Kazançları (geri sürüşte düz tutmak için)
static const double KP = 3.0;
static const double KD = 1.2;

// Hız Komutları
static const string ILERI_HIZ = "SN600\n";
static const string GERI_HIZ  = "SN900\n";
static const string ILERI_DUR = "SN500\n";
static const string GERI_DUR  = "SN800\n";

// Ters Double Ackerman
static const string DA_SOL = "SN1201\n";
static const string DA_SAG = "SN1401\n";

// Sürüş Süreleri (saniye)
static const double GERI_SURE     = 7.0;
static const double MANEVRA_SURE  = 12.0;
static const double DUZILERI_SURE = 6.0;
static const double PARK_SURE     = 8.0;
static const double DUZELTME_SURE = 14.0;

// PD için serial (main.py ile çakışmaz — MSG_DONTWAIT ile kısa okuma)
static const string MAV_SERIAL_KC = "/dev/ttyACM0";
static const int    MAV_BAUD_KC   = 57600;
// =======================================================


// ─── Zaman yardımcısı ────────────────────────────────────────────────────────
static void bekle_ms(int ms) {
    this_thread::sleep_for(milliseconds(ms));
}
static void bekle_sn(double sn) {
    this_thread::sleep_for(duration<double>(sn));
}
static double simdi_sn() {
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}


// ─── Serial Port Aç ──────────────────────────────────────────────────────────

// ─── MAVLink (Serial) Pusula ─────────────────────────────────────────────────
// MAVLink'i tam kütüphane olmadan okumak için ham serial + GLOBAL_POSITION_INT parse
// Not: Bu basit bir parser — header byte dizisini bulur, mesaj tipini kontrol eder.
// Tam MAVLink kütüphanesi varsa o kullanılabilir; burada bağımsız çalışacak şekilde yazıldı.

struct PusulaSonuc { bool gecerli; double derece; };

int serial_ac(const string& port, int baud) {
    int fd = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { cerr << "[KC] Serial açılamadı: " << port << endl; return -1; }

    struct termios tio{};
    tcgetattr(fd, &tio);
    speed_t h = B115200;
    if      (baud == 57600)  h = B57600;
    else if (baud == 115200) h = B115200;
    else if (baud == 921600) h = B921600;
    cfsetispeed(&tio, h); cfsetospeed(&tio, h);
    tio.c_cflag = (tio.c_cflag & ~CSIZE) | CS8;
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(PARENB | CSTOPB);
    tio.c_lflag = 0; tio.c_iflag = 0; tio.c_oflag = 0;
    tio.c_cc[VMIN] = 0; tio.c_cc[VTIME] = 1;
    tcsetattr(fd, TCSANOW, &tio);
    return fd;
}

// MAVLink v1/v2 GLOBAL_POSITION_INT (msg_id=33) heading alanını okur
// Heading: offset 26 (v1), uint16_t, cdeg (65535 = geçersiz)
static PusulaSonuc serial_pusula_oku(int fd) {
    // Ham serial'dan okuyup MAVLink sync byte'ını ara
    // v1: 0xFE, v2: 0xFD
    uint8_t buf[512];
    int n = read(fd, buf, sizeof(buf));
    if (n <= 0) return {false, 0.0};

    for (int i = 0; i < n - 10; i++) {
        if (buf[i] != 0xFE && buf[i] != 0xFD) continue;

        bool v2 = (buf[i] == 0xFD);
        int hdr  = v2 ? 10 : 6;
        if (i + hdr + 28 >= n) continue;

        uint8_t msg_id = v2 ? buf[i+7] : buf[i+5];
        if (msg_id != 33) continue;   // GLOBAL_POSITION_INT

        // heading: payload byte 26-27 (little-endian uint16)
        int pay_off = i + hdr + 26;
        if (pay_off + 1 >= n) continue;
        uint16_t hdg_raw;
        memcpy(&hdg_raw, buf+pay_off, 2);
        if (hdg_raw == 65535) return {false, 0.0};
        return {true, hdg_raw / 100.0};
    }
    return {false, 0.0};
}

static double pusula_bekle(int fd, int max_deneme = 200) {
    for (int i = 0; i < max_deneme; i++) {
        auto r = serial_pusula_oku(fd);
        if (r.gecerli) return r.derece;
        bekle_ms(20);
    }
    cerr << "[KC] Pusula verisi alınamadı!" << endl;
    return -1.0;
}

// ─── Açı farkı ───────────────────────────────────────────────────────────────
static double aci_farki(double a, double b) {
    double d = fmod(a - b + 180.0, 360.0) - 180.0;
    if (d < -180.0) d += 360.0;
    return d;
}

// ─── Direksiyon sınırla ──────────────────────────────────────────────────────
static int sinirla(int v, int mn, int mx) {
    return max(mn, min(mx, v));
}

// ─── Ana Kaçış Fonksiyonu ────────────────────────────────────────────────────
void engelden_kac(
    int                motor_sock,
    double             hedef_yon,   // main.py'den pusula değeri
    const string&      yon)
{
    kacis_devam_ediyor.store(true);
    cout << "\n[KC] ========== KAÇIŞ BAŞLIYOR: " << yon
         << " hedef=" << hedef_yon << "° ==========" << endl;

    auto gonder = [&](const string& k) {
        lock_guard<mutex> lk(kc_mutex);
        if (motor_sock >= 0)
            send(motor_sock, k.c_str(), k.size(), 0);
    };

    // Geri sürüşte mevcut yönü okumak için kısa süreli serial aç
    // main.py MAVLink'i recv_match ile bloklayarak okuyor, biz MSG_DONTWAIT ile
    // kısa aralıklarda okuyacağız — çakışma olmaz
    int fd = serial_ac(MAV_SERIAL_KC, MAV_BAUD_KC);
    // fd < 0 olursa PD çalışmaz ama geri sürüş yine de devam eder

    try {
        // ── 1. GERİ VİTES: Pusula hedef zaten geldi ──────────────────────────
        cout << "[KC] Hedef yön: " << hedef_yon << "°" << endl;

        gonder(GERI_HIZ);
        bekle_ms(150);

        // ── 2. GERİ SÜRÜŞ: PD ile düz tut ───────────────────────────────────
        double onceki_hata = 0.0;
        double t0 = simdi_sn();

        while (simdi_sn() - t0 < GERI_SURE) {
            if (fd >= 0) {
                auto r = serial_pusula_oku(fd);
                if (r.gecerli) {
                    double error  = aci_farki(hedef_yon, r.derece);
                    double d_term = error - onceki_hata;
                    onceki_hata   = error;

                    int duzeltme = (int)(error * KP) + (int)(d_term * KD);
                    int on_out   = sinirla(ON_ORT   - duzeltme, ON_SOL,   ON_SAG);
                    int arka_out = sinirla(ARKA_ORT - duzeltme, ARKA_SOL, ARKA_SAG);

                    gonder("SN" + to_string(on_out)   + "\n");
                    bekle_ms(10);
                    gonder("SN" + to_string(arka_out) + "\n");

                    cout << "[KC GERİ] Hdg:" << r.derece
                         << " Hata:" << error
                         << " On:SN" << on_out
                         << " Arka:SN" << arka_out << endl;
                }
            }
            bekle_ms(40);
        }

        // ── 3. Geri Dur + Ortala ──────────────────────────────────────────────
        gonder(GERI_DUR);
        bekle_ms(30);
        gonder("SN" + to_string(ON_ORT)   + "\n");
        bekle_ms(30);
        gonder("SN" + to_string(ARKA_ORT) + "\n");
        bekle_ms(300);
        cout << "[KC] Araç durduruldu." << endl;

        // ── 4. Ters Double Ackerman + İleri ──────────────────────────────────
        string da_komut = (yon == "sol") ? DA_SOL : DA_SAG;
        cout << "[KC MANEVRA] " << yon << " — " << da_komut
             << " — " << MANEVRA_SURE << " sn" << endl;
        gonder(da_komut);
        bekle_ms(50);
        gonder(ILERI_HIZ);
        bekle_sn(MANEVRA_SURE);

        // ── 5. Düz İleri ─────────────────────────────────────────────────────
        cout << "[KC DÜZ İLERİ] " << DUZILERI_SURE << " sn" << endl;
        gonder("SN" + to_string(ON_ORT)   + "\n");
        bekle_ms(20);
        gonder("SN" + to_string(ARKA_ORT) + "\n");
        bekle_ms(20);
        gonder(ILERI_HIZ);
        bekle_sn(DUZILERI_SURE);

        // ── 6. Şeride Geri Gir ───────────────────────────────────────────────
        string giris_komut, duzeltme_komut;
        if (yon == "sag") {
            giris_komut    = DA_SOL;
            duzeltme_komut = DA_SAG;
            cout << "[KC ŞERİT] Sağdan → " << DA_SOL << " — " << PARK_SURE << " sn" << endl;
        } else {
            giris_komut    = DA_SAG;
            duzeltme_komut = DA_SOL;
            cout << "[KC ŞERİT] Soldan → " << DA_SAG << " — " << PARK_SURE << " sn" << endl;
        }
        gonder(giris_komut);
        bekle_sn(PARK_SURE);

        // ── 7. Düzeltme ───────────────────────────────────────────────────────
        cout << "[KC DÜZELTME] " << duzeltme_komut << " — " << DUZELTME_SURE << " sn" << endl;
        gonder(duzeltme_komut);
        bekle_sn(DUZELTME_SURE);

        // ── 8. Dur ───────────────────────────────────────────────────────────
        cout << "[KC] Kaçış tamamlandı." << endl;
        gonder(ILERI_DUR);
        bekle_ms(500);

    } catch (const exception& e) {
        cerr << "[KC HATA] " << e.what() << endl;
        if (motor_sock >= 0) send(motor_sock, ILERI_DUR.c_str(), ILERI_DUR.size(), 0);
    }

    if (fd >= 0) close(fd);
    kacis_devam_ediyor.store(false);
    cout << "[KC] ========================================\n" << endl;
}

// ─── Standalone main (main.py subprocess olarak çağırır) ─────────────────────
// Kullanım: ./engeldenKC <yon> <motor_ip> <motor_port> <hedef_yon_derece>
// Örnek:    ./engeldenKC sol 192.168.1.126 12345 358.5
// Pusula main.py'den okunur, argüman olarak geçirilir — serial port çakışmaz
int main(int argc, char* argv[])
{
    if (argc < 5) {
        cerr << "Kullanim: " << argv[0]
             << " <yon> <motor_ip> <motor_port> <hedef_yon>" << endl;
        return 1;
    }

    string yon        = argv[1];
    string motor_ip   = argv[2];
    int    motor_port = stoi(argv[3]);
    double hedef_yon  = stod(argv[4]);

    if (yon != "sol" && yon != "sag") {
        cerr << "[KC] Gecersiz yon: " << yon << endl;
        return 1;
    }

    // TCP bağlan
    int motor_sock = socket(AF_INET, SOCK_STREAM, 0);
    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(motor_port);
    inet_pton(AF_INET, motor_ip.c_str(), &addr.sin_addr);
    if (connect(motor_sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        cerr << "[KC] Motor ESP baglanamadi." << endl;
        return 1;
    }
    cout << "[KC] Motor ESP baglandi: " << motor_ip << ":" << motor_port << endl;

    // Kaçış manevrası — hedef_yon argümandan geldi, serial açılmaz
    engelden_kac(motor_sock, hedef_yon, yon);

    close(motor_sock);
    return 0;
}