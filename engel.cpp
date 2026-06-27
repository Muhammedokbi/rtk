#include <iostream>
#include <numeric>
#include <iomanip>
#include <chrono>
#include <stdlib.h>
#include <vector>
#include <algorithm>
#include <stdio.h>
#include <string.h>
#include <string>
#include <sstream>
#include <queue>
#include <mutex>
#include <thread>
#include <atomic>

#include <sl/Camera.hpp>
#include <opencv2/opencv.hpp>
#include <functional>
#include <memory>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

using namespace sl;
using namespace cv;
using namespace std::chrono_literals;
using namespace std::chrono;
using namespace std;

// ─── UDP: engel.cpp → main.py (SN500/SN600 ve tarama sonuçları) ──────────────
const char* UDP_IP   = "127.0.0.1";
const int   UDP_PORT = 5005;
int udp_sock = -1;
struct sockaddr_in server_addr{};

// ─── UDP: main.py → engel.cpp (TARA_SOL / TARA_SAG / NORMAL komutları) ──────
const int UDP_RECV_PORT = 5006;
int udp_recv_sock = -1;

// ─── Tarama Modu ─────────────────────────────────────────────────────────────
// NORMAL   : sürekli önü tara, SN500/SN600 gönder
// DURAKLAT : engel algılandı, main.py servo işini bitirene kadar tarama yapma
// TARA_SOL : main.py "TARA_SOL" gönderdi → sol bölgeyi tara, sonucu gönder
// TARA_SAG : main.py "TARA_SAG" gönderdi → sağ bölgeyi tara, sonucu gönder
enum class Mod { NORMAL, DURAKLAT, TARA_SOL, TARA_SAG };
std::atomic<Mod> mod{ Mod::NORMAL };

// ─── Kamera / ZED ────────────────────────────────────────────────────────────
sl::Camera zed;
sl::ERROR_CODE returned_state;
sl::Mat image, depth_map_i, depth_map;
cv::Mat cvImage, cvDepthMap_i, cvDepthMap, obstacleMap;

const int roi_x = 0, roi_y = 500;
const int roi_weight = 1280, roi_height = 150;
const int ynoktasi = 50;
const int ort_depth = 10;
int serialengel = 14913510;

cv::Scalar yellow = cv::Scalar(0, 255, 255);
cv::Scalar green  = cv::Scalar(0, 255, 0);
cv::Scalar red    = cv::Scalar(0, 0, 255);

// ─── UDP Gönder ──────────────────────────────────────────────────────────────
void udp_connect()
{
    udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_sock < 0) { cerr << "[UDP] Socket hatası!" << endl; return; }
    server_addr.sin_family = AF_INET;
    server_addr.sin_port   = htons(UDP_PORT);
    inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr);
    cout << "[UDP] main.py → " << UDP_IP << ":" << UDP_PORT << endl;
}

void udp_send(const string& mesaj)
{
    if (udp_sock < 0) { udp_connect(); if (udp_sock < 0) return; }
    sendto(udp_sock, mesaj.c_str(), mesaj.size(), 0,
           (struct sockaddr*)&server_addr, sizeof(server_addr));
}

// ─── Komut Dinleyici Thread: main.py → engel.cpp ─────────────────────────────
// "TARA_SOL", "TARA_SAG", "NORMAL", "DURAKLAT" string komutlarını dinler
void komut_dinle()
{
    udp_recv_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_recv_sock < 0) { cerr << "[RECV] Socket hatası!" << endl; return; }

    struct timeval tv{}; tv.tv_sec = 0; tv.tv_usec = 100000;
    setsockopt(udp_recv_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons(UDP_RECV_PORT);

    if (bind(udp_recv_sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        cerr << "[RECV] Bind hatası (port " << UDP_RECV_PORT << ")" << endl;
        close(udp_recv_sock); return;
    }
    cout << "[RECV] Komut dinleyici başladı (port " << UDP_RECV_PORT << ")" << endl;

    char buf[64];
    while (true) {
        ssize_t n = recvfrom(udp_recv_sock, buf, sizeof(buf)-1, 0, nullptr, nullptr);
        if (n <= 0) continue;
        buf[n] = '\0';
        string k(buf);

        if      (k == "TARA_SOL")  { mod.store(Mod::TARA_SOL);  cout << "[MOD] TARA_SOL" << endl; }
        else if (k == "TARA_SAG")  { mod.store(Mod::TARA_SAG);  cout << "[MOD] TARA_SAG" << endl; }
        else if (k == "NORMAL")    { mod.store(Mod::NORMAL);     cout << "[MOD] NORMAL"   << endl; }
        else if (k == "DURAKLAT")  { mod.store(Mod::DURAKLAT);  cout << "[MOD] DURAKLAT" << endl; }
    }
}

// ─── Kamera Aç ───────────────────────────────────────────────────────────────
void opencamera()
{
    sl::InitParameters p;
    p.camera_resolution = RESOLUTION::HD720;
    p.depth_mode        = DEPTH_MODE::NEURAL;
    p.camera_fps        = 30;
    p.input.setFromSerialNumber(serialengel);
    auto s = zed.open(p);
    if (s != ERROR_CODE::SUCCESS) {
        cout << "Camera Open: " << sl::toString(s) << ". Exit." << endl;
        exit(1);
    }
}

// ─── Frame Çek ───────────────────────────────────────────────────────────────
void camsettings()
{
    zed.retrieveImage(image,       VIEW::LEFT);
    zed.retrieveImage(depth_map_i, VIEW::DEPTH);
    zed.retrieveMeasure(depth_map,  MEASURE::DEPTH);

    cvImage = cv::Mat(image.getHeight(), image.getWidth(),
                      CV_8UC4, image.getPtr<sl::uchar1>(sl::MEM::CPU));

    cvDepthMap_i = cv::Mat(depth_map_i.getHeight(), depth_map_i.getWidth(),
                           CV_8UC4, depth_map_i.getPtr<sl::uchar1>(sl::MEM::CPU));
    cv::cvtColor(cvDepthMap_i, cvDepthMap_i, cv::COLOR_BGRA2GRAY);
    cv::cvtColor(cvDepthMap_i, cvDepthMap_i, cv::COLOR_GRAY2BGR);

    cvDepthMap = cv::Mat(depth_map.getHeight(), depth_map.getWidth(),
                         CV_32FC1, depth_map.getPtr<sl::uchar1>(sl::MEM::CPU));

    cv::Rect roi(roi_x, roi_y, roi_weight, roi_height);
    obstacleMap = cvDepthMap_i(roi);
}

// ─── Bölge Tara ──────────────────────────────────────────────────────────────
// x_min / x_max: kamera görüntüsündeki x aralığı
// Dönüş: true = engel var (kırmızı veya sarı nokta çıktı)
bool bolge_tara(int x_min, int x_max)
{
    vector<cv::Scalar> colors;

    for (int i = x_min; i < x_max; i += 40) {
        vector<float> distances;
        for (int j = 0; j < ort_depth; j++)
            distances.push_back(cvDepthMap.at<float>(500, i) / 1000.0f);

        float avg = accumulate(distances.begin(), distances.end(), 0.0f) / distances.size();

        cv::Scalar renk = (avg < 1.0f) ? red
                        : (avg < 4.0f) ? yellow
                        : green;

        int px = i - roi_x;
        if (px >= 0 && px < obstacleMap.cols) {
            cv::circle(obstacleMap, cv::Point(px, ynoktasi), 5, renk, -1);
            stringstream ss; ss << fixed << setprecision(2) << avg;
            cv::putText(obstacleMap, ss.str(),
                        cv::Point(px, ynoktasi - 20),
                        cv::FONT_HERSHEY_SIMPLEX, 0.4, green, 1);
        }
        colors.push_back(renk);
    }

    int kirmizi = count(colors.begin(), colors.end(), red);
    int sari    = count(colors.begin(), colors.end(), yellow);
    // Kırmızı VEYA sarı varsa engel say
    return (kirmizi > 0 || sari > 0);
}

// ─── Görüntü Göster ──────────────────────────────────────────────────────────
void goruntuler()
{
    cv::imshow("Image",      cvImage);
    cv::imshow("Depth Map",  cvDepthMap_i);
    cv::imshow("Obstacle",   obstacleMap);
}

// ─── Ana İşlem ───────────────────────────────────────────────────────────────
void isle()
{
    // Tarama sayacları (3 frame ortalaması için)
    static int  tara_frame   = 0;
    static bool tara_engel   = false;

    Mod m = mod.load();

    if (m == Mod::NORMAL) {
        // ── Önü tara ─────────────────────────────────────────────────────────
        // Nokta renklerini ayrı say
        vector<cv::Scalar> on_colors;
        for (int i = 400; i < 880; i += 40) {
            vector<float> distances;
            for (int j = 0; j < ort_depth; j++)
                distances.push_back(cvDepthMap.at<float>(500, i) / 1000.0f);
            float avg = accumulate(distances.begin(), distances.end(), 0.0f) / distances.size();
            cv::Scalar renk = (avg < 1.0f) ? red : (avg < 4.0f) ? yellow : green;
            on_colors.push_back(renk);
        }
        int kirmizi_on = count(on_colors.begin(), on_colors.end(), red);
        int sari_on    = count(on_colors.begin(), on_colors.end(), yellow);

        static string last = "";
        static auto   lt   = steady_clock::now();
        auto now     = steady_clock::now();
        float elapsed = duration<float>(now - lt).count();

        string bilgi;
        if      (kirmizi_on > 0) bilgi = "SN500";   // <1m → DUR + tarama
        else                     bilgi = "SN600";   // sarı veya yeşil → İLERİ (sarı yavaşlatmaz)

        if (bilgi != last || elapsed > 1.0f) {
            udp_send(bilgi);
            last = bilgi; lt = now;
        }
        cout << "[NORMAL] " << bilgi << endl;

    } else if (m == Mod::DURAKLAT) {
        // ── Engel algılandı, servo dönüyor, biz bekliyoruz ───────────────────
        // Hiçbir şey göndermiyoruz, main.py zaten SPEED_STOP'ta
        cout << "[DURAKLAT] Servo bekleniyor..." << endl;

    } else if (m == Mod::TARA_SOL) {
        // ── Kamera sola döndü → görüntünün ortasını tara ─────────────────────
        bool engel = bolge_tara(400, 880);
        tara_frame++;
        if (engel) tara_engel = true;

        cout << "[TARA_SOL] frame=" << tara_frame << " engel=" << engel << endl;

        if (tara_frame >= 3) {
            string sonuc = tara_engel ? "solEngel" : "solTemiz";
            udp_send(sonuc);
            cout << "[TARA_SOL] Sonuç: " << sonuc << endl;
            tara_frame = 0; tara_engel = false;
            mod.store(Mod::DURAKLAT);
        }

    } else if (m == Mod::TARA_SAG) {
        // ── Kamera sağa döndü → görüntünün ortasını tara ─────────────────────
        bool engel = bolge_tara(400, 880);
        tara_frame++;
        if (engel) tara_engel = true;

        cout << "[TARA_SAG] frame=" << tara_frame << " engel=" << engel << endl;

        if (tara_frame >= 3) {
            string sonuc = tara_engel ? "sagEngel" : "sagTemiz";
            udp_send(sonuc);
            cout << "[TARA_SAG] Sonuç: " << sonuc << endl;
            tara_frame = 0; tara_engel = false;
            mod.store(Mod::DURAKLAT);
        }
    }
}

// ─── Ana Döngü ───────────────────────────────────────────────────────────────
void client()
{
    udp_connect();
    while (true) {
        returned_state = zed.grab();
        if (returned_state == ERROR_CODE::SUCCESS) {
            camsettings();
            isle();
            goruntuler();
            char k = waitKey(1);
            if (k == 27 || k == 'q') {
                destroyAllWindows();
                if (udp_sock >= 0)      close(udp_sock);
                if (udp_recv_sock >= 0) close(udp_recv_sock);
                exit(0);
            }
        }
    }
}

int main(int argc, char* argv[])
{
    opencamera();
    thread t(komut_dinle);
    t.detach();
    client();
    zed.close();
    return 0;
}