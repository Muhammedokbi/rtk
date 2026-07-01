#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <opencv2/opencv.hpp>
#include <cmath>
#include <thread>
#include <mutex>
#include <atomic>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fstream>
#include <sstream>
#include <map>
#include <vector>
#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

class SimpleKalman {
public:
    double q, r, x, p;
    SimpleKalman(double q = 0.01, double r = 0.15, double initial_value = 1.90) 
        : q(q), r(r), x(initial_value), p(1.0) {}

    double update(double measurement) {
        if (std::isnan(measurement) || std::isinf(measurement)) return x;
        p = p + q;
        double k = p / (p + r);
        x = x + k * (measurement - x);
        p = (1 - k) * p;
        return x;
    }
};

struct ParamDef {
    std::string key;
    std::string name;
    std::string type; // "int", "float", "str"
    double step;
};

class LidarVisualizer : public rclcpp::Node {
public:
    LidarVisualizer() : Node("lidar_visualizer_node") {
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
        sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", qos, std::bind(&LidarVisualizer::lidar_callback, this, std::placeholders::_1));

        kalman_sol = SimpleKalman(kalman_q, kalman_r, 1.90);
        kalman_sag = SimpleKalman(kalman_q, kalman_r, 1.90);

        param_defs = {
            {"tcp_ip",           "TCP IP",        "str",   0},
            {"tcp_port",         "TCP Port",      "int",   1},
            {"hedef_sol_mesafe", "Hedef Sol (m)", "float", 0.1},
            {"kp",               "KP Kazanc",     "float", 5.0},
            {"karar_mesafe_m",   "Karar Mes.(m)", "float", 0.05},
            {"scale",            "Olcek (px/m)",  "int",   5},
            {"kalman_q",         "Kalman Q",      "float", 0.005},
            {"kalman_r",         "Kalman R",      "float", 0.01}
        };

        // Get script path for saving files (putting them in current dir for now)
        ayar_dosya = "lidar_ayarlar.txt";
        log_dosya = "lidar_ayar_log.txt";

        cv::namedWindow(win_name, cv::WINDOW_NORMAL);
        cv::resizeWindow(win_name, width, height);
        cv::setMouseCallback(win_name, mouse_callback_wrapper, this);

        RCLCPP_INFO(this->get_logger(), "C++ LidarVisualizer baslatildi. Boyut: %dx%d", width, height);
    }

    ~LidarVisualizer() {
        tcp_aktif = false;
        if (sock >= 0) close(sock);
        cv::destroyAllWindows();
    }

    void draw_and_spin() {
        rclcpp::Rate loop_rate(10);
        while (rclcpp::ok()) {
            draw_empty_screen();
            rclcpp::spin_some(this->get_node_base_interface());
            
            char key = (char)(cv::waitKey(1) & 0xFF);
            if (key != (char)255) {
                klavye_isle(key);
            }
            if (key == 27 && !edit_mode && !ayar_acik) {
                // ESC to exit if not in edit mode
                break;
            }
            loop_rate.sleep();
        }
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
    sensor_msgs::msg::LaserScan::SharedPtr last_msg = nullptr;
    std::mutex msg_mutex;

    // EKRAN
    int width = 900, height = 650;
    int lidar_w = 600;
    int center_x = lidar_w / 2, center_y = height / 2;
    int scale = 40;
    std::string win_name = "LiDAR Canli Duvar Takibi";

    SimpleKalman kalman_sol, kalman_sag;

    // TCP
    std::string tcp_ip = "192.168.1.213";
    int tcp_port = 12345;
    int sock = -1;
    std::atomic<bool> connected{false};
    std::atomic<bool> tcp_aktif{false};
    bool ilk_hareket_gonderildi = false;

    // DUVAR TAKIP
    double hedef_sol_mesafe = 2.0;
    double kp = 160.0;
    double karar_mesafe_m = 0.5;
    double kalman_q = 0.01;
    double kalman_r = 0.15;

    // BUTON
    int btn_x1 = lidar_w + 5, btn_y1 = 20;
    int btn_x2 = width - 5,   btn_y2 = 70;

    // AYARLAR PANELİ
    bool ayar_acik = false;
    int ayar_btn_x1 = lidar_w + 5, ayar_btn_y1 = 80;
    int ayar_btn_x2 = width - 5,   ayar_btn_y2 = 115;
    int secili_param_idx = -1;
    bool edit_mode = false;
    std::string edit_buffer = "";
    int kaydet_btn_y1 = 0, kaydet_btn_y2 = 0;
    int yukle_btn_y1 = 0, yukle_btn_y2 = 0;

    std::vector<ParamDef> param_defs;
    std::string ayar_dosya, log_dosya;

    // --- PARAMETRE GET/SET ---
    std::string get_param_str(int idx) {
        if (idx == 0) return tcp_ip;
        if (idx == 1) return std::to_string(tcp_port);
        char buf[32];
        if (idx == 2) snprintf(buf, sizeof(buf), "%.2f", hedef_sol_mesafe);
        else if (idx == 3) snprintf(buf, sizeof(buf), "%.2f", kp);
        else if (idx == 4) snprintf(buf, sizeof(buf), "%.2f", karar_mesafe_m);
        else if (idx == 5) snprintf(buf, sizeof(buf), "%d", scale);
        else if (idx == 6) snprintf(buf, sizeof(buf), "%.4f", kalman_q);
        else if (idx == 7) snprintf(buf, sizeof(buf), "%.4f", kalman_r);
        return std::string(buf);
    }

    void set_param_str(int idx, const std::string& val_str) {
        try {
            if (idx == 0) tcp_ip = val_str;
            else if (idx == 1) tcp_port = std::stoi(val_str);
            else if (idx == 2) hedef_sol_mesafe = std::stod(val_str);
            else if (idx == 3) kp = std::stod(val_str);
            else if (idx == 4) karar_mesafe_m = std::stod(val_str);
            else if (idx == 5) scale = std::stoi(val_str);
            else if (idx == 6) { kalman_q = std::stod(val_str); kalman_sol.q = kalman_q; kalman_sag.q = kalman_q; }
            else if (idx == 7) { kalman_r = std::stod(val_str); kalman_sol.r = kalman_r; kalman_sag.r = kalman_r; }
        } catch(...) {}
    }

    std::map<std::string, std::string> get_all_params() {
        std::map<std::string, std::string> res;
        for (size_t i=0; i<param_defs.size(); i++) {
            res[param_defs[i].key] = get_param_str(i);
        }
        return res;
    }

    // --- DOSYA I/O ---
    std::map<std::string, std::string> read_last_settings() {
        std::map<std::string, std::string> res;
        std::ifstream f(ayar_dosya);
        if (!f.is_open()) return res;
        
        std::string content((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        size_t last_block = content.rfind("---");
        if (last_block == std::string::npos) return res;
        
        size_t start = content.rfind("[", last_block);
        if (start == std::string::npos) start = 0;
        
        std::stringstream ss(content.substr(start, last_block - start));
        std::string line;
        while(std::getline(ss, line)) {
            size_t eq = line.find("=");
            if (eq != std::string::npos && line.find("[") == std::string::npos) {
                std::string k = line.substr(0, eq);
                std::string v = line.substr(eq + 1);
                k.erase(0, k.find_first_not_of(" \t\r\n")); k.erase(k.find_last_not_of(" \t\r\n")+1);
                v.erase(0, v.find_first_not_of(" \t\r\n")); v.erase(v.find_last_not_of(" \t\r\n")+1);
                res[k] = v;
            }
        }
        return res;
    }

    std::string get_current_time_str() {
        auto now = std::chrono::system_clock::now();
        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
        char buf[100];
        std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", std::localtime(&now_c));
        return std::string(buf);
    }

    void ayarlari_kaydet() {
        auto eski = read_last_settings();
        auto yeni = get_all_params();
        std::string zaman = get_current_time_str();

        std::ofstream f(ayar_dosya, std::ios::app);
        if (f.is_open()) {
            f << "[" << zaman << "] KAYIT\n";
            for (const auto& pair : yeni) {
                f << pair.first << " = " << pair.second << "\n";
            }
            f << "---\n";
            RCLCPP_INFO(this->get_logger(), "Ayarlar kaydedildi.");
        }

        if (!eski.empty()) {
            std::vector<std::string> farklar;
            for (const auto& pair : yeni) {
                if (eski[pair.first] != pair.second) {
                    farklar.push_back("  " + pair.first + ": " + eski[pair.first] + " -> " + pair.second);
                }
            }
            std::ofstream flog(log_dosya, std::ios::app);
            if (flog.is_open()) {
                flog << "[" << zaman << "] DEGISIKLIK LOGU\n";
                if (!farklar.empty()) {
                    for (const auto& diff : farklar) flog << diff << "\n";
                } else {
                    flog << "  Degisiklik yok\n";
                }
                flog << "---\n";
            }
        }
    }

    void ayarlari_yukle() {
        auto kayit = read_last_settings();
        if (kayit.empty()) {
            RCLCPP_WARN(this->get_logger(), "Yuklenecek ayar bulunamadi!");
            return;
        }
        for (size_t i=0; i<param_defs.size(); i++) {
            if (kayit.count(param_defs[i].key)) {
                set_param_str(i, kayit[param_defs[i].key]);
            }
        }
        RCLCPP_INFO(this->get_logger(), "Ayarlar yuklendi.");
    }

    // --- KLAVYE & FARE ---
    void klavye_isle(char key) {
        if (!ayar_acik || secili_param_idx < 0) return;
        auto& pdef = param_defs[secili_param_idx];

        if (edit_mode) {
            if (key == 13 || key == '\n') { // Enter
                set_param_str(secili_param_idx, edit_buffer);
                edit_mode = false;
                edit_buffer = "";
            } else if (key == 27) { // ESC
                edit_mode = false;
                edit_buffer = "";
            } else if (key == 8 || key == 127) { // Backspace
                if (!edit_buffer.empty()) edit_buffer.pop_back();
            } else if (key >= 32 && key <= 126) {
                edit_buffer += key;
            }
        } else {
            if (key == 13 || key == '\n') {
                edit_mode = true;
                edit_buffer = get_param_str(secili_param_idx);
            } else if ((key == '+' || key == '=') && pdef.step > 0) {
                if (pdef.type == "int") set_param_str(secili_param_idx, std::to_string(std::stoi(get_param_str(secili_param_idx)) + (int)pdef.step));
                else if (pdef.type == "float") set_param_str(secili_param_idx, std::to_string(std::stod(get_param_str(secili_param_idx)) + pdef.step));
            } else if (key == '-' && pdef.step > 0) {
                if (pdef.type == "int") set_param_str(secili_param_idx, std::to_string(std::stoi(get_param_str(secili_param_idx)) - (int)pdef.step));
                else if (pdef.type == "float") set_param_str(secili_param_idx, std::to_string(std::stod(get_param_str(secili_param_idx)) - pdef.step));
            }
        }
    }

    static void mouse_callback_wrapper(int event, int x, int y, int flags, void* userdata) {
        LidarVisualizer* self = static_cast<LidarVisualizer*>(userdata);
        self->mouse_callback(event, x, y, flags);
    }

    void mouse_callback(int event, int x, int y, int flags) {
        if (event == cv::EVENT_LBUTTONDOWN) {
            if (x >= btn_x1 && x <= btn_x2 && y >= btn_y1 && y <= btn_y2) {
                if (!tcp_aktif) {
                    tcp_aktif = true;
                    ilk_hareket_gonderildi = false;
                    std::thread(&LidarVisualizer::connect_to_esp, this).detach();
                } else {
                    tcp_aktif = false;
                    connected = false;
                    if (sock >= 0) { close(sock); sock = -1; }
                }
                return;
            }
            if (x >= ayar_btn_x1 && x <= ayar_btn_x2 && y >= ayar_btn_y1 && y <= ayar_btn_y2) {
                ayar_acik = !ayar_acik;
                secili_param_idx = -1;
                edit_mode = false;
                edit_buffer = "";
                return;
            }

            if (ayar_acik && x >= lidar_w) {
                if (y >= kaydet_btn_y1 && y <= kaydet_btn_y2) { ayarlari_kaydet(); return; }
                if (y >= yukle_btn_y1 && y <= yukle_btn_y2) { ayarlari_yukle(); return; }
                for (size_t i=0; i<param_defs.size(); i++) {
                    int py = 140 + i * 22;
                    if (y >= py - 2 && y <= py + 18) {
                        if (secili_param_idx == (int)i) {
                            edit_mode = true;
                            edit_buffer = get_param_str(i);
                        } else {
                            secili_param_idx = i;
                            edit_mode = false;
                            edit_buffer = "";
                        }
                        return;
                    }
                }
            }
        }
    }

    // --- TCP ---
    void connect_to_esp() {
        while (rclcpp::ok() && tcp_aktif) {
            if (!connected) {
                sock = socket(AF_INET, SOCK_STREAM, 0);
                struct sockaddr_in serv_addr;
                serv_addr.sin_family = AF_INET;
                serv_addr.sin_port = htons(tcp_port);
                
                struct timeval tv;
                tv.tv_sec = 2; tv.tv_usec = 0;
                setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);
                setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, (const char*)&tv, sizeof tv);

                if (inet_pton(AF_INET, tcp_ip.c_str(), &serv_addr.sin_addr) <= 0) {
                    close(sock); sock=-1;
                    std::this_thread::sleep_for(3s);
                    continue;
                }
                
                if (connect(sock, (struct sockaddr *)&serv_addr, sizeof(serv_addr)) < 0) {
                    close(sock); sock=-1;
                    connected = false;
                    std::this_thread::sleep_for(3s);
                } else {
                    connected = true;
                }
            } else {
                std::this_thread::sleep_for(1s);
            }
        }
    }

    void send_tcp_command(const std::string& cmd) {
        if (connected && sock >= 0) {
            std::string payload = cmd + "\n";
            if (send(sock, payload.c_str(), payload.size(), MSG_NOSIGNAL) < 0) {
                connected = false;
            }
        }
    }

    void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(msg_mutex);
        last_msg = msg;
    }

    // --- CIZIM YARDIMCILARI ---
    int karar_pixel_y() {
        return center_y - (int)(karar_mesafe_m * scale);
    }

    void noktalari_siklastir_ve_ciz(cv::Mat& img, std::vector<cv::Point>& pts, cv::Scalar renk) {
        if (pts.size() < 2) return;
        std::vector<cv::Point> sirali;
        sirali.push_back(pts[0]);
        pts.erase(pts.begin());
        
        while (!pts.empty()) {
            auto current = sirali.back();
            auto it = std::min_element(pts.begin(), pts.end(), [&current](const cv::Point& a, const cv::Point& b){
                return std::hypot(a.x - current.x, a.y - current.y) < std::hypot(b.x - current.x, b.y - current.y);
            });
            sirali.push_back(*it);
            pts.erase(it);
        }

        for (size_t i = 0; i < sirali.size() - 1; i++) {
            auto p1 = sirali[i], p2 = sirali[i+1];
            double mesafe = std::hypot(p2.x - p1.x, p2.y - p1.y);
            double dx = std::abs(p2.x - p1.x), dy = std::abs(p2.y - p1.y);
            if (mesafe > 300) continue;
            if (mesafe > 35 && dx > dy * 1.2) continue;
            if (mesafe > 1.5) {
                int adim = (int)(mesafe / 1.5);
                for (int j = 1; j < adim; j++) {
                    double t = (double)j / adim;
                    int xn = (int)((1 - t) * p1.x + t * p2.x);
                    int yn = (int)((1 - t) * p1.y + t * p2.y);
                    cv::drawMarker(img, cv::Point(xn, yn), renk, cv::MARKER_CROSS, 3, 1);
                }
            }
        }
    }

    void draw_empty_screen() {
        cv::Mat img = cv::Mat::zeros(height, width, CV_8UC3);
        cv::rectangle(img, cv::Point(lidar_w, 0), cv::Point(width, height), cv::Scalar(20, 20, 20), -1);

        // BUTON
        cv::Scalar btn_renk;
        std::string btn_yazi, btn_yazi2;
        if (!tcp_aktif) {
            btn_renk = cv::Scalar(0, 180, 0); btn_yazi = "BASLAT"; btn_yazi2 = "TCP Baglan";
        } else if (connected) {
            btn_renk = cv::Scalar(0, 100, 200); btn_yazi = "AKTIF"; btn_yazi2 = "Durdur";
        } else {
            btn_renk = cv::Scalar(0, 100, 100); btn_yazi = "BAGLAN..."; btn_yazi2 = "Durdur";
        }

        cv::rectangle(img, cv::Point(btn_x1, btn_y1), cv::Point(btn_x2, btn_y2), btn_renk, -1);
        cv::rectangle(img, cv::Point(btn_x1, btn_y1), cv::Point(btn_x2, btn_y2), cv::Scalar(200,200,200), 1);
        cv::putText(img, btn_yazi, cv::Point(btn_x1+8, btn_y1+28), cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(255,255,255), 2);
        cv::putText(img, btn_yazi2, cv::Point(btn_x1+4, btn_y1+48), cv::FONT_HERSHEY_PLAIN, 1.0, cv::Scalar(200,200,200), 1);

        // AYARLAR BUTONU
        cv::Scalar ayar_renk = ayar_acik ? cv::Scalar(0, 120, 180) : cv::Scalar(80, 80, 80);
        cv::rectangle(img, cv::Point(ayar_btn_x1, ayar_btn_y1), cv::Point(ayar_btn_x2, ayar_btn_y2), ayar_renk, -1);
        cv::rectangle(img, cv::Point(ayar_btn_x1, ayar_btn_y1), cv::Point(ayar_btn_x2, ayar_btn_y2), cv::Scalar(200,200,200), 1);
        cv::putText(img, "* Ayarlar", cv::Point(ayar_btn_x1+4, ayar_btn_y1+22), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255,255,255), 1);

        if (ayar_acik) {
            int py = 140;
            for (size_t i = 0; i < param_defs.size(); i++) {
                std::string deger = get_param_str(i);
                cv::Scalar renk; std::string metin;
                if ((int)i == secili_param_idx) {
                    if (edit_mode) { renk = cv::Scalar(0, 165, 255); metin = param_defs[i].name + ": [" + edit_buffer + "_]"; }
                    else { renk = cv::Scalar(0, 255, 255); metin = "> " + param_defs[i].name + ": " + deger; }
                } else {
                    renk = cv::Scalar(180, 180, 180); metin = "  " + param_defs[i].name + ": " + deger;
                }
                cv::putText(img, metin, cv::Point(lidar_w+3, py + 12), cv::FONT_HERSHEY_PLAIN, 0.85, renk, 1);
                py += 22;
            }
            py += 5;
            cv::putText(img, "+/- artir/azalt", cv::Point(lidar_w+5, py), cv::FONT_HERSHEY_PLAIN, 0.8, cv::Scalar(100,100,100), 1);
            py += 14;
            cv::putText(img, "Enter=duzenle ESC=iptal", cv::Point(lidar_w+5, py), cv::FONT_HERSHEY_PLAIN, 0.8, cv::Scalar(100,100,100), 1);
            py += 20;

            kaydet_btn_y1 = py; kaydet_btn_y2 = py + 25;
            cv::rectangle(img, cv::Point(lidar_w+5, kaydet_btn_y1), cv::Point(width-5, kaydet_btn_y2), cv::Scalar(0,140,0), -1);
            cv::rectangle(img, cv::Point(lidar_w+5, kaydet_btn_y1), cv::Point(width-5, kaydet_btn_y2), cv::Scalar(200,200,200), 1);
            cv::putText(img, "KAYDET", cv::Point(lidar_w+20, kaydet_btn_y1+18), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255,255,255), 1);
            py += 32;

            yukle_btn_y1 = py; yukle_btn_y2 = py + 25;
            cv::rectangle(img, cv::Point(lidar_w+5, yukle_btn_y1), cv::Point(width-5, yukle_btn_y2), cv::Scalar(0,80,140), -1);
            cv::rectangle(img, cv::Point(lidar_w+5, yukle_btn_y1), cv::Point(width-5, yukle_btn_y2), cv::Scalar(200,200,200), 1);
            cv::putText(img, "YUKLE", cv::Point(lidar_w+22, yukle_btn_y1+18), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255,255,255), 1);
        } else {
            char buf[32]; snprintf(buf, sizeof(buf), "Karar: %.2fm", karar_mesafe_m);
            cv::putText(img, buf, cv::Point(lidar_w+5, 135), cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(0,200,255), 1);
        }

        cv::circle(img, cv::Point(center_x, center_y), 6, cv::Scalar(255, 0, 0), -1);

        sensor_msgs::msg::LaserScan::SharedPtr msg;
        {
            std::lock_guard<std::mutex> lock(msg_mutex);
            msg = last_msg;
        }

        if (!msg) {
            cv::putText(img, "VERI BEKLENIYOR...", cv::Point(30, height/2), cv::FONT_HERSHEY_PLAIN, 1.5, cv::Scalar(0,0,255), 2);
        } else {
            std::vector<double> sol_mesafeler, sag_mesafeler;
            std::vector<cv::Point> sol_px, sag_px;
            int karar_y = karar_pixel_y();

            for (size_t i = 0; i < msg->ranges.size(); i++) {
                double distance = msg->ranges[i];
                if (std::isinf(distance) || std::isnan(distance) || distance < msg->range_min || distance > msg->range_max) continue;

                double angle = msg->angle_min + i * msg->angle_increment;
                double angle_deg = angle * 180.0 / M_PI;
                int x_pixel = center_x - (int)(distance * std::sin(angle) * scale);
                int y_pixel = center_y - (int)(distance * std::cos(angle) * scale);

                if (x_pixel >= 0 && x_pixel < lidar_w && y_pixel >= 0 && y_pixel < height) {
                    if (distance < 0.45) {
                        cv::circle(img, cv::Point(x_pixel, y_pixel), 2, cv::Scalar(0,80,80), -1);
                        continue;
                    }
                    cv::drawMarker(img, cv::Point(x_pixel, y_pixel), cv::Scalar(0,100,0), cv::MARKER_CROSS, 3, 1);
                }

                bool uzaklik_ok = (distance >= 1.0 && distance <= 5.0);
                bool cizgi_otesi = (y_pixel <= karar_y);
                bool sol_sektor = (angle_deg > 40.0 && angle_deg < 140.0);
                bool sag_sektor = (angle_deg < -40.0 && angle_deg > -140.0);

                if (uzaklik_ok && cizgi_otesi && (sol_sektor || sag_sektor)) {
                    if (x_pixel >= 0 && x_pixel < lidar_w && y_pixel >= 0 && y_pixel < height) {
                        cv::drawMarker(img, cv::Point(x_pixel, y_pixel), cv::Scalar(0,0,255), cv::MARKER_CROSS, 6, 2);
                        if (sol_sektor) { sol_mesafeler.push_back(distance); sol_px.push_back(cv::Point(x_pixel, y_pixel)); }
                        else { sag_mesafeler.push_back(distance); sag_px.push_back(cv::Point(x_pixel, y_pixel)); }
                    }
                }
            }

            noktalari_siklastir_ve_ciz(img, sol_px, cv::Scalar(0,0,255));
            noktalari_siklastir_ve_ciz(img, sag_px, cv::Scalar(0,0,255));

            karar_y = karar_pixel_y();
            cv::line(img, cv::Point(0, karar_y), cv::Point(lidar_w, karar_y), cv::Scalar(0,0,255), 2);
            char buf[32]; snprintf(buf, sizeof(buf), "%.1fm", karar_mesafe_m);
            cv::putText(img, buf, cv::Point(lidar_w - 60, karar_y - 5), cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(0,0,255), 2);

            double sol_filtreli = 1.90, sag_filtreli = 1.90;
            std::string sol_text = "Sol: Yok", sag_text = "Sag: Yok";

            auto calc_median = [](std::vector<double>& v) {
                if(v.empty()) return 0.0;
                std::nth_element(v.begin(), v.begin() + v.size()/2, v.end());
                return v[v.size()/2];
            };

            if (!sol_mesafeler.empty()) {
                sol_filtreli = kalman_sol.update(calc_median(sol_mesafeler));
                char text[64]; snprintf(text, sizeof(text), "Sol: %.2fm", sol_filtreli); sol_text = text;
            }
            if (!sag_mesafeler.empty()) {
                sag_filtreli = kalman_sag.update(calc_median(sag_mesafeler));
                char text[64]; snprintf(text, sizeof(text), "Sag: %.2fm", sag_filtreli); sag_text = text;
            }

            cv::putText(img, sol_text, cv::Point(20, 30), cv::FONT_HERSHEY_PLAIN, 1.3, cv::Scalar(0,255,255), 2);
            cv::putText(img, sag_text, cv::Point(20, 55), cv::FONT_HERSHEY_PLAIN, 1.3, cv::Scalar(0,255,255), 2);
            cv::putText(img, "KIRMIZI = Sol/Sag Karar", cv::Point(20, 80), cv::FONT_HERSHEY_PLAIN, 1.0, cv::Scalar(0,80,255), 1);

            if (tcp_aktif) {
                if (!ilk_hareket_gonderildi && connected) {
                    send_tcp_command("SN600");
                    ilk_hareket_gonderildi = true;
                } else if (connected) {
                    if (!sol_mesafeler.empty()) {
                        double hata = hedef_sol_mesafe - sol_filtreli;
                        int direksiyon = 1301 + (int)(hata * kp);
                        direksiyon = std::max(1201, std::min(1401, direksiyon));
                        std::string cmd = "SN" + std::to_string(direksiyon);
                        send_tcp_command(cmd);
                        cv::putText(img, "TCP: " + cmd, cv::Point(20, 110), cv::FONT_HERSHEY_PLAIN, 1.2, cv::Scalar(255,255,0), 2);
                    } else {
                        send_tcp_command("SN1301");
                        cv::putText(img, "TCP: SN1301 (bos-duz)", cv::Point(20, 110), cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(100,100,255), 1);
                    }
                } else {
                    cv::putText(img, "Baglaniliyor...", cv::Point(20, 110), cv::FONT_HERSHEY_PLAIN, 1.2, cv::Scalar(0,100,255), 2);
                }
            } else {
                cv::putText(img, "TCP PASIF - Ayar Modu", cv::Point(20, 110), cv::FONT_HERSHEY_PLAIN, 1.1, cv::Scalar(80,80,80), 1);
            }
        }

        cv::imshow(win_name, img);
    }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LidarVisualizer>();
    node->draw_and_spin();
    rclcpp::shutdown();
    return 0;
}
