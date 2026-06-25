#include <iostream> 

 #include <numeric> 

 #include <iomanip> 

 #include <chrono> 

 #include <stdlib.h> 

 #include <vector> 

 #include <algorithm> 

 // Standard includes 

 #include <stdio.h> 

 #include <string.h> 

 #include <string> 


 #include <queue> 

 #include <mutex> 

 #include <thread> 


 // ZED include 

 #include <sl/Camera.hpp> 


 // OpenCV include (for display) 

 #include <opencv2/opencv.hpp> 


 #include <functional> 

 #include <memory> 


 // TCP/IP includes 

 #include <sys/socket.h> 

 #include <arpa/inet.h> 

 #include <unistd.h> 


 using namespace sl; 

 using namespace cv; 

 using namespace std::chrono_literals; 

 using namespace std::chrono; 

 using namespace std; 


 // ─── UDP Bağlantı Ayarları (main.py ile haberleşmek için) ────────────────── 

 const char* UDP_IP   = "127.0.0.1"; 

 const int   UDP_PORT = 5005; 

 int udp_sock = -1; 

 struct sockaddr_in server_addr{}; 

 // ─────────────────────────────────────────────────────────────────────────── 


 InitParameters init_parameters; 

 int64_t start, stop; 

 int interval = 1000; 

 // Create a ZED Camera object 

 sl::Mat image; 

 cv::Mat cvImage; 


 sl::Mat depth_map_i; 

 cv::Mat cvDepthMap_i; 


 cv::Mat cvDepthMap; 


 sl::Mat depth_map; 

 cv::Mat obstacleMap; 

 std::string pointNumber; 

 cv::Scalar pointColor; 


 int ort_depth = 10; 

 int pointCounter = 0; 


 const int ynoktasi = 50; 


 std::string distanceText; 

 float averageDistance; 

 float totalDistance; 


 const int roi_weight = 1280; 

 const int roi_height = 150; 

 const int roi_x = 0; 

 const int roi_y = 500; 

 char key = ' '; 

 int kirmizisayac; 

 bool isConnected = false; 

 string engel_gonder; 


 std::string mesaj; 

 int engelbilgisi_int; 


 string engelbilgisi; 

 string yakinlik; 


 sl::Camera zed; 

 sl::ERROR_CODE returned_state; 


 bool isOpen = false; 


 cv::Scalar yellow = cv::Scalar(0, 255, 255); 

 cv::Scalar green  = cv::Scalar(0, 255, 0); 

 cv::Scalar red    = cv::Scalar(0, 0, 255); 


 std::vector<Scalar> colors = {red}; 


 cv::Scalar target  = red; 

 cv::Scalar target2 = yellow; 

 int serialengel = 14913510; 

 int serial2     = 10029681; 


 // ─── UDP Bağlantısı Kur ve Veri Gönder ───────────────────────────────────── 

 void udp_connect() 

 { 

     udp_sock = socket(AF_INET, SOCK_DGRAM, 0); 

     if (udp_sock < 0) 

     { 

         std::cerr << "[UDP] Socket oluşturulamadı!" << std::endl; 

         return; 

     } 


     server_addr.sin_family = AF_INET; 

     server_addr.sin_port = htons(UDP_PORT); 

     inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr); 



     std::cout << "[UDP] main.py haberleşmesi için ayarlandı: " 

<< UDP_IP << ":" << UDP_PORT << std::endl; 

     isConnected = true; 

 } 


 void udp_send(const std::string& mesaj) 

 { 

     if (udp_sock < 0) 

     { 

         udp_connect(); 

         if (udp_sock < 0) return; 

     } 


     std::string payload = mesaj; 


     ssize_t sent = sendto(udp_sock, payload.c_str(), payload.size(), 0,

 (struct sockaddr*)&server_addr, sizeof(server_addr)); 

     if (sent < 0) 

     { 

         std::cerr << "[UDP] Gönderme hatası." << std::endl; 

     } 

 } 

 // ────────────────────────────────────────────────────────────────────────── 


 void opencamera() 

 { 

     init_parameters.camera_resolution = RESOLUTION::HD720; 

     init_parameters.depth_mode        = DEPTH_MODE::NEURAL; 

     init_parameters.camera_fps        = 30; 

     init_parameters.input.setFromSerialNumber(serialengel); 


     auto returned_state = zed.open(init_parameters); 

     if (returned_state != ERROR_CODE::SUCCESS) 

     { 


         std::cout << "Camera Open: " << 

sl::toString(returned_state) << ". Exit program." << 

std::endl; 

         exit(1); 

     } 

 } 


 void camsettings() 

 { 

     zed.retrieveImage(image,      VIEW::LEFT); 

     zed.retrieveImage(depth_map_i, VIEW::DEPTH); 

     zed.retrieveMeasure(depth_map,  MEASURE::DEPTH); 



     cvImage      = cv::Mat(image.getHeight(),      image.getWidth(),   

   CV_8UC4,  image.getPtr<sl::uchar1>(sl::MEM::CPU)); 


     cvDepthMap_i = cv::Mat(depth_map_i.getHeight(), 

depth_map_i.getWidth(), CV_8UC4, 

depth_map_i.getPtr<sl::uchar1>(sl::MEM::CPU)); 


     cv::cvtColor(cvDepthMap_i, cvDepthMap_i, cv::COLOR_BGRA2GRAY); 

     cv::cvtColor(cvDepthMap_i, cvDepthMap_i, cv::COLOR_GRAY2BGR); 



     cvDepthMap = cv::Mat(depth_map.getHeight(), depth_map.getWidth(), 

CV_32FC1, depth_map.getPtr<sl::uchar1>(sl::MEM::CPU)); 


     cv::Rect roi(roi_x, roi_y, roi_weight, roi_height); 

     obstacleMap = cvDepthMap_i(roi); 

 } 


 void goruntuler() 

 { 

     cv::imshow("Image",      cvImage); 

     cv::imshow("Depth Map i", cvDepthMap_i); 

 } 


 void points() 
{ 
    pointCounter = 0; 
    colors.clear(); 

    for (int i = 400; i < obstacleMap.cols - 400; i += 40) 
    { 
        std::vector<float> distances; 
        cv::Point point(i, ynoktasi); 
        distances.clear(); 

        for (int j = 0; j < ort_depth; j++) 
        { 
            float distance = cvDepthMap.at<float>(500, i) / 1000.0f; 
            distances.push_back(distance); 
        } 

        totalDistance   = std::accumulate(distances.begin(), distances.end(), 0.0); 
        averageDistance = totalDistance / distances.size(); 
        std::stringstream stream; 
        stream << std::fixed << std::setprecision(2) << averageDistance; 
        distanceText = stream.str(); 

        // DEĞİŞİKLİK BURADA: 4.0'dan küçük ve 1.0'dan büyükse SARI (yavaşla), 1.0'dan küçükse KIRMIZI (dur)
        pointColor = (4.0 > averageDistance) 
                          ? ((1.0 < averageDistance) ? cv::Scalar(0, 255, 255) : cv::Scalar(0, 0, 255)) 
                          : cv::Scalar(0, 255, 0); 

        cv::circle(obstacleMap, point, 5, pointColor, -1); 
        colors.push_back(pointColor); 

        pointNumber = std::to_string(pointCounter); 

        cv::putText(obstacleMap, pointNumber,   cv::Point(i, ynoktasi + 20), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 255), 1); 
        cv::putText(obstacleMap, distanceText,  cv::Point(i, ynoktasi - 20), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 0), 1); 
        pointCounter++; 

        goruntuler(); 
    } 
}

void gonder() 
{ 
    int cnt = count(colors.begin(), colors.end(), target); 
    if (cnt > 0) 
    { 
        engelbilgisi = "SN500"; // 1 metrenin altı (Kırmızı): Engel var, DUR!
    } 
    else 
    { 
        int cnt2 = count(colors.begin(), colors.end(), target2); 
        if (cnt2 > 0) 
            engelbilgisi = "SN600"; // 1.0 - 4.0 metre arası (Sarı): YAVAŞLA
        else 
            engelbilgisi = "SN600"; // 4.0 metrenin üzeri (Yeşil): Engel yok, İLERİ
    } 

    static std::string last_sent = ""; 
    static auto last_time = std::chrono::steady_clock::now(); 
    auto now = std::chrono::steady_clock::now(); 
    float elapsed = std::chrono::duration<float>(now - last_time).count(); 

    if (engelbilgisi != last_sent || elapsed > 1.0f) { 
        udp_send(engelbilgisi); 
        std::this_thread::sleep_for(std::chrono::milliseconds(20)); 
        last_sent = engelbilgisi; 
        last_time = now; 
    } 
}
 void client() 

 { 

     // İlk bağlantıyı kur 

     udp_connect(); 


     while (true) 

     { 

         returned_state = zed.grab(); 


         if (returned_state == ERROR_CODE::SUCCESS) 

         { 

             camsettings(); 

             points(); 

             gonder(); 

             cout << "Durum: " << engelbilgisi << endl; 


             char k = waitKey(1); 

             if (k == 27 || k == 113) // ESC veya 'q' 

             { 

                 destroyAllWindows(); 

                 if (udp_sock >= 0) close(udp_sock); 

                 exit(0); 

             } 

         } 

     } 

 } 


 int main(int argc, char *argv[]) 

 { 

     while (1) 

     { 

         opencamera(); 

         returned_state = zed.grab(); 

         client(); 

     } 

     zed.close(); 

     return 0; 

 } 