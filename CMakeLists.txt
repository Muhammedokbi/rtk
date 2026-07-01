cmake_minimum_required(VERSION 3.5 FATAL_ERROR)
project(otonom_arac LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ZED 4 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# ── engel_projesi: ZED kamera + engel tespiti ────────────────────────────────
add_executable(engel_projesi engel.cpp)
target_include_directories(engel_projesi PRIVATE
    ${ZED_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    /usr/local/cuda/include
)
target_link_libraries(engel_projesi PRIVATE
    ${ZED_LIBRARIES}
    ${OpenCV_LIBS}
    /usr/local/cuda/lib64/libcudart.so
    Threads::Threads
)

# ── engeldenKC: kaçış manevrası (main.py subprocess ile çağırır) ─────────────
add_executable(engeldenKC engeldenKC.cpp)
target_link_libraries(engeldenKC PRIVATE
    Threads::Threads
)

# ── lidar_gorsel: ROS2 C++ Node (Lidar Görselleştirme) ─────────────
add_executable(lidar_gorsel lidar_gorsel.cpp)
target_include_directories(lidar_gorsel PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(lidar_gorsel rclcpp sensor_msgs)
target_link_libraries(lidar_gorsel
    ${OpenCV_LIBS}
    Threads::Threads
)