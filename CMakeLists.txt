cmake_minimum_required(VERSION 3.5 FATAL_ERROR)
project(ZED_Obstacle_Detection LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ZED 4 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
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
