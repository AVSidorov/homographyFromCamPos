cmake_minimum_required(VERSION 3.25)
project(homologie)

set(CMAKE_CXX_STANDARD 20)

add_executable(homologie main.cpp)

find_package(Eigen3 CONFIG REQUIRED)
target_link_libraries(homologie  PRIVATE Eigen3::Eigen)

find_package(OpenCV REQUIRED)
target_link_libraries(${PROJECT_NAME} PRIVATE ${OpenCV_LIBS})
