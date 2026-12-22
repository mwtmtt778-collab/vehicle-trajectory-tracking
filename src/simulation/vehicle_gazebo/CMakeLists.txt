cmake_minimum_required(VERSION 3.16)
project(vehicle_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(OpenGL REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_library(fr07-driver SHARED src/driver.cc)
target_link_libraries(fr07-driver PRIVATE ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::ignition-plugin1-register)
add_executable(server src/server.cc)
target_link_libraries(server PRIVATE ignition-gazebo6::ignition-gazebo6)
add_executable(view src/view.cpp)
target_link_libraries(view PRIVATE Qt5::Widgets OpenGL::GL OpenGL::GLU)

ament_python_install_package(${PROJECT_NAME})
install(TARGETS server view fr07-driver DESTINATION lib/${PROJECT_NAME}/internal)
ament_package()
