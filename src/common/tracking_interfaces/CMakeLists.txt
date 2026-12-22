cmake_minimum_required(VERSION 3.16)
project(tracking_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Humble 的 rosidl_adapter 用默认 ASCII 模式读取 .idls，会把含中文的
# 构建路径拆成多行。在本包内沿用原转换器，仅按 UTF-8 重读其输出。
if(CMAKE_CURRENT_BINARY_DIR MATCHES "[^ -~]")
  function(rosidl_adapt_interfaces result arguments_file)
    _rosidl_adapt_interfaces(tuples "${arguments_file}" ${ARGN})
    file(STRINGS "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${PROJECT_NAME}.idls"
      tuples ENCODING UTF-8)
    set(${result} "${tuples}" PARENT_SCOPE)
  endfunction()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleState.msg"
  "msg/ReferencePath.msg"
  "msg/TrackingError.msg"
  "msg/ControlSequence.msg"
  "msg/ControlCommand.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
