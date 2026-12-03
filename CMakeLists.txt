cmake_minimum_required(VERSION 3.23)
project(motor_ros)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(yaml-cpp REQUIRED)

set(sockcanpp_CONCEPT_SUPPORT OFF CACHE BOOL "" FORCE)
add_subdirectory(lib/libsockcanpp)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Command.msg"
  "msg/State.msg"
  DEPENDENCIES std_msgs
)

add_definitions(-DUSE_ROS)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(motor_core STATIC
  src/motor_base.cpp
  src/dm_motor.cpp
  src/rs_motor.cpp
  src/unitree_motor.cpp
  src/motor_control_system.cpp
)

target_include_directories(motor_core PUBLIC
  ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_SOURCE_DIR}/lib/libsockcanpp/include
)

target_link_libraries(motor_core PUBLIC
  ${cpp_typesupport_target}
  rclcpp::rclcpp
  std_msgs::std_msgs
  sockcanpp
  yaml-cpp
  pthread
  rt
)

add_executable(motor_node src/motor_node.cpp)
target_link_libraries(motor_node PRIVATE motor_core)

install(TARGETS motor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY conf/
  DESTINATION share/${PROJECT_NAME}/conf
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS scripts/setup_can.sh scripts/setup_serial.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

if(BUILD_TESTING)
  add_executable(serial_latency_test test/serial_latency_test.cpp)
  target_link_libraries(serial_latency_test PRIVATE motor_core)

  add_executable(rs485_loopback_test test/rs485_loopback_test.cpp)
  target_include_directories(rs485_loopback_test PRIVATE ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(rs485_loopback_test PRIVATE motor_core)

  install(TARGETS serial_latency_test rs485_loopback_test
    DESTINATION lib/${PROJECT_NAME}
  )

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_realtime_jitter
    test/test_realtime_jitter.cpp
    TIMEOUT 60
  )
  if(TARGET test_realtime_jitter)
    target_include_directories(test_realtime_jitter PRIVATE ${PROJECT_SOURCE_DIR}/test)
    target_link_libraries(test_realtime_jitter motor_core)
    target_compile_definitions(test_realtime_jitter PRIVATE SOURCE_CONF_DIR="${PROJECT_SOURCE_DIR}/conf")
    target_link_options(test_realtime_jitter PRIVATE
      -Wl,--wrap=malloc
      -Wl,--wrap=calloc
      -Wl,--wrap=realloc
      -Wl,--wrap=free
    )
  endif()
endif()


find_package(Doxygen QUIET)
if(DOXYGEN_FOUND)
  add_custom_target(doc
    COMMAND ${DOXYGEN_EXECUTABLE} ${PROJECT_SOURCE_DIR}/Doxyfile
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Generating Chinese Doxygen API documentation"
    VERBATIM
  )
endif()

ament_package()
