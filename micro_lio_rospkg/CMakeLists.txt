cmake_minimum_required(VERSION 3.8)
project(micro_lio_rospkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(micro_lio_driver src/micro_lio_driver.cpp)
target_compile_features(micro_lio_driver PUBLIC cxx_std_17)
ament_target_dependencies(micro_lio_driver
  rclcpp
  sensor_msgs
  serial
  std_srvs
)

install(TARGETS micro_lio_driver
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_mcu_clock test/test_mcu_clock.cpp)
  target_compile_features(test_mcu_clock PRIVATE cxx_std_17)
  add_test(NAME test_mcu_clock COMMAND test_mcu_clock)
endif()

ament_package()
