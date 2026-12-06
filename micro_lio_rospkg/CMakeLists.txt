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

add_library(raw2pcd_converter STATIC
  src/raw_converter.cpp
  vendor/raw2pcd/raw2pcd.c
  vendor/raw2pcd/misc.c
  vendor/raw2pcd/vl53l9_calib_utils.c
  vendor/raw2pcd/algo/distance_calibration.c
  vendor/raw2pcd/algo/radial_to_perp.c
)
target_include_directories(raw2pcd_converter PUBLIC src vendor/raw2pcd)
target_compile_features(raw2pcd_converter PUBLIC cxx_std_17 PRIVATE c_std_11)
target_link_libraries(raw2pcd_converter PUBLIC m)

add_executable(micro_lio_driver src/micro_lio_driver.cpp)
target_compile_features(micro_lio_driver PUBLIC cxx_std_17)
target_link_libraries(micro_lio_driver raw2pcd_converter)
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

install(FILES
  vendor/raw2pcd/LICENSE.txt
  vendor/raw2pcd/LICENSE-FIRMWARE.md
  DESTINATION share/${PROJECT_NAME}/licenses
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_mcu_clock test/test_mcu_clock.cpp)
  target_compile_features(test_mcu_clock PRIVATE cxx_std_17)
  add_test(NAME test_mcu_clock COMMAND test_mcu_clock)
  add_executable(test_raw_converter test/test_raw_converter.cpp)
  target_link_libraries(test_raw_converter PRIVATE raw2pcd_converter)
  add_test(NAME test_raw_converter COMMAND test_raw_converter)
  add_executable(test_usb_protocol test/test_usb_protocol.cpp)
  target_include_directories(test_usb_protocol PRIVATE src)
  target_compile_features(test_usb_protocol PRIVATE cxx_std_17)
  add_test(NAME test_usb_protocol COMMAND test_usb_protocol)
endif()

ament_package()
