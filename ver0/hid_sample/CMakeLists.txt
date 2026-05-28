cmake_minimum_required(VERSION 3.8)
project(hid_sample)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)




find_package(PkgConfig REQUIRED)
find_package(rclcpp REQUIRED)
pkg_check_modules(HIDAPI REQUIRED hidapi-libusb) # または hidapi-hidraw
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)
add_executable(rawhid_receiver_node src/latency_test.cpp)
ament_target_dependencies(rawhid_receiver_node rclcpp)
target_include_directories(rawhid_receiver_node PRIVATE ${HIDAPI_INCLUDE_DIRS} ${LIBUSB_INCLUDE_DIRS})
target_link_libraries(rawhid_receiver_node ${HIDAPI_LIBRARIES} ${rclcpp_LIBRARIES} ${LIBUSB_LIBRARIES})

install(TARGETS rawhid_receiver_node
  DESTINATION lib/${PROJECT_NAME})



if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
