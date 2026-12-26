cmake_minimum_required(VERSION 3.16.3)
project(demo)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tm_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

include_directories(include
  ${CMAKE_CURRENT_SOURCE_DIR}
)

set(demo_dependencies rclcpp::rclcpp std_msgs::std_msgs sensor_msgs::sensor_msgs tm_msgs::tm_msgs)

add_executable(demo_send_script
  src/demo_send_script.cpp
)

target_link_libraries(demo_send_script ${demo_dependencies})

install(TARGETS
  demo_send_script
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_ask_sta
  src/demo_ask_sta.cpp
)

target_link_libraries(demo_ask_sta ${demo_dependencies})

install(TARGETS
demo_ask_sta
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_connect_tm
  src/demo_connect_tm.cpp
)

target_link_libraries(demo_connect_tm ${demo_dependencies})

install(TARGETS
  demo_connect_tm
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_set_event
  src/demo_set_event.cpp
)

target_link_libraries(demo_set_event ${demo_dependencies})

install(TARGETS
  demo_set_event
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_set_io
  src/demo_set_io.cpp
)

target_link_libraries(demo_set_io ${demo_dependencies})

install(TARGETS
  demo_set_io
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_set_positions # robot does'nt move
  src/demo_set_positions.cpp
)

target_link_libraries(demo_set_positions ${demo_dependencies})

install(TARGETS
  demo_set_positions
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_write_item
  src/demo_write_item.cpp
)

target_link_libraries(demo_write_item ${demo_dependencies})

install(TARGETS
  demo_write_item
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_ask_item
  src/demo_ask_item.cpp
)

target_link_libraries(demo_ask_item ${demo_dependencies})

install(TARGETS
  demo_ask_item
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_get_feedback
  get_status_demo_src/demo_get_feedback.cpp
)

target_link_libraries(demo_get_feedback ${demo_dependencies})

install(TARGETS
  demo_get_feedback
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_get_torque_feedback
  get_status_demo_src/demo_get_torque_feedback.cpp
)

target_link_libraries(demo_get_torque_feedback ${demo_dependencies})

install(TARGETS
  demo_get_torque_feedback
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_get_sct_response
  get_status_demo_src/demo_get_sct_response.cpp
)

target_link_libraries(demo_get_sct_response ${demo_dependencies})

install(TARGETS
  demo_get_sct_response
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_get_sta_response
  get_status_demo_src/demo_get_sta_response.cpp
)

target_link_libraries(demo_get_sta_response ${demo_dependencies})

install(TARGETS
  demo_get_sta_response
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(demo_get_svr_response
  get_status_demo_src/demo_get_svr_response.cpp
)

target_link_libraries(demo_get_svr_response ${demo_dependencies})

install(TARGETS
  demo_get_svr_response
  DESTINATION lib/${PROJECT_NAME}
)
add_executable(demo_leave_listen_node
  src/demo_leave_listen_node.cpp
)

target_link_libraries(demo_leave_listen_node ${demo_dependencies})

install(TARGETS
  demo_leave_listen_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
