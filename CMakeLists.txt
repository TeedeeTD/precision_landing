cmake_minimum_required(VERSION 3.5)
project(precision_landing)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(dib_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(aruco REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

find_library(ARUCO_LIBRARY
  NAMES aruco
  HINTS "$ENV{HOME}/.local/lib" "/usr/local/lib"
  REQUIRED
)
get_filename_component(ARUCO_LIBRARY_DIR "${ARUCO_LIBRARY}" DIRECTORY)

# ── 1. Detect Node Component & Executable ────────────────────────────
add_library(detect_node_lib SHARED src/detect_node.cpp)
target_link_libraries(detect_node_lib "${ARUCO_LIBRARY}")
set_target_properties(detect_node_lib PROPERTIES
  BUILD_RPATH "${ARUCO_LIBRARY_DIR}"
  INSTALL_RPATH "${ARUCO_LIBRARY_DIR}"
)
ament_target_dependencies(detect_node_lib
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  dib_msgs
  rclcpp_components
  aruco
  OpenCV
  tf2
  tf2_geometry_msgs
  tf2_ros
)
rclcpp_components_register_nodes(detect_node_lib "precision_landing::DetectNode")

add_executable(detect_node src/detect_node_main.cpp)
target_link_libraries(detect_node detect_node_lib)
set_target_properties(detect_node PROPERTIES
  BUILD_RPATH "${ARUCO_LIBRARY_DIR}"
  INSTALL_RPATH "${ARUCO_LIBRARY_DIR}"
)

# ── 2. RTSP Camera Bridge Component & Executable ───────────────────────
add_library(rtsp_publisher_node SHARED src/rtsp_publisher.cpp)
ament_target_dependencies(rtsp_publisher_node
  rclcpp
  sensor_msgs
  rclcpp_components
  OpenCV
)
rclcpp_components_register_nodes(rtsp_publisher_node "precision_landing::RtspPublisher")

add_executable(rtsp_publisher src/rtsp_publisher_main.cpp)
target_link_libraries(rtsp_publisher rtsp_publisher_node)

# ── 3. Control Node Component & Executable ───────────────────────────
add_library(control_node_lib SHARED src/control_node.cpp)
ament_target_dependencies(control_node_lib
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  dib_msgs
  mavros_msgs
  rclcpp_components
  tf2
  tf2_geometry_msgs
  tf2_ros
)
rclcpp_components_register_nodes(control_node_lib "precision_landing::ControlNode")

add_executable(control_node src/control_node_main.cpp)
target_link_libraries(control_node control_node_lib)

# ── 4. Image to RTSP Component & Executable ───────────────────────────
add_library(image_to_rtsp_node SHARED src/image_to_rtsp.cpp)
ament_target_dependencies(image_to_rtsp_node
  rclcpp
  sensor_msgs
  rclcpp_components
  OpenCV
)
rclcpp_components_register_nodes(image_to_rtsp_node "precision_landing::ImageToRtsp")

add_executable(image_to_rtsp src/image_to_rtsp_main.cpp)
target_link_libraries(image_to_rtsp image_to_rtsp_node)

# ── Custom Component Container (Forces OpenCV 4.8.0 linking) ─────────
add_executable(precland_container src/precland_container.cpp)
ament_target_dependencies(precland_container
  rclcpp
  rclcpp_components
  OpenCV
)

# ── 5. Install Targets ────────────────────────────────────────────────
install(
  DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
)

install(
  TARGETS 
    detect_node_lib
    rtsp_publisher_node
    control_node_lib
    image_to_rtsp_node
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS 
    detect_node
    rtsp_publisher
    control_node
    image_to_rtsp
    precland_container
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# ── 6. Install Config & Launch Files ──────────────────────────────────
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Export info
ament_export_libraries(
  detect_node_lib
  rtsp_publisher_node
  control_node_lib
  image_to_rtsp_node
)

ament_export_dependencies(
  rclcpp 
  geometry_msgs 
  sensor_msgs 
  std_msgs
  dib_msgs
  mavros_msgs
  rclcpp_components 
  aruco
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_package()
