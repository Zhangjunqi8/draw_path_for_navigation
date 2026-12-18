cmake_minimum_required(VERSION 3.16)
project(draw_path)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(nav2_core QUIET)
find_package(nav2_costmap_2d QUIET)
find_package(nav2_util QUIET)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/StageStroke.srv"
  "srv/SaveGuide.srv"
  "srv/LoadGuide.srv"
  "srv/ActivateGuide.srv"
  "srv/ListGuides.srv"
  "srv/ClearDraft.srv"
  DEPENDENCIES geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME}
  "rosidl_typesupport_cpp")

pluginlib_export_plugin_description_file(
  rviz_common plugins/guide_tool.xml)
pluginlib_export_plugin_description_file(
  rviz_common plugins/guide_panel.xml)

set(DRAW_PATH_WITH_NAV2 OFF)
if(nav2_core_FOUND AND nav2_costmap_2d_FOUND AND nav2_util_FOUND)
  set(DRAW_PATH_WITH_NAV2 ON)
  pluginlib_export_plugin_description_file(
    nav2_core plugins/nav2_planner.xml)
else()
  message(STATUS
    "Nav2 was not found: building the drawing/RViz tools without the global planner")
endif()

add_library(draw_path_core STATIC
  src/guide_store.cpp
  src/path_geometry.cpp
)
target_include_directories(draw_path_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(draw_path_core geometry_msgs)
if(TARGET yaml-cpp::yaml-cpp)
  set(DRAW_PATH_YAML_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(DRAW_PATH_YAML_TARGET yaml-cpp)
else()
  set(DRAW_PATH_YAML_TARGET ${YAML_CPP_LIBRARIES})
  target_include_directories(draw_path_core PUBLIC ${YAML_CPP_INCLUDE_DIR})
endif()
target_link_libraries(draw_path_core ${DRAW_PATH_YAML_TARGET})

add_executable(draw_path_manager src/guide_manager.cpp)
target_include_directories(draw_path_manager PRIVATE include)
ament_target_dependencies(draw_path_manager
  rclcpp geometry_msgs nav_msgs visualization_msgs)
target_link_libraries(draw_path_manager
  draw_path_core "${cpp_typesupport_target}")

add_library(draw_path_tool SHARED
  src/rviz/hand_drawn_path_tool.cpp
)
set_target_properties(draw_path_tool PROPERTIES AUTOMOC ON)
if(WIN32)
  set_target_properties(draw_path_tool PROPERTIES
    WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
target_include_directories(draw_path_tool PRIVATE include)
ament_target_dependencies(draw_path_tool
  rclcpp rviz_common rviz_rendering geometry_msgs visualization_msgs)
target_link_libraries(draw_path_tool
  draw_path_core Qt5::Core Qt5::Widgets "${cpp_typesupport_target}")

add_library(draw_path_panel SHARED
  src/rviz/path_editor_panel.cpp
  include/draw_path/rviz/path_editor_panel.hpp
)
set_target_properties(draw_path_panel PROPERTIES AUTOMOC ON)
if(WIN32)
  set_target_properties(draw_path_panel PROPERTIES
    WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
target_include_directories(draw_path_panel PRIVATE include)
ament_target_dependencies(draw_path_panel rclcpp rviz_common)
target_link_libraries(draw_path_panel
  Qt5::Core Qt5::Widgets "${cpp_typesupport_target}")

if(DRAW_PATH_WITH_NAV2)
  add_library(draw_path_planner SHARED
    src/guided_global_planner.cpp
  )
  target_include_directories(draw_path_planner PRIVATE include)
  ament_target_dependencies(draw_path_planner
    rclcpp nav2_core nav2_costmap_2d nav2_util nav_msgs geometry_msgs
    tf2 tf2_ros tf2_geometry_msgs pluginlib)
  target_link_libraries(draw_path_planner
    draw_path_core "${cpp_typesupport_target}")
  if(WIN32)
    set_target_properties(draw_path_planner PROPERTIES
      WINDOWS_EXPORT_ALL_SYMBOLS ON)
  endif()
endif()

install(TARGETS draw_path_manager
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  draw_path_core draw_path_tool draw_path_panel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)
if(DRAW_PATH_WITH_NAV2)
  install(TARGETS draw_path_planner
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib
  )
endif()
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY
  launch rviz config
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  test/nav2_sim_integration.py
  test/manager_services_smoke.py
  DESTINATION share/${PROJECT_NAME}/test
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_geometry test/test_path_geometry.cpp)
  target_link_libraries(test_path_geometry draw_path_core)

  ament_add_gtest(test_guide_store test/test_guide_store.cpp)
  target_link_libraries(test_guide_store draw_path_core)

  ament_add_gtest(test_plugin_discovery test/test_plugin_discovery.cpp)
  target_include_directories(test_plugin_discovery PRIVATE include)
  ament_target_dependencies(test_plugin_discovery
    pluginlib rviz_common)
  if(DRAW_PATH_WITH_NAV2)
    ament_target_dependencies(test_plugin_discovery nav2_core)
    target_compile_definitions(test_plugin_discovery PRIVATE
      DRAW_PATH_WITH_NAV2=1)
  endif()
  target_link_libraries(test_plugin_discovery Qt5::Widgets)
endif()

ament_export_include_directories(include)
set(DRAW_PATH_EXPORT_DEPENDENCIES
  rclcpp rviz_common geometry_msgs nav_msgs visualization_msgs yaml-cpp)
if(DRAW_PATH_WITH_NAV2)
  list(APPEND DRAW_PATH_EXPORT_DEPENDENCIES
    nav2_core nav2_costmap_2d nav2_util)
endif()
ament_export_dependencies(${DRAW_PATH_EXPORT_DEPENDENCIES})
ament_export_libraries(draw_path_core)
ament_package()
