cmake_minimum_required(VERSION 3.22.1)
project(hydra_visualizer_rviz)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(config_utilities_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(CMAKE_AUTOMOC ON)

# Qt-free logic (config messages, presets, camera framing), unit tested
add_library(${PROJECT_NAME}_model SHARED src/panel_model.cpp)
target_include_directories(
  ${PROJECT_NAME}_model PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                               "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(${PROJECT_NAME}_model PUBLIC yaml-cpp::yaml-cpp)

add_library(${PROJECT_NAME} SHARED src/dsg_view_panel.cpp
                                   include/hydra_visualizer_rviz/dsg_view_panel.h
)
target_include_directories(
  ${PROJECT_NAME} PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                         "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(${PROJECT_NAME} PUBLIC ${PROJECT_NAME}_model Qt5::Widgets)
ament_target_dependencies(
  ${PROJECT_NAME}
  PUBLIC
  ament_index_cpp
  config_utilities_msgs
  pluginlib
  rclcpp
  rviz_common
  std_msgs
)
target_link_options(${PROJECT_NAME} PRIVATE -Wl,--no-undefined)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME} test/test_panel_model.cpp)
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}_model)
  target_compile_definitions(test_${PROJECT_NAME}
                             PRIVATE PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/presets")
  # loads the installed plugin, as RViz does
  ament_add_gtest(test_panel_loading test/test_panel_loading.cpp)
  target_link_libraries(test_panel_loading Qt5::Widgets)
  ament_target_dependencies(test_panel_loading pluginlib rviz_common)
  # builds the panel offscreen; PANEL_PNG=<file> saves a picture of it
  ament_add_gtest(test_panel_render test/test_panel_render.cpp)
  target_link_libraries(test_panel_render ${PROJECT_NAME})
endif()

install(
  TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_model
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME}/)
install(DIRECTORY presets DESTINATION share/${PROJECT_NAME})
install(FILES plugin_description.xml DESTINATION share/${PROJECT_NAME})

ament_package()
