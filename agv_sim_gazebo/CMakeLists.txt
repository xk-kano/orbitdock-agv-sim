cmake_minimum_required(VERSION 3.8)
project(agv_sim_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo QUIET)

if(gazebo_FOUND)
  add_library(agv_rotating_target_plugin SHARED src/rotating_target_plugin.cpp)
  target_compile_features(agv_rotating_target_plugin PUBLIC cxx_std_17)
  target_include_directories(agv_rotating_target_plugin PUBLIC ${GAZEBO_INCLUDE_DIRS})
  target_link_libraries(agv_rotating_target_plugin ${GAZEBO_LIBRARIES})
  install(TARGETS agv_rotating_target_plugin
    LIBRARY DESTINATION lib
  )
else()
  message(WARNING "gazebo not found; rotating target plugin will not be built.")
endif()

install(
  DIRECTORY worlds models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
