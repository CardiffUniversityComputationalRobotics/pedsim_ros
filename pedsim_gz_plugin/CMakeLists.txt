cmake_minimum_required(VERSION 3.5)
project(pedsim_gz_plugin)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz-math7 REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pedsim_msgs REQUIRED)
find_package(pedsim_simulator REQUIRED)
find_package(gz-cmake3 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
set(GZ_PLUGIN_VER ${gz-plugin2_VERSION_MAJOR})
find_package(gz-common5 REQUIRED COMPONENTS profiler)
set(GZ_COMMON_VER ${gz-common5_VERSION_MAJOR})
find_package(gz-sim8 REQUIRED)
set(GZ_SIM_VER ${gz-sim8_VERSION_MAJOR})

# Create ActorPosesPlugin
add_library(ActorPosesPlugin
  SHARED
  src/ActorPosesPlugin.cpp
)
target_include_directories(
  ActorPosesPlugin PRIVATE include
)
ament_target_dependencies(ActorPosesPlugin
  rclcpp
  ament_index_cpp
  gz-sim${GZ_SIM_VER}
  tf2
  tf2_geometry_msgs
  pedsim_msgs
)
install(
  TARGETS ActorPosesPlugin
  DESTINATION lib/${PROJECT_NAME}
)

# Create PedsimActorSpawner
add_executable(pedsim_actor_spawner src/PedsimActorSpawner.cpp)
target_include_directories(pedsim_actor_spawner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(pedsim_actor_spawner
  rclcpp
  ament_index_cpp
  gz-transport13
  gz-sim${GZ_SIM_VER}
  gz-msgs10
  tinyxml2_vendor
  tf2
  tf2_geometry_msgs
  pedsim_msgs
)
target_link_libraries(pedsim_actor_spawner ${TINYXML2_LIBRARY})
install(TARGETS pedsim_actor_spawner
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY
    models
    worlds
    launch
    config
  DESTINATION 
    share/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")

ament_package()
