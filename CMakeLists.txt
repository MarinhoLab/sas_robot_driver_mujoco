cmake_minimum_required(VERSION 3.22)
project(sas_robot_driver_mujoco)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sas_core REQUIRED)
find_package(sas_common REQUIRED)
find_package(sas_robot_driver REQUIRED)
# https://github.com/juanjqo/mujoco_stage (not a ROS package: install it first). If it is not
# installed in a system path, add its prefix to CMAKE_PREFIX_PATH.
find_package(mujoco_stage 2.53.1 REQUIRED)

####################################
# CPP Shared Library Block [BEGIN] #
# vvvvvvvvvvvvvvvvvvvvvvvvvvvvvvvv #
# https://ros2-tutorial.readthedocs.io/en/latest/
# The most common use case is to merge everything you need to export
# into the same shared library called ${PROJECT_NAME}.
add_library(${PROJECT_NAME} SHARED
    src/${PROJECT_NAME}.cpp
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC
    rclcpp
    sas_core
    sas_common
    Eigen3
)

target_link_libraries(${PROJECT_NAME}
    PUBLIC dqrobotics
    # Private: the simulator is hidden behind a pointer in the header. MuJoCo is found by mujoco_stage
    PRIVATE mujoco_stage::mujoco_stage mujoco::mujoco
)

target_include_directories(${PROJECT_NAME}
    PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
    rclcpp
    sas_core
    sas_common
    Eigen3
)

install(
    DIRECTORY include/
    DESTINATION include
)

install(
    TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)
# ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^ #
# CPP Shared Library Block [END] #
##################################

############################
# CPP Binary Block [BEGIN] #
# vvvvvvvvvvvvvvvvvvvvvvvv #
# https://ros2-tutorial.readthedocs.io/en/latest/
# While we cant use blocks https://cmake.org/cmake/help/latest/command/block.html#command:block
# we use set--unset
set(RCLCPP_LOCAL_BINARY_NAME sas_robot_driver_mujoco_node)

add_executable(${RCLCPP_LOCAL_BINARY_NAME}
    src/${RCLCPP_LOCAL_BINARY_NAME}.cpp
)

ament_target_dependencies(${RCLCPP_LOCAL_BINARY_NAME}
    rclcpp
    sas_common
    sas_core
    sas_robot_driver
)

target_link_libraries(${RCLCPP_LOCAL_BINARY_NAME}
    ${PROJECT_NAME}
    dqrobotics
)

install(TARGETS ${RCLCPP_LOCAL_BINARY_NAME}
    DESTINATION lib/${PROJECT_NAME})

unset(RCLCPP_LOCAL_BINARY_NAME)
# ^^^^^^^^^^^^^^^^^^^^^^ #
# CPP Binary Block [END] #
##########################

################################
# Launch/Config [BEGIN]         #
# vvvvvvvvvvvvvvvvvvvvvvvvvvvv #
install(DIRECTORY
    launch
    config
    scenes
    DESTINATION share/${PROJECT_NAME}/
)

# The robots of the scenes are those of mujoco_stage_robots, which is optional: a link to the folder of each one. They are
# searched in its folder models, given by the environment variable MUJOCO_ROBOTS_MODELS when this package is built. The
# UMIRobot is also installed with its library (from 2.1), and with mujoco_stage until 2.46. The prefix of each one is three
# or four folders above its CMake files (lib/cmake/..., or lib/<architecture>/cmake/... in a Debian package)
find_package(mujoco_stage_robots QUIET)
set(ROBOTS_PREFIXES)
foreach(package mujoco_stage_robots mujoco_stage)
  if(${package}_DIR)
    list(APPEND ROBOTS_PREFIXES ${${package}_DIR}/../../.. ${${package}_DIR}/../../../..)
  endif()
endforeach()
function(link_optional_robot robot model_folder scene)
  # First in the folder that was given: the second call does nothing if the first one finds it
  find_path(${robot}_MODEL_DIR ${robot}.xml HINTS ENV MUJOCO_ROBOTS_MODELS PATH_SUFFIXES ${model_folder} NO_DEFAULT_PATH)
  find_path(${robot}_MODEL_DIR ${robot}.xml
      HINTS ${ROBOTS_PREFIXES}
      PATH_SUFFIXES share/mujoco_stage_robots/models/${model_folder} share/mujoco_stage/models/${model_folder}
  )
  if(${robot}_MODEL_DIR)
    get_filename_component(real_dir ${${robot}_MODEL_DIR} REALPATH)
    message(STATUS "scenes/${scene}: ${robot} of ${real_dir}")
    install(CODE "file(CREATE_LINK \"${real_dir}\"
        \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/scenes/${scene}/${robot}\" SYMBOLIC)")
  else()
    message(WARNING "The model of ${robot} was not found: scenes/${scene} will not work. Set MUJOCO_ROBOTS_MODELS to the "
                    "folder models of mujoco_stage_robots, and build again with --cmake-force-configure")
  endif()
endfunction()
link_optional_robot(umirobot umirobot umirobot_laboratory)
link_optional_robot(ur3e universal_robots_ur3e ur3e_warehouse)
link_optional_robot(z1 unitree_z1 z1_laboratory)

# The example of a client in Python (ros2 run sas_robot_driver_mujoco joint_interface_example.py)
install(PROGRAMS
    scripts/joint_interface_example.py
    DESTINATION lib/${PROJECT_NAME}
)
# ^^^^^^^^^^^^^^^^^^^^^^^^^^ #
# Launch/Config [END]         #
##############################

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
