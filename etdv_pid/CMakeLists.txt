cmake_minimum_required(VERSION 3.10)
project(etdv_pid)
#TODO: solve warnings relative to 
# ============================
#   Aggressive Optimizations
# ============================
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic
    -O3                      # Maximum optimization level
    -march=native            # Optimize for your specific CPU architecture
    -mtune=native            # Tune for your specific CPU
    -flto                    # Link-Time Optimization
    -ffast-math              # Aggressive floating-point optimizations
    -funroll-loops           # Unroll loops for better performance
    -fomit-frame-pointer     # Remove frame pointer for extra register
    -fno-signed-zeros        # Assume no signed zeros
    -fno-trapping-math       # Assume no floating-point exceptions
    -fassociative-math       # Allow reassociation of floating-point ops
    -freciprocal-math        # Allow reciprocal approximations
  )
  
  # Enable Link-Time Optimization for the linker
  set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)
  
  # Additional GCC-specific flags
  if(CMAKE_COMPILER_IS_GNUCXX)
    add_compile_options(
      -ftree-vectorize       # Enable auto-vectorization
      -fvect-cost-model=unlimited  # Aggressive vectorization
    )
  endif()
endif()

# Set C++ standard with maximum performance
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ROS2 dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pacsim REQUIRED)
find_package(Eigen3 REQUIRED)

# ============================
#        CasADi Setup
# ============================
find_package(PkgConfig REQUIRED)
pkg_check_modules(CASADI REQUIRED casadi)

message(STATUS "CasADi include dirs: ${CASADI_INCLUDE_DIRS}")
message(STATUS "CasADi library dirs: ${CASADI_LIBRARY_DIRS}")
message(STATUS "CasADi libs: ${CASADI_LIBRARIES}")

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${CASADI_INCLUDE_DIRS}
)

link_directories(
  ${CASADI_LIBRARY_DIRS}
)


# ============================
#        Node Executable
# ============================
add_executable(pid_pacsim_node
  src/PID_pacsimNode.cpp
  src/FrenetPath.cpp
  src/Utils.cpp
  src/lateral_controller.cpp          
  src/PID_lateral.cpp          
  src/PID_longitudinal.cpp          
  src/PID_steering.cpp
  src/dynamic_speed_calculator.cpp
        src/dynamic_speed_calculator.cpp
        src/FrenetPath.cpp
)
add_executable(firstLap_pid_pacsim_node
  src/PID_pacsimNode_firstLap.cpp
  src/FrenetPath.cpp
  src/Utils.cpp
  src/lateral_controller.cpp          
  src/PID_lateral.cpp          
  src/PID_longitudinal.cpp          
  src/PID_steering.cpp
  src/dynamic_speed_calculator.cpp
        src/dynamic_speed_calculator.cpp
        src/FrenetPath.cpp
)

ament_target_dependencies(pid_pacsim_node
  ament_index_cpp
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  pacsim
  visualization_msgs
)
ament_target_dependencies(firstLap_pid_pacsim_node
  ament_index_cpp
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  pacsim
  visualization_msgs
)

target_link_libraries(pid_pacsim_node
  ${CASADI_LIBRARIES}
  Eigen3::Eigen
)
target_link_libraries(firstLap_pid_pacsim_node
  ${CASADI_LIBRARIES}
  Eigen3::Eigen
)

# ============================
#          Install
# ============================
install(TARGETS
  pid_pacsim_node
  firstLap_pid_pacsim_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
