cmake_minimum_required(VERSION 3.0.2)
project(px4_multirotor_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

## Find catkin macros and libraries
set(MULTIROTOR_CONTROLLER_CATKIN_COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  ros1_utils
  sensor_msgs
  mavros_msgs
  message_filters
  multirotor_reference_trajectory_msgs
  px4_multirotor_controller_msgs
  hover_thrust_estimator_msgs
  rigid_state_estimator_msgs
)

find_package(catkin REQUIRED COMPONENTS
  ${MULTIROTOR_CONTROLLER_CATKIN_COMPONENTS}
)
find_package(xgc2_acados REQUIRED CONFIG)
find_package(xgc2_state_machine 0.2.0 REQUIRED CONFIG COMPONENTS workers)
find_package(Xgc2Module 0.3.0 REQUIRED CONFIG)
find_package(HoverThrustEstimator 1.2.0 REQUIRED CONFIG)
# Keep the headers of the selected hover runtime ahead of catkin's installed
# headers. An overlay can otherwise link the new runtime but compile against a
# different version already present under /opt/ros/noetic/include.
set(CMAKE_NO_SYSTEM_FROM_IMPORTED ON)
get_target_property(MULTIROTOR_HOVER_RUNTIME_INCLUDE_DIRS
  HoverThrustEstimator::Runtime INTERFACE_INCLUDE_DIRECTORIES)
# Empty uses the installed xgc2_math headers (APT: >= 0.5.12). Set this to a
# math source include when that package is not installed yet. Do not hardcode
# a worktree path; callers pass -DXGC2_MATH_INCLUDE_OVERRIDE=...
set(XGC2_MATH_INCLUDE_OVERRIDE "" CACHE PATH
  "Optional xgc2_math include directory used before the found package")
if(XGC2_MATH_INCLUDE_OVERRIDE)
  if(NOT EXISTS "${XGC2_MATH_INCLUDE_OVERRIDE}/xgc2_math/control/smc_tracking_controller.hpp")
    message(FATAL_ERROR
      "XGC2_MATH_INCLUDE_OVERRIDE is missing xgc2_math/control/smc_tracking_controller.hpp")
  endif()
  find_package(xgc2_math 0.5.12 REQUIRED CONFIG)
else()
  find_package(xgc2_math 0.5.12 REQUIRED CONFIG)
endif()

## JsonCpp is supplied by the build image (libjsoncpp-dev); no vendored parser.
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

set(MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS
  ${MULTIROTOR_HOVER_RUNTIME_INCLUDE_DIRS}
  ${hover_thrust_estimator_msgs_INCLUDE_DIRS})

## Find Eigen3 (required for MpcTrajectoryState)
find_package(Eigen3 REQUIRED)

function(multirotor_append_existing_paths output_var)
  set(_paths "${${output_var}}")
  foreach(_path IN LISTS ARGN)
    if(_path)
      list(APPEND _paths "${_path}")
    endif()
  endforeach()
  if(_paths)
    list(REMOVE_DUPLICATES _paths)
  endif()
  set(${output_var} "${_paths}" PARENT_SCOPE)
endfunction()

if(COMMAND xgc2_acados_require)
  xgc2_acados_require()
endif()

set(MULTIROTOR_ACADOS_INCLUDE_DIRS ${XGC2_ACADOS_INCLUDE_DIRS})
set(MULTIROTOR_ACADOS_LIBRARIES ${XGC2_ACADOS_LIBRARIES})
set(MULTIROTOR_ACADOS_LIBRARY_DIRS ${XGC2_ACADOS_LIBRARY_DIRS})
set(MULTIROTOR_ACADOS_PYTHONPATH
  ${XGC2_ACADOS_PYTHONPATH}
  ${XGC2_ACADOS_PYTHON_PATH}
)
set(MULTIROTOR_ACADOS_SOURCE_DIR "${XGC2_ACADOS_SOURCE_DIR}")
set(MULTIROTOR_ACADOS_INSTALL_DIR "${XGC2_ACADOS_INSTALL_DIR}")
if(NOT MULTIROTOR_ACADOS_SOURCE_DIR AND EXISTS "/opt/xgc2/acados/interfaces/acados_template")
  set(MULTIROTOR_ACADOS_SOURCE_DIR "/opt/xgc2/acados")
endif()
if(NOT MULTIROTOR_ACADOS_INSTALL_DIR AND EXISTS "/opt/xgc2/acados/lib")
  set(MULTIROTOR_ACADOS_INSTALL_DIR "/opt/xgc2/acados")
endif()
set(ACADOS_SOURCE_DIR "${MULTIROTOR_ACADOS_SOURCE_DIR}")
set(ACADOS_INSTALL_DIR "${MULTIROTOR_ACADOS_INSTALL_DIR}")
if(ACADOS_SOURCE_DIR)
  multirotor_append_existing_paths(MULTIROTOR_ACADOS_INCLUDE_DIRS
    "${ACADOS_SOURCE_DIR}"
    "${ACADOS_SOURCE_DIR}/interfaces"
  )
  multirotor_append_existing_paths(MULTIROTOR_ACADOS_PYTHONPATH
    "${ACADOS_SOURCE_DIR}/interfaces/acados_template"
  )
endif()
if(ACADOS_INSTALL_DIR)
  multirotor_append_existing_paths(MULTIROTOR_ACADOS_INCLUDE_DIRS
    "${ACADOS_INSTALL_DIR}/include"
    "${ACADOS_INSTALL_DIR}/include/hpipm/include"
    "${ACADOS_INSTALL_DIR}/include/blasfeo/include"
  )
  multirotor_append_existing_paths(MULTIROTOR_ACADOS_LIBRARY_DIRS
    "${ACADOS_INSTALL_DIR}/lib"
  )
endif()
foreach(_acados_library IN LISTS MULTIROTOR_ACADOS_LIBRARIES)
  if(IS_ABSOLUTE "${_acados_library}")
    get_filename_component(_acados_library_dir "${_acados_library}" DIRECTORY)
    multirotor_append_existing_paths(MULTIROTOR_ACADOS_LIBRARY_DIRS "${_acados_library_dir}")
  endif()
endforeach()
if(MULTIROTOR_ACADOS_INCLUDE_DIRS)
  list(REMOVE_DUPLICATES MULTIROTOR_ACADOS_INCLUDE_DIRS)
endif()
if(MULTIROTOR_ACADOS_LIBRARIES)
  list(REMOVE_DUPLICATES MULTIROTOR_ACADOS_LIBRARIES)
endif()
if(MULTIROTOR_ACADOS_LIBRARY_DIRS)
  list(REMOVE_DUPLICATES MULTIROTOR_ACADOS_LIBRARY_DIRS)
endif()
if(MULTIROTOR_ACADOS_PYTHONPATH)
  list(REMOVE_DUPLICATES MULTIROTOR_ACADOS_PYTHONPATH)
endif()
string(REPLACE ";" ":" MULTIROTOR_ACADOS_LIBRARY_PATH_ENV "${MULTIROTOR_ACADOS_LIBRARY_DIRS}")
string(REPLACE ";" ":" MULTIROTOR_ACADOS_PYTHONPATH_ENV "${MULTIROTOR_ACADOS_PYTHONPATH}")

set(MULTIROTOR_UAV_NMPC_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated/nmpc/uav_nmpc")
set(MULTIROTOR_UAV_NMPC_TOOL_PATH "${CMAKE_CURRENT_SOURCE_DIR}/tools")
set(MULTIROTOR_UAV_NMPC_SOLVER_C "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/acados_solver_uav_nmpc.c")
set(MULTIROTOR_UAV_NMPC_SOLVER_H "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/acados_solver_uav_nmpc.h")
set(MULTIROTOR_UAV_NMPC_SIGNATURE_FILE "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/.xgc2-nmpc-signature")
set(MULTIROTOR_UAV_NMPC_OUTPUT_MANIFEST "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/.xgc2-nmpc-outputs")
set(MULTIROTOR_UAV_NMPC_HORIZON "1.0")
set(MULTIROTOR_UAV_NMPC_STEPS "10")
set(MULTIROTOR_UAV_NMPC_GENERATOR_INPUTS
  "${MULTIROTOR_UAV_NMPC_TOOL_PATH}/nmpc/controller.py"
  "${MULTIROTOR_UAV_NMPC_TOOL_PATH}/nmpc/dynamics.py"
  "${MULTIROTOR_UAV_NMPC_TOOL_PATH}/nmpc/export_ros_generated_code.py"
  "${MULTIROTOR_UAV_NMPC_TOOL_PATH}/nmpc/math_utils.py"
  "${MULTIROTOR_UAV_NMPC_TOOL_PATH}/nmpc/references.py"
)
set(MULTIROTOR_UAV_NMPC_PYTHON_CACHE_DIR "${CATKIN_DEVEL_PREFIX}/.cache/px4_multirotor_controller/pycache")
set(MULTIROTOR_UAV_NMPC_MPL_CACHE_DIR "${CATKIN_DEVEL_PREFIX}/.cache/px4_multirotor_controller/matplotlib")

# BEGIN NMPC codegen signature
if(NOT XGC2_ACADOS_IDENTITY_FILE)
  message(FATAL_ERROR "xgc2_acados did not export XGC2_ACADOS_IDENTITY_FILE; install the released SDK with its pinned identity")
endif()
if(NOT IS_ABSOLUTE "${XGC2_ACADOS_IDENTITY_FILE}" OR NOT EXISTS "${XGC2_ACADOS_IDENTITY_FILE}")
  message(FATAL_ERROR "XGC2_ACADOS_IDENTITY_FILE must be an existing absolute file: ${XGC2_ACADOS_IDENTITY_FILE}")
endif()
foreach(_uav_nmpc_input IN LISTS MULTIROTOR_UAV_NMPC_GENERATOR_INPUTS)
  if(NOT EXISTS "${_uav_nmpc_input}")
    message(FATAL_ERROR "missing UAV NMPC generator input: ${_uav_nmpc_input}")
  endif()
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  ${MULTIROTOR_UAV_NMPC_GENERATOR_INPUTS} "${XGC2_ACADOS_IDENTITY_FILE}")
set(_uav_nmpc_signature_text "")
foreach(_uav_nmpc_input IN LISTS MULTIROTOR_UAV_NMPC_GENERATOR_INPUTS)
  file(SHA256 "${_uav_nmpc_input}" _uav_nmpc_digest)
  set(_uav_nmpc_signature_text "${_uav_nmpc_signature_text}${_uav_nmpc_digest}")
endforeach()
file(SHA256 "${XGC2_ACADOS_IDENTITY_FILE}" _uav_nmpc_identity_digest)
set(_uav_nmpc_signature_text "${_uav_nmpc_signature_text}${_uav_nmpc_identity_digest}|${MULTIROTOR_UAV_NMPC_HORIZON}|${MULTIROTOR_UAV_NMPC_STEPS}|uav_nmpc")
string(SHA256 MULTIROTOR_UAV_NMPC_EXPECTED_SIGNATURE "${_uav_nmpc_signature_text}")

set(MULTIROTOR_UAV_NMPC_REGENERATE FALSE)
if(NOT EXISTS "${MULTIROTOR_UAV_NMPC_SOLVER_C}" OR NOT EXISTS "${MULTIROTOR_UAV_NMPC_SOLVER_H}")
  set(MULTIROTOR_UAV_NMPC_REGENERATE TRUE)
elseif(NOT EXISTS "${MULTIROTOR_UAV_NMPC_SIGNATURE_FILE}" OR NOT EXISTS "${MULTIROTOR_UAV_NMPC_OUTPUT_MANIFEST}")
  set(MULTIROTOR_UAV_NMPC_REGENERATE TRUE)
else()
  file(READ "${MULTIROTOR_UAV_NMPC_SIGNATURE_FILE}" _uav_nmpc_saved_signature)
  string(STRIP "${_uav_nmpc_saved_signature}" _uav_nmpc_saved_signature)
  if(NOT _uav_nmpc_saved_signature STREQUAL MULTIROTOR_UAV_NMPC_EXPECTED_SIGNATURE)
    set(MULTIROTOR_UAV_NMPC_REGENERATE TRUE)
  else()
    file(STRINGS "${MULTIROTOR_UAV_NMPC_OUTPUT_MANIFEST}" _uav_nmpc_outputs)
    foreach(_uav_nmpc_output IN LISTS _uav_nmpc_outputs)
      if(NOT EXISTS "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/${_uav_nmpc_output}")
        set(MULTIROTOR_UAV_NMPC_REGENERATE TRUE)
        break()
      endif()
    endforeach()
  endif()
endif()
# END NMPC codegen signature

if(MULTIROTOR_UAV_NMPC_REGENERATE)
  if(NOT XGC2_ACADOS_CODEGEN_PYTHON)
    message(FATAL_ERROR "xgc2_acados did not export XGC2_ACADOS_CODEGEN_PYTHON; install the released SDK with its code-generation interpreter")
  endif()
  if(NOT IS_ABSOLUTE "${XGC2_ACADOS_CODEGEN_PYTHON}" OR NOT EXISTS "${XGC2_ACADOS_CODEGEN_PYTHON}")
    message(FATAL_ERROR "XGC2_ACADOS_CODEGEN_PYTHON must be an existing absolute interpreter: ${XGC2_ACADOS_CODEGEN_PYTHON}")
  endif()
  file(MAKE_DIRECTORY
    "${MULTIROTOR_UAV_NMPC_PYTHON_CACHE_DIR}"
    "${MULTIROTOR_UAV_NMPC_MPL_CACHE_DIR}"
  )

  # A failed generation must leave no accepted signature/output manifest; the
  # owned generated tree is rebuilt from scratch so a retry cannot reuse stale
  # C/headers.
  file(REMOVE_RECURSE "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env
      ACADOS_SOURCE_DIR=${MULTIROTOR_ACADOS_SOURCE_DIR}
      ACADOS_ROOT=${MULTIROTOR_ACADOS_SOURCE_DIR}
      XGC2_ACADOS_SOURCE_DIR=${MULTIROTOR_ACADOS_SOURCE_DIR}
      XGC2_ACADOS_INSTALL_DIR=${MULTIROTOR_ACADOS_INSTALL_DIR}
      XGC2_ACADOS_LIBRARY_DIRS=${MULTIROTOR_ACADOS_LIBRARY_PATH_ENV}
      XGC2_ACADOS_PYTHONPATH=${MULTIROTOR_ACADOS_PYTHONPATH_ENV}
      LD_LIBRARY_PATH=${MULTIROTOR_ACADOS_LIBRARY_PATH_ENV}:$ENV{LD_LIBRARY_PATH}
      PYTHONPATH=${MULTIROTOR_UAV_NMPC_TOOL_PATH}:${MULTIROTOR_ACADOS_PYTHONPATH_ENV}:$ENV{PYTHONPATH}
      PYTHONPYCACHEPREFIX=${MULTIROTOR_UAV_NMPC_PYTHON_CACHE_DIR}
      MPLCONFIGDIR=${MULTIROTOR_UAV_NMPC_MPL_CACHE_DIR}
      MPLBACKEND=Agg
      ${XGC2_ACADOS_CODEGEN_PYTHON} -B -m nmpc.export_ros_generated_code
      --output-dir ${MULTIROTOR_UAV_NMPC_GENERATED_DIR}
      --horizon ${MULTIROTOR_UAV_NMPC_HORIZON}
      --steps ${MULTIROTOR_UAV_NMPC_STEPS}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    RESULT_VARIABLE MULTIROTOR_UAV_NMPC_EXPORT_STATUS
  )
  if(NOT MULTIROTOR_UAV_NMPC_EXPORT_STATUS EQUAL 0)
    message(FATAL_ERROR "failed to generate package-local UAV NMPC acados code")
  endif()
  if(NOT EXISTS "${MULTIROTOR_UAV_NMPC_SOLVER_C}" OR NOT EXISTS "${MULTIROTOR_UAV_NMPC_SOLVER_H}")
    message(FATAL_ERROR "UAV NMPC generation did not produce the contracted C API files")
  endif()
  file(GLOB _uav_nmpc_model_sources "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/uav_nmpc_model/*.c")
  file(GLOB _uav_nmpc_cost_sources "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/uav_nmpc_cost/*.c")
  file(GLOB _uav_nmpc_constraint_sources "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/uav_nmpc_constraints/*.c")
  if(NOT _uav_nmpc_model_sources OR NOT _uav_nmpc_cost_sources OR NOT _uav_nmpc_constraint_sources)
    message(FATAL_ERROR "UAV NMPC generation did not produce the contracted generated sources")
  endif()
  file(GLOB_RECURSE _uav_nmpc_outputs RELATIVE "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}" LIST_DIRECTORIES false "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/*")
  list(SORT _uav_nmpc_outputs)
  file(WRITE "${MULTIROTOR_UAV_NMPC_OUTPUT_MANIFEST}" "")
  foreach(_uav_nmpc_output IN LISTS _uav_nmpc_outputs)
    file(APPEND "${MULTIROTOR_UAV_NMPC_OUTPUT_MANIFEST}" "${_uav_nmpc_output}\n")
  endforeach()
  file(WRITE "${MULTIROTOR_UAV_NMPC_SIGNATURE_FILE}" "${MULTIROTOR_UAV_NMPC_EXPECTED_SIGNATURE}\n")
endif()

## System dependencies are found with CMake's conventions
# find_package(Boost REQUIRED COMPONENTS system)


## Uncomment this if the package has a setup.py. This macro ensures
## modules and global scripts declared therein get installed
## See http://ros.org/doc/api/catkin/html/user_guide/setup_dot_py.html
# catkin_python_setup()

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES px4_multirotor_controller_core px4_multirotor_controller_uav_nmpc_runtime
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs sensor_msgs mavros_msgs message_filters ros1_utils
                 multirotor_reference_trajectory_msgs px4_multirotor_controller_msgs
                 hover_thrust_estimator_msgs rigid_state_estimator_msgs
  CFG_EXTRAS px4_multirotor_controller-dependencies.cmake
)

###########
## Build ##
###########

set(MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR "${CATKIN_DEVEL_PREFIX}/include")
set(MULTIROTOR_DEVEL_LIBRARY_DIR "${CATKIN_DEVEL_PREFIX}/lib")
function(multirotor_prefer_devel_runtime target_name)
  set_target_properties(${target_name} PROPERTIES
    BUILD_RPATH "${MULTIROTOR_DEVEL_LIBRARY_DIR}"
  )
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_property(TARGET ${target_name} APPEND_STRING PROPERTY
      LINK_FLAGS " -Wl,--disable-new-dtags")
  endif()
endfunction()

## Specify additional locations of header files
include_directories(
  BEFORE
  ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
  include
  "${CATKIN_DEVEL_PREFIX}/include"
  ${MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS}
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${JSONCPP_INCLUDE_DIRS}
  ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS}
  ${MULTIROTOR_UAV_NMPC_GENERATED_DIR}
  ${MULTIROTOR_ACADOS_INCLUDE_DIRS}
  ${acados_INCLUDE_DIRS}
)
link_directories(${JSONCPP_LIBRARY_DIRS})

file(GLOB MULTIROTOR_UAV_NMPC_MODEL_SOURCES "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/uav_nmpc_model/*.c")
file(GLOB MULTIROTOR_UAV_NMPC_COST_SOURCES "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/uav_nmpc_cost/*.c")
file(GLOB MULTIROTOR_UAV_NMPC_CONSTRAINT_SOURCES "${MULTIROTOR_UAV_NMPC_GENERATED_DIR}/uav_nmpc_constraints/*.c")
set(MULTIROTOR_UAV_NMPC_GENERATED_SOURCES
  ${MULTIROTOR_UAV_NMPC_SOLVER_C}
  ${MULTIROTOR_UAV_NMPC_MODEL_SOURCES}
  ${MULTIROTOR_UAV_NMPC_COST_SOURCES}
  ${MULTIROTOR_UAV_NMPC_CONSTRAINT_SOURCES}
)

add_library(px4_multirotor_controller_uav_nmpc_generated STATIC ${MULTIROTOR_UAV_NMPC_GENERATED_SOURCES})
target_include_directories(px4_multirotor_controller_uav_nmpc_generated PUBLIC
  ${MULTIROTOR_UAV_NMPC_GENERATED_DIR}
  ${MULTIROTOR_ACADOS_INCLUDE_DIRS}
  ${acados_INCLUDE_DIRS}
)
add_dependencies(px4_multirotor_controller_uav_nmpc_generated ${catkin_EXPORTED_TARGETS})
target_link_libraries(px4_multirotor_controller_uav_nmpc_generated
  ${MULTIROTOR_ACADOS_LIBRARIES}
  m
)
set_target_properties(px4_multirotor_controller_uav_nmpc_generated PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(px4_multirotor_controller_uav_nmpc_runtime
  src/core_log.cpp
  src/nmpc/uav_nmpc_solver.cpp
  src/uav/nmpc_tracking_backend.cpp
)
# ROS-free, like the core library below: no directory-level (catkin) include
# directories and no ROS libraries.
set_target_properties(px4_multirotor_controller_uav_nmpc_runtime PROPERTIES INCLUDE_DIRECTORIES "")
get_target_property(MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS
  xgc2_state_machine::state_machine INTERFACE_INCLUDE_DIRECTORIES)
if(XGC2_MATH_INCLUDE_OVERRIDE)
  target_include_directories(px4_multirotor_controller_uav_nmpc_runtime BEFORE PRIVATE
    "${XGC2_MATH_INCLUDE_OVERRIDE}")
endif()
target_include_directories(px4_multirotor_controller_uav_nmpc_runtime BEFORE PRIVATE
  ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS}
  ${MULTIROTOR_UAV_NMPC_GENERATED_DIR}
  ${MULTIROTOR_ACADOS_INCLUDE_DIRS}
  ${acados_INCLUDE_DIRS}
)
add_dependencies(px4_multirotor_controller_uav_nmpc_runtime ${catkin_EXPORTED_TARGETS})
add_dependencies(px4_multirotor_controller_uav_nmpc_runtime px4_multirotor_controller_uav_nmpc_generated)
target_link_libraries(px4_multirotor_controller_uav_nmpc_runtime
  xgc2_state_machine::state_machine
  px4_multirotor_controller_uav_nmpc_generated
  HoverThrustEstimator::Runtime
  xgc2_math::control
  "-Wl,--no-as-needed"
  ${MULTIROTOR_ACADOS_LIBRARIES}
  "-Wl,--as-needed"
  m
)

# The module reads the owning profile (config/uav_nmpc.yaml) for the values the ROS launch file loads
# into the node's parameters, and the same validation code as the node.
find_program(XGC_CONTROLLER_PYTHON3 python3 REQUIRED)
file(MAKE_DIRECTORY "${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}")
execute_process(COMMAND "${XGC_CONTROLLER_PYTHON3}"
  "${CMAKE_CURRENT_SOURCE_DIR}/module/generate_profile.py"
  "${CMAKE_CURRENT_SOURCE_DIR}/config/uav_nmpc.yaml"
  "${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}/controller_profile.h"
  RESULT_VARIABLE XGC_CONTROLLER_PROFILE_RESULT)
if(NOT XGC_CONTROLLER_PROFILE_RESULT EQUAL 0)
  message(FATAL_ERROR "Cannot compile owning controller configuration")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS config/uav_nmpc.yaml)

## The controller core: ROS-free. It gets no directory-level (catkin) include
## directories and links no ROS library; -Wl,--no-undefined makes any ROS
## symbol it used fail the link. The node and test targets link it.
add_library(px4_multirotor_controller_core
  src/drone_controller.cpp
  src/driver/controller_config.cpp
  src/driver/sensor_statistics.cpp
  src/driver/nmpc_execution.cpp
  src/world_boundary.cpp
  src/tracking/dfbc_attitude_rate_strategy.cpp
  src/tracking/smc_acceleration_strategy.cpp
  src/tracking/px4_local_raw_strategy.cpp
  src/uav/nmpc_result_buffer.cpp
  src/uav/active_trajectory_cache.cpp
  src/uav/state_machine/debug_monitor_state.cpp
  src/uav/flight_state.cpp
  src/uav/state_machine/health_monitor_state.cpp
  src/uav/state_machine/self_check_state.cpp
  src/uav/state_machine/ready_state.cpp
  src/uav/state_machine/takeoff_init_state.cpp
  src/uav/state_machine/takeoff_offboard_request_state.cpp
  src/uav/state_machine/takeoff_arm_request_state.cpp
  src/uav/state_machine/takeoff_ascending_state.cpp
  src/uav/state_machine/hover_state.cpp
  src/uav/state_machine/landing_state.cpp
  src/uav/state_machine/custom1_state.cpp
)
set_target_properties(px4_multirotor_controller_core PROPERTIES INCLUDE_DIRECTORIES "")
set_target_properties(px4_multirotor_controller_core PROPERTIES INSTALL_RPATH "$ORIGIN;/opt/xgc2/acados/lib")
set_target_properties(px4_multirotor_controller_uav_nmpc_runtime PROPERTIES INSTALL_RPATH "$ORIGIN;/opt/xgc2/acados/lib")
multirotor_prefer_devel_runtime(px4_multirotor_controller_core)
multirotor_prefer_devel_runtime(px4_multirotor_controller_uav_nmpc_runtime)
if(XGC2_MATH_INCLUDE_OVERRIDE)
  target_include_directories(px4_multirotor_controller_core BEFORE PUBLIC
    "${XGC2_MATH_INCLUDE_OVERRIDE}")
endif()
target_include_directories(px4_multirotor_controller_core BEFORE PUBLIC
  ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  ${JSONCPP_INCLUDE_DIRS}
  ${MULTIROTOR_UAV_NMPC_GENERATED_DIR}
  ${MULTIROTOR_ACADOS_INCLUDE_DIRS}
  ${acados_INCLUDE_DIRS}
)
add_dependencies(px4_multirotor_controller_core px4_multirotor_controller_uav_nmpc_generated)
target_link_libraries(px4_multirotor_controller_core
  xgc2_state_machine::state_machine
  px4_multirotor_controller_uav_nmpc_runtime
  HoverThrustEstimator::Runtime
  xgc2_math::control
  xgc2_math::geometry
  xgc2_math::trajectory
  ${JSONCPP_LIBRARIES}
  pthread
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set_property(TARGET px4_multirotor_controller_core APPEND_STRING PROPERTY LINK_FLAGS " -Wl,--no-undefined")
endif()

## Declare a C++ executable: the ROS node (edge only) around the core.
add_executable(${PROJECT_NAME}_node
  src/main.cpp
  src/drone_ros_node.cpp
  src/ros_log_sink.cpp
  src/input/command_input_producer.cpp
  src/input/sensor_input_producer.cpp
  src/input/trajectory_input_producer.cpp
  src/output/controller_output_worker.cpp
  src/output/control_output_consumer.cpp
  src/output/debug_output_consumer.cpp
  src/output/nmpc_output_consumer.cpp
  src/output/px4_service_output_consumer.cpp
  src/output/reference_activation_output_consumer.cpp
)
multirotor_prefer_devel_runtime(${PROJECT_NAME}_node)

target_include_directories(${PROJECT_NAME}_node BEFORE PRIVATE
  ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CATKIN_DEVEL_PREFIX}/include
  ${MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS}
)

## Add dependencies
add_dependencies(${PROJECT_NAME}_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

## Specify libraries to link
target_link_libraries(${PROJECT_NAME}_node
  px4_multirotor_controller_core
  px4_multirotor_controller_uav_nmpc_runtime
  xgc2_state_machine::workers
  xgc2_math::control
  xgc2_math::geometry
  xgc2_math::trajectory
  ${catkin_LIBRARIES}
  ${JSONCPP_LIBRARIES}
  pthread
)

## The aggregation module (xgc2-module module ABI): the same ROS-free core behind typed ports. Like the
## core it gets no ROS include directory and links no ROS library; -Wl,--no-undefined makes any ROS
## symbol it used fail the link. Only the module entry point is exported
## (the SDK version script). The reference payload headers are those of the reference package
## of this repository (a build dependency in package.xml).
set(MODULE_SUPPORT_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../module_support/include)
set(MULTIROTOR_REFERENCE_INCLUDE_DIR
  ${CMAKE_CURRENT_SOURCE_DIR}/../multirotor_reference_trajectory/include)
add_library(${PROJECT_NAME}_module MODULE module/controller_module.cpp)
multirotor_prefer_devel_runtime(${PROJECT_NAME}_module)
set_target_properties(${PROJECT_NAME}_module PROPERTIES
  INCLUDE_DIRECTORIES ""
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  INSTALL_RPATH "$ORIGIN;/opt/xgc2/acados/lib"
)
target_include_directories(${PROJECT_NAME}_module BEFORE PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/module
  ${MODULE_SUPPORT_INCLUDE_DIR}
  ${MULTIROTOR_REFERENCE_INCLUDE_DIR}
)
target_compile_definitions(${PROJECT_NAME}_module PRIVATE
  PX4_MODULE_VERSION="${${PROJECT_NAME}_VERSION}")
target_link_libraries(${PROJECT_NAME}_module PRIVATE px4_multirotor_controller_core Xgc2Module::SDK)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME}_module PRIVATE -Wall -Wextra)
  set_property(TARGET ${PROJECT_NAME}_module APPEND_STRING PROPERTY LINK_FLAGS
    " -Wl,--no-undefined -Wl,--version-script=${Xgc2Module_EXPORTS_MAP}")
endif()

#############
## Install ##
#############

install(TARGETS px4_multirotor_controller_uav_nmpc_runtime px4_multirotor_controller_core ${PROJECT_NAME}_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS ${PROJECT_NAME}_module
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES ${MULTIROTOR_UAV_NMPC_SOLVER_H}
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}/nmpc
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY tools
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
  PATTERN "results" EXCLUDE
)

#############
## Testing ##
#############

## Deterministic replay of the controller core (test/replay). Off by default.
option(PX4_CONTROLLER_REPLAY_HARNESS "Build the controller-core replay harness" OFF)
if(PX4_CONTROLLER_REPLAY_HARNESS)
  get_target_property(MULTIROTOR_REPLAY_SOURCES ${PROJECT_NAME}_node SOURCES)
  list(REMOVE_ITEM MULTIROTOR_REPLAY_SOURCES src/main.cpp)
  get_target_property(MULTIROTOR_REPLAY_LIBRARIES ${PROJECT_NAME}_node LINK_LIBRARIES)
  add_executable(${PROJECT_NAME}_replay_harness test/replay/replay_harness.cpp ${MULTIROTOR_REPLAY_SOURCES})
  multirotor_prefer_devel_runtime(${PROJECT_NAME}_replay_harness)
  target_include_directories(${PROJECT_NAME}_replay_harness BEFORE PRIVATE
    ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CATKIN_DEVEL_PREFIX}/include
    ${MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS}
  )
  add_dependencies(${PROJECT_NAME}_replay_harness ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME}_replay_harness ${MULTIROTOR_REPLAY_LIBRARIES} z)

  # ActiveTrajectoryCache golden output (the recorded flight sends no reference).
  add_executable(${PROJECT_NAME}_reference_cache_golden test/replay/reference_cache_golden.cpp ${MULTIROTOR_REPLAY_SOURCES})
  multirotor_prefer_devel_runtime(${PROJECT_NAME}_reference_cache_golden)
  target_include_directories(${PROJECT_NAME}_reference_cache_golden BEFORE PRIVATE
    ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CATKIN_DEVEL_PREFIX}/include
    ${MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS}
  )
  add_dependencies(${PROJECT_NAME}_reference_cache_golden ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME}_reference_cache_golden ${MULTIROTOR_REPLAY_LIBRARIES})

  # px4_multirotor_controller::Time/Duration must equal ros::Time/Duration bit for bit.
  add_executable(${PROJECT_NAME}_time_equivalence test/replay/time_equivalence.cpp)
  target_include_directories(${PROJECT_NAME}_time_equivalence BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${catkin_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME}_time_equivalence ${catkin_LIBRARIES})
endif()

## Add gtest based cpp test target and link libraries
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  # Reuse the production node's exact sources and dependencies, without main.
  # The fixture creates DroneController only; it never consumes ROS/MAVLink outputs.
  get_target_property(MULTIROTOR_POSITION_TEST_SOURCES ${PROJECT_NAME}_node SOURCES)
  list(REMOVE_ITEM MULTIROTOR_POSITION_TEST_SOURCES src/main.cpp)
  get_target_property(MULTIROTOR_POSITION_TEST_LIBRARIES ${PROJECT_NAME}_node LINK_LIBRARIES)
  catkin_add_gtest(px4_multirotor_controller_position_distance_runtime_test
    test/position_distance_runtime_test.cpp
    test/time_step_runtime_test.cpp
    ${MULTIROTOR_POSITION_TEST_SOURCES}
  )
  if(TARGET px4_multirotor_controller_position_distance_runtime_test)
    multirotor_prefer_devel_runtime(px4_multirotor_controller_position_distance_runtime_test)
    target_include_directories(px4_multirotor_controller_position_distance_runtime_test
      BEFORE PRIVATE
      ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CATKIN_DEVEL_PREFIX}/include
      ${MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS}
    )
    add_dependencies(px4_multirotor_controller_position_distance_runtime_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(px4_multirotor_controller_position_distance_runtime_test
      ${MULTIROTOR_POSITION_TEST_LIBRARIES}
      gtest_main
    )
  endif()

  catkin_add_gtest(px4_multirotor_controller_nmpc_event_runtime_test
    test/nmpc_event_runtime_test.cpp
    src/tracking/dfbc_attitude_rate_strategy.cpp
    src/tracking/px4_local_raw_strategy.cpp
    src/uav/nmpc_result_buffer.cpp
    src/uav/active_trajectory_cache.cpp
  )
  if(TARGET px4_multirotor_controller_nmpc_event_runtime_test)
    multirotor_prefer_devel_runtime(px4_multirotor_controller_nmpc_event_runtime_test)
    if(XGC2_MATH_INCLUDE_OVERRIDE)
      target_include_directories(px4_multirotor_controller_nmpc_event_runtime_test BEFORE PRIVATE
        "${XGC2_MATH_INCLUDE_OVERRIDE}")
    endif()
    target_include_directories(px4_multirotor_controller_nmpc_event_runtime_test
      BEFORE PRIVATE
      ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CATKIN_DEVEL_PREFIX}/include
      ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS}
    )
    add_dependencies(px4_multirotor_controller_nmpc_event_runtime_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(px4_multirotor_controller_nmpc_event_runtime_test
      px4_multirotor_controller_uav_nmpc_runtime
      ${catkin_LIBRARIES}
      gtest_main
      xgc2_math::control
      xgc2_math::geometry
      xgc2_math::trajectory
    )
  endif()

  add_rostest_gtest(px4_multirotor_controller_smc_custom1_test
    test/smc_custom1.test
    test/smc_custom1_runtime_test.cpp
    src/input/trajectory_input_producer.cpp
    src/output/control_output_consumer.cpp
  )
  if(TARGET px4_multirotor_controller_smc_custom1_test)
    multirotor_prefer_devel_runtime(px4_multirotor_controller_smc_custom1_test)
    target_include_directories(px4_multirotor_controller_smc_custom1_test BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS}
      ${catkin_INCLUDE_DIRS}
    )
    target_link_libraries(px4_multirotor_controller_smc_custom1_test
      px4_multirotor_controller_core
      ${catkin_LIBRARIES}
      gtest_main
    )
    if(XGC2_MATH_INCLUDE_OVERRIDE)
      target_include_directories(px4_multirotor_controller_smc_custom1_test BEFORE PRIVATE
        "${XGC2_MATH_INCLUDE_OVERRIDE}")
    endif()
  endif()
endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(px4_sensor_statistics_test test/sensor_statistics_test.cpp)
  if(TARGET px4_sensor_statistics_test)
    multirotor_prefer_devel_runtime(px4_sensor_statistics_test)
    target_link_libraries(px4_sensor_statistics_test px4_multirotor_controller_core gtest_main)
  endif()
  catkin_add_gtest(px4_dfbc_stream_reference_test test/dfbc_stream_reference_test.cpp)
  if(TARGET px4_dfbc_stream_reference_test)
    multirotor_prefer_devel_runtime(px4_dfbc_stream_reference_test)
    target_link_libraries(px4_dfbc_stream_reference_test px4_multirotor_controller_core gtest_main)
  endif()
  catkin_add_gtest(px4_local_feedback_test test/local_feedback_test.cpp)
  if(TARGET px4_local_feedback_test)
    multirotor_prefer_devel_runtime(px4_local_feedback_test)
    target_link_libraries(px4_local_feedback_test px4_multirotor_controller_core gtest_main)
  endif()
  catkin_add_gtest(px4_internal_hover_thrust_driver_test test/internal_hover_thrust_driver_test.cpp)
  if(TARGET px4_internal_hover_thrust_driver_test)
    multirotor_prefer_devel_runtime(px4_internal_hover_thrust_driver_test)
    target_link_libraries(px4_internal_hover_thrust_driver_test px4_multirotor_controller_core gtest_main)
  endif()
  catkin_add_gtest(px4_controller_driver_test test/controller_driver_test.cpp)
  if(TARGET px4_controller_driver_test)
    multirotor_prefer_devel_runtime(px4_controller_driver_test)
    target_include_directories(px4_controller_driver_test BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
      ${MULTIROTOR_UAV_NMPC_GENERATED_DIR} ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS})
    target_link_libraries(px4_controller_driver_test px4_multirotor_controller_core gtest_main)
  endif()
  add_executable(px4_nmpc_generation_reentry_test test/nmpc_generation_reentry_test.cpp)
  multirotor_prefer_devel_runtime(px4_nmpc_generation_reentry_test)
  target_include_directories(px4_nmpc_generation_reentry_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
    ${MULTIROTOR_UAV_NMPC_GENERATED_DIR} ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS})
  target_link_libraries(px4_nmpc_generation_reentry_test px4_multirotor_controller_core)
  add_test(NAME px4_nmpc_generation_reentry_test COMMAND px4_nmpc_generation_reentry_test)
endif()

if(CATKIN_ENABLE_TESTING)
  add_executable(controller_payloads_layout_c test/payloads_layout.c)
  target_include_directories(controller_payloads_layout_c PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  set_target_properties(controller_payloads_layout_c PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED YES)
  add_test(NAME controller_payloads_layout_c COMMAND controller_payloads_layout_c)

  add_executable(controller_payloads_api_cpp test/payloads_api.cpp)
  target_include_directories(controller_payloads_api_cpp PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  set_target_properties(controller_payloads_api_cpp PROPERTIES CXX_STANDARD 11 CXX_STANDARD_REQUIRED YES)
  add_test(NAME controller_payloads_api_cpp COMMAND controller_payloads_api_cpp)

  # The module as a shared library, through an in-test host and a scripted vehicle; with the
  # reference module (a library of the other package of this repository) for the chain tests.
  catkin_add_gtest(controller_module_test test/controller_module_test.cpp)
  if(TARGET controller_module_test)
    multirotor_prefer_devel_runtime(controller_module_test)
    add_dependencies(controller_module_test ${PROJECT_NAME}_module ${catkin_EXPORTED_TARGETS})
    if(TARGET px4_multirotor_reference_module)  # catkin_make: one project for both packages
      add_dependencies(controller_module_test px4_multirotor_reference_module)
    endif()
    target_include_directories(controller_module_test BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/module ${CMAKE_CURRENT_SOURCE_DIR}/test
      ${MODULE_SUPPORT_INCLUDE_DIR} ${MULTIROTOR_REFERENCE_INCLUDE_DIR})
    target_compile_definitions(controller_module_test PRIVATE
      CONTROLLER_MODULE_PATH="$<TARGET_FILE:${PROJECT_NAME}_module>"
      REFERENCE_MODULE_DIRECTORIES="${CATKIN_DEVEL_PREFIX}/lib:${CATKIN_DEVEL_PREFIX}/../../lib")
    target_link_libraries(controller_module_test px4_multirotor_controller_core Xgc2Module::SDK dl pthread)
  endif()

  # The real ROS input producer against the module, on a private ROS master.
  add_rostest_gtest(controller_transport_parity
    test/controller_transport_parity.test
    test/controller_transport_parity.cpp
    src/input/sensor_input_producer.cpp
    src/output/px4_service_output_consumer.cpp
    src/output/controller_output_worker.cpp
    src/output/control_output_consumer.cpp
    src/output/debug_output_consumer.cpp
  )
  if(TARGET controller_transport_parity)
    multirotor_prefer_devel_runtime(controller_transport_parity)
    add_dependencies(controller_transport_parity ${PROJECT_NAME}_module ${catkin_EXPORTED_TARGETS})
    target_include_directories(controller_transport_parity BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/test
      ${MODULE_SUPPORT_INCLUDE_DIR} ${MULTIROTOR_REFERENCE_INCLUDE_DIR}
      ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR} ${MULTIROTOR_STATE_MACHINE_INCLUDE_DIRS})
    target_compile_definitions(controller_transport_parity PRIVATE
      CONTROLLER_MODULE_PATH="$<TARGET_FILE:${PROJECT_NAME}_module>")
    target_link_libraries(controller_transport_parity px4_multirotor_controller_core
                          xgc2_state_machine::workers Xgc2Module::SDK ${catkin_LIBRARIES} dl pthread)
  endif()

  get_target_property(CONTROLLER_ROS_TEST_SOURCES ${PROJECT_NAME}_node SOURCES)
  list(REMOVE_ITEM CONTROLLER_ROS_TEST_SOURCES src/main.cpp)
  add_rostest_gtest(controller_ros_scheduler_test
    test/controller_ros_scheduler.test
    test/controller_ros_scheduler_test.cpp
    ${CONTROLLER_ROS_TEST_SOURCES}
  )
  if(TARGET controller_ros_scheduler_test)
    multirotor_prefer_devel_runtime(controller_ros_scheduler_test)
    add_dependencies(controller_ros_scheduler_test ${catkin_EXPORTED_TARGETS})
    target_include_directories(controller_ros_scheduler_test BEFORE PRIVATE
      ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CATKIN_DEVEL_PREFIX}/include ${MULTIROTOR_HOVER_THRUST_INCLUDE_DIRS})
    target_link_libraries(controller_ros_scheduler_test px4_multirotor_controller_core
      px4_multirotor_controller_uav_nmpc_runtime xgc2_state_machine::workers xgc2_math::control xgc2_math::geometry
      xgc2_math::trajectory ${catkin_LIBRARIES} ${JSONCPP_LIBRARIES} pthread gtest_main)
  endif()

  # The module against the ROS node's behavior on the recorded flights and a scripted flight.
  catkin_add_gtest(controller_module_parity_test test/controller_module_parity_test.cpp)
  if(TARGET controller_module_parity_test)
    multirotor_prefer_devel_runtime(controller_module_parity_test)
    add_dependencies(controller_module_parity_test ${PROJECT_NAME}_module ${catkin_EXPORTED_TARGETS})
    target_include_directories(controller_module_parity_test BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/module ${CMAKE_CURRENT_SOURCE_DIR}/test
      ${MODULE_SUPPORT_INCLUDE_DIR} ${MULTIROTOR_REFERENCE_INCLUDE_DIR})
    target_compile_definitions(controller_module_parity_test PRIVATE
      CONTROLLER_MODULE_PATH="$<TARGET_FILE:${PROJECT_NAME}_module>"
      CONTROLLER_REPLAY_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/replay/data")
    target_link_libraries(controller_module_parity_test px4_multirotor_controller_core
                          Xgc2Module::SDK ${catkin_LIBRARIES} z dl pthread)
  endif()

  # The reference module, the controller module and a scripted vehicle in the real module host
  # (test/host/run_chain.py). It needs the host binary, which another repository builds: opt in with
  # -DXGC2_MODULE_HOST=/path/to/xgc2-module-host and run `ctest -R chain_in_module_host`.
  set(XGC2_MODULE_HOST "" CACHE FILEPATH "xgc2-module-host binary for the chain tests in the real host")
  if(XGC2_MODULE_HOST)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_library(px4_scripted_vehicle MODULE test/host/scripted_vehicle.cpp)
    set_target_properties(px4_scripted_vehicle PROPERTIES
      INCLUDE_DIRECTORIES "" CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
    target_include_directories(px4_scripted_vehicle BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include ${MODULE_SUPPORT_INCLUDE_DIR})
    target_link_libraries(px4_scripted_vehicle PRIVATE Xgc2Module::SDK)
    target_compile_features(px4_scripted_vehicle PRIVATE cxx_std_17)
    foreach(backend nmpc dfbc)
      add_test(NAME chain_in_module_host_${backend}
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/host/run_chain.py
          --host ${XGC2_MODULE_HOST}
          --controller $<TARGET_FILE:${PROJECT_NAME}_module>
          --reference-dirs "${CATKIN_DEVEL_PREFIX}/lib:${CATKIN_DEVEL_PREFIX}/../../lib"
          --vehicle $<TARGET_FILE:px4_scripted_vehicle>
          --backend ${backend})
      set_tests_properties(chain_in_module_host_${backend} PROPERTIES TIMEOUT 120)
    endforeach()
  endif()
endif()

# catkin's test helpers can add their own include paths after the earlier
# directory declarations. Apply the selected runtime last so every target
# sees that runtime's headers before the image's older installed headers,
# while keeping this package's own headers ahead of any installed prefix.
if(XGC2_MATH_INCLUDE_OVERRIDE)
  include_directories(BEFORE "${XGC2_MATH_INCLUDE_OVERRIDE}")
endif()
include_directories(BEFORE ${MULTIROTOR_HOVER_RUNTIME_INCLUDE_DIRS})
include_directories(BEFORE
  ${MULTIROTOR_PRIVATE_GENERATED_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
