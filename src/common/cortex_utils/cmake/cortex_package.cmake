# Build conventions shared by every cortex package.
#
# This file is loaded automatically by find_package(cortex_utils), so a node package only needs:
#
#   find_package(cortex_utils REQUIRED)
#   cortex_package_defaults()
#   cortex_add_node(my_node SOURCES ... DEPENDENCIES ...)
#   cortex_finish_package(<dependencies downstream packages need>)

option(BUILD_NODE_EXECUTABLES
  "Also build one standalone executable per node (the car runs the composed cortex_pipeline)" OFF)
option(CORTEX_NATIVE_OPTIMIZATION
  "Tune the generated code for the CPU doing the build. Enable when building on the Jetson." OFF)

# Sets the language standard, build type and warning level used across the stack.
macro(cortex_package_defaults)
  if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
  endif()

  # colcon passes no build type by default, which would compile without optimization.
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
  endif()

  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Werror)
    if(CORTEX_NATIVE_OPTIMIZATION)
      if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        add_compile_options(-mcpu=native)
      else()
        add_compile_options(-march=native)
      endif()
    endif()
  endif()
endmacro()

# Builds one node as a shared library so cortex_pipeline can load it in-process.
#
#   cortex_add_node(<node_name>
#     SOURCES <file>...                  the node's .cpp files, without main.cpp
#     DEPENDENCIES <ament package>...    ROS packages the node uses
#     [LINK_LIBRARIES <target>...]       extra CMake targets that appear in public headers
#     [PRIVATE_LINK_LIBRARIES <target>...])
#
# The library is named <package>_<node_name>. With -DBUILD_NODE_EXECUTABLES=ON the node also gets
# a standalone executable built from src/<node_name>/main.cpp.
function(cortex_add_node node_name)
  cmake_parse_arguments(ARG "" "" "SOURCES;DEPENDENCIES;LINK_LIBRARIES;PRIVATE_LINK_LIBRARIES" ${ARGN})

  set(library_name ${PROJECT_NAME}_${node_name})
  add_library(${library_name} SHARED ${ARG_SOURCES})
  target_include_directories(${library_name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  ament_target_dependencies(${library_name} PUBLIC ${ARG_DEPENDENCIES})
  target_link_libraries(${library_name}
    PUBLIC cortex_utils::cortex_utils ${ARG_LINK_LIBRARIES}
    PRIVATE ${ARG_PRIVATE_LINK_LIBRARIES})

  install(TARGETS ${library_name} EXPORT ${PROJECT_NAME}Targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)

  if(BUILD_NODE_EXECUTABLES)
    add_executable(${node_name} src/${node_name}/main.cpp)
    target_link_libraries(${node_name} PRIVATE ${library_name})
    install(TARGETS ${node_name} RUNTIME DESTINATION lib/${PROJECT_NAME})
  endif()
endfunction()

# Installs headers and parameter files, exports the node libraries and closes the package.
#
#   cortex_finish_package(<ament package>...)   packages that appear in this package's headers
macro(cortex_finish_package)
  install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
    install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
  endif()

  ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
  ament_export_dependencies(cortex_utils ${ARGN})
  ament_package()
endmacro()
