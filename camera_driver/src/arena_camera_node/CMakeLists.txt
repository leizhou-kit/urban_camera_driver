cmake_minimum_required(VERSION 3.15)

project(urban_camera_node)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # GENICAM_USER_ACCEPTS_ANY_COMPILER flag needed
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------------------------------------------------------
# PLATFORM DETECTION
# -----------------------------------------------------------------------------

# Detect architecture
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
  set(ARCH_NAME "arm64")
  set(ARCH_LIB_DIR "lib")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  set(ARCH_NAME "x64")
  set(ARCH_LIB_DIR "lib64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "i686|i386|x86")
  set(ARCH_NAME "x86")
  set(ARCH_LIB_DIR "lib")
else()
  message(WARNING "Unknown architecture: ${CMAKE_SYSTEM_PROCESSOR}")
  set(ARCH_NAME "${CMAKE_SYSTEM_PROCESSOR}")
  set(ARCH_LIB_DIR "lib")
endif()

# Detect operating system
if(WIN32)
  set(OS_NAME "Windows")
elseif(APPLE)
  set(OS_NAME "Darwin")
elseif(UNIX)
  set(OS_NAME "Linux")
else()
  set(OS_NAME "${CMAKE_SYSTEM_NAME}")
endif()

message(STATUS "Building for ${OS_NAME} ${ARCH_NAME}")

# -----------------------------------------------------------------------------
# CUSTOM DEPS PATHS
# -----------------------------------------------------------------------------

# arenasdk find file dir
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_CURRENT_SOURCE_DIR}/cmake/")

# -----------------------------------------------------------------------------
# ARENA SDK PATH CONFIGURATION
# -----------------------------------------------------------------------------

# Allow user to specify Arena SDK path via environment variable or CMake variable
if(NOT ARENA_SDK_ROOT)
  if(DEFINED ENV{ARENA_SDK_ROOT})
    set(ARENA_SDK_ROOT $ENV{ARENA_SDK_ROOT})
  else()
    # Try to find Arena SDK in common locations
    set(ARENA_SDK_SEARCH_PATHS
      "${CMAKE_CURRENT_SOURCE_DIR}/../ArenaSDK_${OS_NAME}_${ARCH_NAME}"
      "${CMAKE_CURRENT_SOURCE_DIR}/../../ArenaSDK_${OS_NAME}_${ARCH_NAME}"
      "/opt/ArenaSDK"
      "/usr/local/ArenaSDK"
      "$ENV{HOME}/ArenaSDK"
    )
    
    foreach(SEARCH_PATH ${ARENA_SDK_SEARCH_PATHS})
      if(EXISTS "${SEARCH_PATH}")
        set(ARENA_SDK_ROOT "${SEARCH_PATH}")
        break()
      endif()
    endforeach()
  endif()
endif()

if(ARENA_SDK_ROOT)
  message(STATUS "Arena SDK root: ${ARENA_SDK_ROOT}")
  set(ARENA_SDK_LIB_PATH "${ARENA_SDK_ROOT}/${ARCH_LIB_DIR}")
  set(ARENA_SDK_METAVISION_LIB_PATH "${ARENA_SDK_ROOT}/Metavision/lib")
else()
  message(WARNING "Arena SDK root not found. Please set ARENA_SDK_ROOT environment variable or CMake variable.")
endif()

# -----------------------------------------------------------------------------
# FIND DEPENDENCIES
# -----------------------------------------------------------------------------

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(arena_sdk REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(image_transport REQUIRED)

# -----------------------------------------------------------------------------
# EXECUTABLES
# -----------------------------------------------------------------------------

# Main camera node executable
set(target_name start)

add_executable(${target_name}
    src/main.cpp
    src/ArenaCameraNode.cpp
    src/light_arena/deviceinfo_helper.cpp
    src/rclcpp_adapter/pixelformat_translation.cpp
    src/rclcpp_adapter/quilty_of_service_translation.cpp
)

# ROS Dependencies
ament_target_dependencies(${target_name}
    rclcpp
    std_msgs
    sensor_msgs
    arena_sdk
    cv_bridge
    OpenCV
    image_transport
)

# -----------------------------------------------------------------------------
# PLATFORM-SPECIFIC LIBRARY CONFIGURATION
# -----------------------------------------------------------------------------

# Set library search paths based on platform
if(UNIX AND NOT APPLE)
  # Linux library paths
  if(ARCH_NAME STREQUAL "x64")
    set(SYSTEM_LIB_PATHS
      /usr/lib/x86_64-linux-gnu
      /lib/x86_64-linux-gnu
    )
  elseif(ARCH_NAME STREQUAL "arm64")
    set(SYSTEM_LIB_PATHS
      /usr/lib/aarch64-linux-gnu
      /lib/aarch64-linux-gnu
    )
  else()
    set(SYSTEM_LIB_PATHS
      /usr/lib
      /lib
    )
  endif()
  
  link_directories(
    ${SYSTEM_LIB_PATHS}
    /usr/local/lib
  )
  
  # Set linker flags to avoid pulling in incompatible Metavision transitive dependencies
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--as-needed -Wl,--allow-shlib-undefined")
  
elseif(APPLE)
  # macOS library paths
  link_directories(
    /usr/local/lib
    /opt/homebrew/lib
  )
  
elseif(WIN32)
  # Windows library paths
  link_directories(
    ${CMAKE_INSTALL_PREFIX}/lib
  )
endif()

# -----------------------------------------------------------------------------
# RPATH CONFIGURATION
# -----------------------------------------------------------------------------

# Build a list of runtime paths
set(RUNTIME_LIB_PATHS "")

# Add system library paths
if(UNIX AND NOT APPLE)
  if(ARCH_NAME STREQUAL "x64")
    list(APPEND RUNTIME_LIB_PATHS "/usr/lib/x86_64-linux-gnu")
  elseif(ARCH_NAME STREQUAL "arm64")
    list(APPEND RUNTIME_LIB_PATHS "/usr/lib/aarch64-linux-gnu")
  endif()
endif()

# Add Arena SDK paths if available
if(ARENA_SDK_ROOT)
  list(APPEND RUNTIME_LIB_PATHS "${ARENA_SDK_LIB_PATH}")
  if(EXISTS "${ARENA_SDK_METAVISION_LIB_PATH}")
    list(APPEND RUNTIME_LIB_PATHS "${ARENA_SDK_METAVISION_LIB_PATH}")
  endif()
endif()

# Convert list to colon-separated string for RPATH
string(REPLACE ";" ":" RUNTIME_LIB_PATHS_STR "${RUNTIME_LIB_PATHS}")

# Set RPATH to ensure runtime library resolution
if(UNIX)
  set_target_properties(${target_name} PROPERTIES
    BUILD_WITH_INSTALL_RPATH FALSE
    INSTALL_RPATH_USE_LINK_PATH TRUE
    INSTALL_RPATH "$ORIGIN/../lib:${RUNTIME_LIB_PATHS_STR}"
  )
endif()

# Install executable
install(TARGETS
  ${target_name}
    DESTINATION lib/${PROJECT_NAME}
)

# -----------------------------------------------------------------------------
# INSTALL CONFIG AND LAUNCH FILES
# -----------------------------------------------------------------------------

# Install config directory
install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install launch directory
install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# -----------------------------------------------------------------------------
# TESTING
# -----------------------------------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# -----------------------------------------------------------------------------
# PACKAGE CONFIGURATION
# -----------------------------------------------------------------------------

ament_package()
