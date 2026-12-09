cmake_minimum_required(VERSION 3.5)

project(mocap)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

set (CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)

# Select NatNet SDK directory based on target architecture.
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64" OR CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")
  set(NATNET_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/NatNetARM64/)
  set(NATNET_LIBRARY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/NatNetARM64/lib/libNatNet.so)
else()
  set(NATNET_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/NatNetAMD64/)
  set(NATNET_LIBRARY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/NatNetAMD64/lib/libNatNet.so)
endif()

include_directories(
  include
  ${CMAKE_CURRENT_BINARY_DIR}/include
  ${NATNET_SDK_DIR}/include)

add_executable(natnet_ros2_node
  src/natnet_ros2.cpp 
)

ament_target_dependencies(natnet_ros2_node rclcpp geometry_msgs)
target_link_libraries(natnet_ros2_node
  ${NATNET_LIBRARY_DIR}
)

# Qualisys: the RT SDK is plain C++ (vendor/qualisys_cpp_sdk), built from source for any architecture.
set(QUALISYS_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/qualisys_cpp_sdk)
add_library(qualisys_cpp_sdk STATIC
  ${QUALISYS_SDK_DIR}/Network.cpp
  ${QUALISYS_SDK_DIR}/RTPacket.cpp
  ${QUALISYS_SDK_DIR}/RTProtocol.cpp
  ${QUALISYS_SDK_DIR}/Settings.cpp
  ${QUALISYS_SDK_DIR}/Serializer.cpp
  ${QUALISYS_SDK_DIR}/Deserializer.cpp
  ${QUALISYS_SDK_DIR}/SettingsDeserializer.cpp
  ${QUALISYS_SDK_DIR}/SettingsSerializer.cpp
  ${QUALISYS_SDK_DIR}/External/tinyxml2/tinyxml2.cpp
)
target_include_directories(qualisys_cpp_sdk
  PUBLIC ${QUALISYS_SDK_DIR}
  PRIVATE ${QUALISYS_SDK_DIR}/External/tinyxml2
)
target_compile_options(qualisys_cpp_sdk PRIVATE -w)  # third-party code: don't flood the build log
set_target_properties(qualisys_cpp_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(qualisys_ros2_node
  src/qualisys_ros2.cpp
)

ament_target_dependencies(qualisys_ros2_node rclcpp geometry_msgs tf2)
target_link_libraries(qualisys_ros2_node qualisys_cpp_sdk)

install(DIRECTORY include/${PROJECT_NAME}
  DESTINATION include
)

install(TARGETS
natnet_ros2_node
qualisys_ros2_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
natnet_ros2_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
