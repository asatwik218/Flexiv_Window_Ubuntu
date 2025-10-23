cmake_minimum_required(VERSION 3.10)
project(FlexivTesting VERSION 1.0)

# Find flexiv_rdk INTERFACE library
set(flexiv_rdk_DIR "/home/satwik/Projects/Flexiv/software_v1.5.1/rdk_install")
find_package(flexiv_rdk REQUIRED)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Gather all source files in src/
# Explicitly list sources to control build order and clarity
set(SRC_FILES
    src/main.cpp
    src/communication.cpp
    src/robot_control.cpp
)

set(WINDOWS_PUBLISHER_FILES
    src/windows_publisher.cpp
    src/communication.cpp
)

# Main Linux executable
add_executable(FlexivTesting ${SRC_FILES})

# Windows publisher executable (cross-platform)
add_executable(WindowsPublisher ${WINDOWS_PUBLISHER_FILES})

# Add include directory (your headers)
include_directories(${CMAKE_SOURCE_DIR}/inc)

# Link libraries
target_link_libraries(${PROJECT_NAME} PRIVATE flexiv::flexiv_rdk)

# Windows-specific linking
if(WIN32)
    target_link_libraries(WindowsPublisher ws2_32)
endif() 

