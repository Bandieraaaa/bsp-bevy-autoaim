cmake_minimum_required(VERSION 3.19)
project(rm_auto_aim_bevy)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-Wall -Werror)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenVINO REQUIRED COMPONENTS Runtime)
set(LIBXR_LOG_OUTPUT_LEVEL 3)
set(LIBXR_PRINT_INTEGER_ENABLE_64BIT ON CACHE BOOL "" FORCE)
set(LIBXR_PRINT_FLOAT_ENABLE_DOUBLE ON CACHE BOOL "" FORCE)
set(LIBXR_PRINT_ENABLE_POINTER ON CACHE BOOL "" FORCE)
add_subdirectory(libxr)
set_property(TARGET xr PROPERTY CXX_STANDARD 20)
set_property(TARGET xr PROPERTY CXX_STANDARD_REQUIRED ON)

# Include modules directly without triggering XRobot's freshness check on User/xrobot_main.hpp.
include("${CMAKE_CURRENT_SOURCE_DIR}/Modules/CMakeLists.txt")
get_property(_xr_module_deps GLOBAL PROPERTY XR_MODULE_DEPS)
if(_xr_module_deps)
    list(REMOVE_DUPLICATES _xr_module_deps)
    list(SORT _xr_module_deps)
endif()

add_executable(${PROJECT_NAME} User/main.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC xr ${_xr_module_deps})
target_include_directories(${PROJECT_NAME} PUBLIC
    $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
    ${CMAKE_CURRENT_SOURCE_DIR}/User
)
target_include_directories(${PROJECT_NAME} BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Modules/BevyBridge/override
)

add_executable(talos_ipc_test tests/talos_ipc_test.cpp)
target_link_libraries(talos_ipc_test PUBLIC xr ${_xr_module_deps})
target_include_directories(talos_ipc_test PUBLIC
    $<TARGET_PROPERTY:xr,INTERFACE_INCLUDE_DIRECTORIES>
    ${CMAKE_CURRENT_SOURCE_DIR}/Modules/BevyBridge
)

find_package(Threads REQUIRED)
add_executable(student_demo examples/student_demo.cpp)
target_include_directories(student_demo PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Modules/BevyBridge
)
target_link_libraries(student_demo PRIVATE Threads::Threads)
