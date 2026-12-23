cmake_minimum_required(VERSION 3.16)
project(equipment_control_core CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

add_library(ecc src/modbus.cpp src/drive.cpp src/controller.cpp)
target_include_directories(ecc PUBLIC include)

add_executable(demo sim/main.cpp)
target_link_libraries(demo ecc)

add_executable(tests tests/tests.cpp)
target_include_directories(tests PRIVATE sim)
target_link_libraries(tests ecc)

enable_testing()
add_test(NAME tests COMMAND tests)
