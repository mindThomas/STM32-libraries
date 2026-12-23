# Unit tests for the parts that do not touch hardware. Built with the compiler of the PC:
#   cmake -S tests/host -B build-host -G Ninja && cmake --build build-host && ctest --test-dir build-host
cmake_minimum_required(VERSION 3.13)
project(stm32-libraries-host-tests CXX)
enable_testing()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(test_can test_can.cpp)
target_include_directories(test_can PRIVATE ../../Periphirals/STM32F4)
target_compile_options(test_can PRIVATE -Wall -Wextra -Werror -fno-exceptions -fno-rtti)
add_test(NAME can COMMAND test_can)
