cmake_minimum_required(VERSION 3.20)
project(ps4_fan_control CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

add_executable(ps4-fan-control.elf src/main.cpp)
target_compile_options(ps4-fan-control.elf PRIVATE
  -O2 -Wall -Werror -Wno-unused-parameter -fno-exceptions
)
target_link_libraries(ps4-fan-control.elf PRIVATE
  SceNetCtl
  kernel_sys
  pthread
)
