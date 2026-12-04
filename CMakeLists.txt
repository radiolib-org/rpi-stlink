cmake_minimum_required(VERSION 3.18)
project(rpi-stlink C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Release)
endif()

add_executable(rpi-stlink
	src/main.c
	src/swd.c
	src/stlink.c
	src/tcp.c
	src/usb.c
)

target_link_libraries(rpi-stlink lgpio pthread)

target_compile_options(rpi-stlink PRIVATE -Wall -Wextra)
