cmake_minimum_required(VERSION 3.10)

project(h3Lib)

add_library(h3Lib STATIC
	device.cpp
	device.h
)

target_link_libraries(h3Lib PUBLIC synthLib h3000_m6809 h3000_tms32010 h3000_bus h3000_scheduler h3000_rom)
target_include_directories(h3Lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3Lib PROPERTY FOLDER "H3000")
