cmake_minimum_required(VERSION 3.10)

project(h3000_rom)

add_library(h3000_rom STATIC
	runtime_rom.cpp
	runtime_rom.hpp
	rom_algorithm_loader.cpp
	rom_algorithm_loader.hpp
	romBundle.h
)

target_link_libraries(h3000_rom PUBLIC h3000_tms32010 baseLib)
target_include_directories(h3000_rom PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_rom PROPERTY FOLDER "H3000")
set_property(TARGET h3000_rom PROPERTY CXX_STANDARD 20)
set_property(TARGET h3000_rom PROPERTY CXX_STANDARD_REQUIRED ON)
