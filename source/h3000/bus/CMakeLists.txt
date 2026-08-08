cmake_minimum_required(VERSION 3.10)

project(h3000_bus)

add_library(h3000_bus STATIC
	h3000_frequency_synth.cpp
	h3000_frequency_synth.hpp
	h3000_physical_bus.cpp
	h3000_physical_bus.hpp
)

target_link_libraries(h3000_bus PUBLIC h3000_tms32010)
target_include_directories(h3000_bus PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_bus PROPERTY FOLDER "H3000")
