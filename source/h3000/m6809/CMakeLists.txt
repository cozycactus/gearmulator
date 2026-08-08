cmake_minimum_required(VERSION 3.10)

project(h3000_m6809)

add_library(h3000_m6809 STATIC
	m6809.cpp
	m6809.h
	m6809_core.cpp
	m6809_core.hpp
	m6809_cycle_timing.cpp
	m6809_cycle_timing.hpp
)

target_include_directories(h3000_m6809 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_m6809 PROPERTY FOLDER "H3000")
