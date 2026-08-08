cmake_minimum_required(VERSION 3.10)

project(h3000_tms32010)

add_library(h3000_tms32010 STATIC
	tms32010.cpp
	tms32010.h
	tms32010_core.cpp
	tms32010_core.hpp
)

target_include_directories(h3000_tms32010 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_tms32010 PROPERTY FOLDER "H3000")
