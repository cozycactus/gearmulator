cmake_minimum_required(VERSION 3.10)

project(h3000_signals)

add_library(h3000_signals STATIC
	h3000_sample_signals.cpp
	h3000_sample_signals.hpp
)

target_link_libraries(h3000_signals PUBLIC h3000_scheduler)
target_include_directories(h3000_signals PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_signals PROPERTY FOLDER "H3000")
