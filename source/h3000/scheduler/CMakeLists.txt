cmake_minimum_required(VERSION 3.10)

project(h3000_scheduler)

add_library(h3000_scheduler STATIC
	three_pel_scheduler.cpp
	three_pel_scheduler.hpp
)

target_link_libraries(h3000_scheduler PUBLIC h3000_tms32010)
target_include_directories(h3000_scheduler PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_scheduler PROPERTY FOLDER "H3000")
