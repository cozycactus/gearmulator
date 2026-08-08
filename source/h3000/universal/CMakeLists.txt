cmake_minimum_required(VERSION 3.10)

project(h3000_universal)

add_library(h3000_universal STATIC
	universal_program_runtime.cpp
	universal_program_runtime.hpp
	ultratap_masters.hpp
)

target_link_libraries(h3000_universal PUBLIC
	h3000_activation
	h3000_realtime
	h3000_rom
)
target_include_directories(h3000_universal PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_universal PROPERTY FOLDER "H3000")
