cmake_minimum_required(VERSION 3.10)

project(h3000_realtime)

add_library(h3000_realtime STATIC
	rom_host_transport_replay.cpp
	rom_host_transport_replay.hpp
	rom_realtime_machine.cpp
	rom_realtime_machine.hpp
)

target_link_libraries(h3000_realtime PUBLIC
	h3000_bus
	h3000_signals
	h3000_activation
	h3000_rom
	h3000_scheduler
)
target_include_directories(h3000_realtime PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_realtime PROPERTY FOLDER "H3000")
