cmake_minimum_required(VERSION 3.10)

project(h3Lib)

add_library(h3Lib STATIC
	device.cpp
	device.h
	romLoader.cpp
	romLoader.h
)

target_link_libraries(h3Lib PUBLIC
	synthLib
	h3000_m6809
	h3000_tms32010
	h3000_bus
	h3000_scheduler
	h3000_rom
	h3000_signals
	h3000_activation
	h3000_realtime
	h3000_universal
)
# Expose both h3000/ (for "device.h", "rom/...") and source/ (for "h3Lib/device.h").
target_include_directories(h3Lib PUBLIC
	${CMAKE_CURRENT_SOURCE_DIR}/..
	${CMAKE_CURRENT_SOURCE_DIR}/../..
)
set_property(TARGET h3Lib PROPERTY FOLDER "H3000")
