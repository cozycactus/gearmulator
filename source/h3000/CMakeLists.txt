cmake_minimum_required(VERSION 3.15)

add_subdirectory(m6809)
add_subdirectory(tms32010)
add_subdirectory(bus)
add_subdirectory(scheduler)
add_subdirectory(rom)
add_subdirectory(h3Lib)

# H3000 cores/libs use C++20 features (span/string_view) from the upstream
# Eventide reverse-engineering harness; keep the rest of gearmulator on C++17.
foreach(_h3000_target IN ITEMS h3000_m6809 h3000_tms32010 h3000_bus h3000_scheduler h3000_rom h3Lib)
	if(TARGET ${_h3000_target})
		set_property(TARGET ${_h3000_target} PROPERTY CXX_STANDARD 20)
		set_property(TARGET ${_h3000_target} PROPERTY CXX_STANDARD_REQUIRED ON)
	endif()
endforeach()
