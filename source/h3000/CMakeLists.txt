cmake_minimum_required(VERSION 3.15)

add_subdirectory(m6809)
add_subdirectory(tms32010)
add_subdirectory(bus)
add_subdirectory(scheduler)
add_subdirectory(rom)
add_subdirectory(signals)
add_subdirectory(activation)
add_subdirectory(realtime)
add_subdirectory(universal)
add_subdirectory(h3Lib)
add_subdirectory(h3TestConsole)

if(${CMAKE_PROJECT_NAME}_BUILD_JUCEPLUGIN)
	add_subdirectory(h3JucePlugin)
	add_subdirectory(h3AuHost)
endif()

# H3000 cores/libs use C++20 features (span/string_view) from the upstream
# Eventide reverse-engineering harness; keep the rest of gearmulator on C++17.
foreach(_h3000_target IN ITEMS
		h3000_m6809 h3000_tms32010 h3000_bus h3000_scheduler h3000_rom
		h3000_signals h3000_activation h3000_realtime h3000_universal
		h3Lib h3TestConsole h3JucePlugin h3AuHost)
	if(TARGET ${_h3000_target})
		set_property(TARGET ${_h3000_target} PROPERTY CXX_STANDARD 20)
		set_property(TARGET ${_h3000_target} PROPERTY CXX_STANDARD_REQUIRED ON)
	endif()
endforeach()
