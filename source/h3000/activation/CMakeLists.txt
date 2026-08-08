cmake_minimum_required(VERSION 3.10)

project(h3000_activation)

add_library(h3000_activation STATIC
	catalog_state_mapper.cpp
	catalog_state_mapper.hpp
	host_activation_resolver.cpp
	host_activation_resolver.hpp
	native_host_activation.cpp
	native_host_activation.hpp
	runtime_host_service.cpp
	runtime_host_service.hpp
	sampler_host_actions.cpp
	sampler_host_actions.hpp
)

target_link_libraries(h3000_activation PUBLIC h3000_rom h3000_m6809)
target_include_directories(h3000_activation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
set_property(TARGET h3000_activation PROPERTY FOLDER "H3000")
