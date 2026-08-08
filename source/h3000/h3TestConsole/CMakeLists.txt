cmake_minimum_required(VERSION 3.10)

project(h3TestConsole)

add_executable(h3TestConsole)
target_sources(h3TestConsole PRIVATE h3TestConsole.cpp)
target_link_libraries(h3TestConsole PUBLIC h3Lib h3000_universal)
set_property(TARGET h3TestConsole PROPERTY FOLDER "H3000")
install(TARGETS h3TestConsole DESTINATION . COMPONENT h3TestConsole)
