cmake_minimum_required(VERSION 3.15)

project(h3AuHost VERSION ${CMAKE_PROJECT_VERSION})

juce_add_gui_app(h3AuHost
	COMPANY_NAME "Gearmulator"
	PRODUCT_NAME "h3AuHost"
	BUNDLE_ID "com.gearmulator.h3auhost"
	NEEDS_WEB_BROWSER FALSE
	NEEDS_CURL FALSE
	MICROPHONE_PERMISSION_ENABLED TRUE
	MICROPHONE_PERMISSION_TEXT "h3AuHost needs microphone access to process live input through H3000."
)

juce_generate_juce_header(h3AuHost)

target_sources(h3AuHost PRIVATE h3AuHost.cpp)
target_link_libraries(h3AuHost PRIVATE
	juce::juce_audio_utils
	juce::juce_audio_formats
	juce::juce_audio_processors
	juce::juce_gui_extra
)

target_compile_definitions(h3AuHost PRIVATE
	JUCE_PLUGINHOST_AU=1
	JUCE_PLUGINHOST_VST=0
	JUCE_PLUGINHOST_VST3=0
	JUCE_PLUGINHOST_CLAP=0
	JUCE_PLUGINHOST_LV2=0
	JUCE_USE_CURL=0
	JUCE_WEB_BROWSER=0
	JUCE_APPLICATION_NAME_STRING="$<TARGET_PROPERTY:h3AuHost,JUCE_PRODUCT_NAME>"
	JUCE_APPLICATION_VERSION_STRING="$<TARGET_PROPERTY:h3AuHost,JUCE_VERSION>"
)

set_property(TARGET h3AuHost PROPERTY CXX_STANDARD 20)
set_property(TARGET h3AuHost PROPERTY CXX_STANDARD_REQUIRED ON)
set_property(TARGET h3AuHost PROPERTY FOLDER "H3000")

install(TARGETS h3AuHost DESTINATION . COMPONENT h3AuHost)
