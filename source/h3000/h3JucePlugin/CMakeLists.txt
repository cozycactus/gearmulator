cmake_minimum_required(VERSION 3.15)

project(h3JucePlugin VERSION ${CMAKE_PROJECT_VERSION})

set(SOURCES
	h3Controller.cpp h3Controller.h
	h3Editor.cpp h3Editor.h
	h3PluginEditorState.cpp h3PluginEditorState.h
	h3PluginProcessor.cpp h3PluginProcessor.h
	parameterDescriptions_h3.json

	skins/h3Minimal/h3Minimal.rml
	skins/h3Minimal/h3Minimal.rcss
)

set(ASSETS
	"parameterDescriptions_h3.json"
)

addSkin("H3000" "h3Minimal" "skins/h3Minimal" "h3Minimal.rml")

buildSkinHeader()

juce_add_binary_data(h3JucePlugin_BinaryData SOURCES ${ASSETS} ${ASSETS_SKINS})

# FX plugin (stereo in/out). Unique 4CC Th3k.
createJucePlugin(h3JucePlugin "H3000" FALSE "Th3k" h3JucePlugin_BinaryData h3Lib)

set_property(TARGET h3JucePlugin PROPERTY CXX_STANDARD 20)
set_property(TARGET h3JucePlugin PROPERTY CXX_STANDARD_REQUIRED ON)
if(TARGET h3JucePlugin_AU)
	set_property(TARGET h3JucePlugin_AU PROPERTY CXX_STANDARD 20)
	set_property(TARGET h3JucePlugin_AU PROPERTY CXX_STANDARD_REQUIRED ON)
endif()
