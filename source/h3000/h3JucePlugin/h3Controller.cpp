#include "h3Controller.h"

#include "h3PluginProcessor.h"

namespace h3JucePlugin
{
	Controller::Controller(AudioPluginAudioProcessor& _processor)
		: pluginLib::Controller(_processor, "parameterDescriptions_h3.json")
	{
		registerParams(_processor);
	}

	Controller::~Controller() = default;

	void Controller::sendParameterChange(const pluginLib::Parameter&, pluginLib::ParamValue, pluginLib::Parameter::Origin)
	{
		// No MIDI parameter path yet — UltraTap preview boots as algorithm 108.
	}

	bool Controller::parseSysexMessage(const pluginLib::SysEx&, synthLib::MidiEventSource)
	{
		return false;
	}

	void Controller::onStateLoaded()
	{
	}
}
