#include "h3PluginProcessor.h"

#include "h3Controller.h"
#include "h3PluginEditorState.h"

// ReSharper disable once CppUnusedIncludeDirective
#include "BinaryData.h"
#include "jucePluginLib/processorPropertiesInit.h"

#include "h3Lib/device.h"

#include "synthLib/deviceException.h"

namespace
{
	juce::PropertiesFile::Options getOptions()
	{
		juce::PropertiesFile::Options opts;
		opts.applicationName = "GearmulatorH3000";
		opts.filenameSuffix = ".settings";
		opts.folderName = "GearmulatorH3000";
		opts.osxLibrarySubFolder = "Application Support/GearmulatorH3000";
		return opts;
	}
}

namespace h3JucePlugin
{
	AudioPluginAudioProcessor::AudioPluginAudioProcessor()
		: Processor(BusesProperties()
				.withInput("Input", juce::AudioChannelSet::stereo(), true)
				.withOutput("Output", juce::AudioChannelSet::stereo(), true)
			, getOptions(), pluginLib::initProcessorProperties())
	{
		getController();
		const auto latencyBlocks = getConfig().getIntValue("latencyBlocks", static_cast<int>(getPlugin().getLatencyBlocks()));
		Processor::setLatencyBlocks(latencyBlocks);
	}

	AudioPluginAudioProcessor::~AudioPluginAudioProcessor()
	{
		destroyEditorState();
	}

	jucePluginEditorLib::PluginEditorState* AudioPluginAudioProcessor::createEditorState()
	{
		return new PluginEditorState(*this);
	}

	synthLib::Device* AudioPluginAudioProcessor::createDevice()
	{
		synthLib::DeviceCreateParams params;
		getRemoteDeviceParams(params);

		auto* device = new h3Lib::Device(params);
		if (!device->bootFromSearchPath(108))
		{
			delete device;
			throw synthLib::DeviceException(
				synthLib::DeviceError::FirmwareMissing,
				"H3000 Upgrade ROM1-ROM5 are required. Place H3000-Upgrade_ROM1.BIN .. ROM5.BIN in the plugin roms folder.");
		}
		return device;
	}

	pluginLib::Controller* AudioPluginAudioProcessor::createController()
	{
		return new Controller(*this);
	}
}

juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
	return new h3JucePlugin::AudioPluginAudioProcessor();
}
