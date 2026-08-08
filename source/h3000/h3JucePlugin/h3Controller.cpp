#include "h3Controller.h"

#include "h3PluginProcessor.h"

#include "h3Lib/device.h"

#include "synthLib/plugin.h"

namespace h3JucePlugin
{
	namespace
	{
		h3Lib::Device* h3Device(pluginLib::Processor& _processor)
		{
			return dynamic_cast<h3Lib::Device*>(_processor.getPlugin().getDevice());
		}

		bool mapMaster(const std::string& _name, h3000::universal::UltraTapMaster& _master)
		{
			if (_name == "Left Mix")
			{
				_master = h3000::universal::UltraTapMaster::leftMix;
				return true;
			}
			if (_name == "Right Mix")
			{
				_master = h3000::universal::UltraTapMaster::rightMix;
				return true;
			}
			if (_name == "Length")
			{
				_master = h3000::universal::UltraTapMaster::length;
				return true;
			}
			if (_name == "Diffusor")
			{
				_master = h3000::universal::UltraTapMaster::diffusor;
				return true;
			}
			if (_name == "Width")
			{
				_master = h3000::universal::UltraTapMaster::width;
				return true;
			}
			if (_name == "Feedback")
			{
				_master = h3000::universal::UltraTapMaster::feedback;
				return true;
			}
			return false;
		}

		void pushMaster(pluginLib::Processor& _processor, const std::string& _name, pluginLib::ParamValue _value)
		{
			h3000::universal::UltraTapMaster master{};
			if (!mapMaster(_name, master))
				return;
			if (auto* device = h3Device(_processor))
			{
				// Mix is host dry/wet for every algorithm; PEL masters are Ultra-Tap only.
				if (master == h3000::universal::UltraTapMaster::leftMix ||
					master == h3000::universal::UltraTapMaster::rightMix ||
					device->getAlgorithmId() == 108U)
				{
					device->setUltraTapMaster(master, _value);
				}
			}
		}

		void selectAlgorithm(pluginLib::Controller& _controller, pluginLib::ParamValue _value)
		{
			auto* device = h3Device(_controller.getProcessor());
			if (!device)
				return;
			const auto id = static_cast<uint32_t>(_value);
			if (id != 107U && id != 108U)
				return;
			if (device->getAlgorithmId() == id && device->isRuntimeReady())
				return;
			if (!device->loadAlgorithm(id))
				return;

			static constexpr const char* kMasters[] = {
				"Left Mix", "Right Mix", "Length", "Diffusor", "Width", "Feedback"
			};
			for (const char* name : kMasters)
			{
				if (auto* p = _controller.getParameter(name, 0))
					pushMaster(_controller.getProcessor(), name, p->getUnnormalizedValue());
			}
		}
	}

	Controller::Controller(AudioPluginAudioProcessor& _processor)
		: pluginLib::Controller(_processor, "parameterDescriptions_h3.json")
	{
		registerParams(_processor);

		static constexpr const char* kMasters[] = {
			"Left Mix", "Right Mix", "Length", "Diffusor", "Width", "Feedback"
		};
		for (const char* name : kMasters)
		{
			if (auto* p = getParameter(name, 0))
				p->setUnnormalizedValue(p->getDefault(), pluginLib::Parameter::Origin::PresetChange);
		}

		if (auto* algo = getParameter("Algorithm", 0))
			algo->setUnnormalizedValue(algo->getDefault(), pluginLib::Parameter::Origin::PresetChange);
	}

	Controller::~Controller() = default;

	void Controller::sendParameterChange(const pluginLib::Parameter& _parameter, pluginLib::ParamValue _value, pluginLib::Parameter::Origin)
	{
		const auto& name = _parameter.getDescription().name;
		if (name == "Algorithm")
		{
			selectAlgorithm(*this, _value);
			return;
		}
		pushMaster(getProcessor(), name, _value);
	}

	bool Controller::parseSysexMessage(const pluginLib::SysEx&, synthLib::MidiEventSource)
	{
		return false;
	}

	void Controller::onStateLoaded()
	{
		if (auto* algo = getParameter("Algorithm", 0))
			selectAlgorithm(*this, algo->getUnnormalizedValue());
		else
		{
			static constexpr const char* kMasters[] = {
				"Left Mix", "Right Mix", "Length", "Diffusor", "Width", "Feedback"
			};
			for (const char* name : kMasters)
			{
				if (auto* p = getParameter(name, 0))
					pushMaster(getProcessor(), name, p->getUnnormalizedValue());
			}
		}
	}
}
