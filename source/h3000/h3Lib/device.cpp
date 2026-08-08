#include "device.h"

#include "romLoader.h"
#include "rom/romBundle.h"

#include <algorithm>
#include <cmath>

namespace h3Lib
{
	namespace
	{
		int16_t signed16(uint16_t _value)
		{
			return static_cast<int16_t>(_value);
		}
	}

	Device::Device(const synthLib::DeviceCreateParams& _params)
		: synthLib::Device(_params)
	{
		// Plugin path boots from RomLoader search paths. Console / tests may call
		// loadUpgradeRomSet + loadAlgorithm explicitly instead.
		(void)_params;
	}

	uint16_t Device::floatToRaw(const float _sample)
	{
		const float clamped = std::clamp(_sample, -1.0f, 1.0f);
		const float scaled = clamped * 32768.0f;
		const int rounded = scaled >= 0.0f
			? static_cast<int>(scaled + 0.5f)
			: static_cast<int>(scaled - 0.5f);
		return static_cast<uint16_t>(static_cast<int16_t>(std::clamp(rounded, -32768, 32767)));
	}

	float Device::rawToFloat(const uint16_t _code)
	{
		return static_cast<float>(signed16(_code)) / 32768.0f;
	}

	bool Device::loadUpgradeRomBundle(
		const std::array<std::vector<uint8_t>, 5>& _upgradeRoms,
		const std::array<std::vector<uint8_t>, 3>& _pelBootProms)
	{
		auto parsed = h3000::parseBundleFiles(_upgradeRoms, _pelBootProms);
		if (parsed.error != h3000::runtime_rom::ParseError::none || !parsed.image)
			return false;

		m_runtime.reset();
		m_image = std::move(parsed.image);
		m_runtime = std::make_unique<h3000::universal::ProgramRuntime>(*m_image);
		m_valid = true;
		return true;
	}

	bool Device::loadUpgradeRomSet(const std::array<std::vector<uint8_t>, 5>& _upgradeRoms)
	{
		std::array<h3000::runtime_rom::Bytes, 5> bytes{};
		for (size_t i = 0; i < 5; ++i)
			bytes[i] = {_upgradeRoms[i].data(), _upgradeRoms[i].size()};

		auto parsed = h3000::runtime_rom::parse_upgrade_rom_set(bytes);
		if (parsed.error != h3000::runtime_rom::ParseError::none || !parsed.image)
			return false;

		m_runtime.reset();
		m_image = std::move(parsed.image);
		m_runtime = std::make_unique<h3000::universal::ProgramRuntime>(*m_image);
		m_valid = true;
		return true;
	}

	bool Device::loadAlgorithm(const uint32_t _algorithmId)
	{
		if (!m_runtime)
			return false;

		const auto status = m_runtime->select_algorithm_default(_algorithmId);
		const bool ok = status == h3000::universal::RuntimeStatus::ok && m_runtime->ready();
		m_valid = ok;
		return ok;
	}

	bool Device::bootFromSearchPath(const uint32_t _algorithmId)
	{
		const auto roms = RomLoader::findUpgradeRomSet();
		if (!roms.valid)
			return false;
		if (!loadUpgradeRomSet(roms.roms))
			return false;
		return loadAlgorithm(_algorithmId);
	}

	float Device::getSamplerate() const
	{
		return 44100.0f;
	}

	bool Device::isValid() const
	{
		return m_valid;
	}

#if SYNTHLIB_DEMO_MODE == 0
	bool Device::getState(std::vector<uint8_t>& _state, synthLib::StateType /*_type*/)
	{
		// MUST append; Plugin layer prepends version headers.
		_state.insert(_state.end(), 0);
		return true;
	}

	bool Device::setState(const std::vector<uint8_t>& /*_state*/, synthLib::StateType /*_type*/)
	{
		return false;
	}
#endif

	uint32_t Device::getChannelCountIn()
	{
		return 2;
	}

	uint32_t Device::getChannelCountOut()
	{
		return 2;
	}

	bool Device::setDspClockPercent(uint32_t /*_percent*/)
	{
		return false;
	}

	uint32_t Device::getDspClockPercent() const
	{
		return 100;
	}

	uint64_t Device::getDspClockHz() const
	{
		return 18300000; // TMS32010 clock per service manual
	}

	void Device::readMidiOut(std::vector<synthLib::SMidiEvent>& /*_midiOut*/)
	{
	}

	void Device::processAudio(const synthLib::TAudioInputs& _inputs, const synthLib::TAudioOutputs& _outputs, size_t _samples)
	{
		const float* inL = _inputs.size() > 0 ? _inputs[0] : nullptr;
		const float* inR = _inputs.size() > 1 ? _inputs[1] : inL;
		float* outL = _outputs.size() > 0 ? _outputs[0] : nullptr;
		float* outR = _outputs.size() > 1 ? _outputs[1] : nullptr;

		if (!m_runtime || !m_runtime->ready())
		{
			for (size_t i = 0; i < _samples; ++i)
			{
				if (outL)
					outL[i] = 0.0f;
				if (outR)
					outR[i] = 0.0f;
			}
			return;
		}

		for (size_t i = 0; i < _samples; ++i)
		{
			h3000::realtime::RawStereoFrame input{
				floatToRaw(inL ? inL[i] : 0.0f),
				floatToRaw(inR ? inR[i] : 0.0f)
			};
			h3000::realtime::RawStereoFrame output{};
			if (m_runtime->process_sample_period(input, output) != h3000::realtime::MachineStatus::ok)
			{
				if (outL)
					outL[i] = 0.0f;
				if (outR)
					outR[i] = 0.0f;
				continue;
			}

			if (outL)
				outL[i] = rawToFloat(output.left);
			if (outR)
				outR[i] = rawToFloat(output.right);
		}
	}

	bool Device::sendMidi(const synthLib::SMidiEvent& /*_ev*/, std::vector<synthLib::SMidiEvent>& /*_response*/)
	{
		return false;
	}
}
