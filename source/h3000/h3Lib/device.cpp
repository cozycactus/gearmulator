#include "device.h"

#include "rom/romBundle.h"

#include <algorithm>
#include <array>

namespace h3Lib
{
	namespace
	{
		constexpr uint16_t kNopOpcode = 0x7F80;
		constexpr uint16_t kProgramWords = 0x1000;
	}

	Device::Device(const synthLib::DeviceCreateParams& _params)
		: synthLib::Device(_params)
		, m_bus(2, h3000::hardware::DelayPagePolicy::base_plus_circular_expansion)
	{
		installNopPrograms();
		rebindScheduler();

		// Optional: treat romData as a single 6809 system image until a full
		// Upgrade bundle is supplied via loadUpgradeRomBundle().
		if (!_params.romData.empty())
		{
			m_host.loadRom(_params.romData.data(), _params.romData.size());
			m_valid = true;
		}
	}

	void Device::installNopPrograms()
	{
		std::array<uint16_t, kProgramWords> nops{};
		nops.fill(kNopOpcode);

		for (size_t pel = 0; pel < m_loader.cores().size(); ++pel)
		{
			auto& core = m_loader.cores()[pel];
			core.configure(static_cast<int>(pel), &m_bus);
			core.clear_program();
			core.load_program(0, nops.data(), nops.size(), true);
			core.reset(h3000::tms32010::State{});
		}
		m_algorithmLoaded = false;
	}

	void Device::rebindScheduler()
	{
		const std::array<h3000::tms32010::Core*, 3> cores{
			&m_loader.cores()[0],
			&m_loader.cores()[1],
			&m_loader.cores()[2]
		};

		if (!m_scheduler)
		{
			m_scheduler = std::make_unique<h3000::scheduler::ThreePELScheduler>(
				cores,
				&m_signals,
				h3000::scheduler::CollisionPolicy::coexecute_pel_order);
		}
		else
		{
			m_scheduler->rebind(cores, &m_signals);
		}
	}

	bool Device::loadUpgradeRomBundle(
		const std::array<std::vector<uint8_t>, 5>& _upgradeRoms,
		const std::array<std::vector<uint8_t>, 3>& _pelBootProms)
	{
		auto parsed = h3000::parseBundleFiles(_upgradeRoms, _pelBootProms);
		if (parsed.error != h3000::runtime_rom::ParseError::none || !parsed.image)
			return false;

		m_image = std::move(parsed.image);

		if (!m_image->system_rom.empty())
			m_host.loadRom(m_image->system_rom.data(), m_image->system_rom.size());

		installNopPrograms();
		rebindScheduler();
		m_valid = true;
		return true;
	}

	bool Device::loadAlgorithm(const uint32_t _algorithmId)
	{
		if (!m_image)
			return false;

		const auto status = m_loader.load(
			*m_image,
			_algorithmId,
			&m_bus,
			true,
			h3000::algorithm::WritableProgramInit::deterministic_zero);

		if (status != h3000::algorithm::LoadStatus::ok)
			return false;

		rebindScheduler();
		m_algorithmLoaded = true;
		m_valid = true;
		return true;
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

	void Device::processAudio(const synthLib::TAudioInputs& /*_inputs*/, const synthLib::TAudioOutputs& _outputs, size_t _samples)
	{
		for (size_t c = 0; c < _outputs.size(); ++c)
		{
			if (_outputs[c])
			{
				for (size_t i = 0; i < _samples; ++i)
					_outputs[c][i] = 0.0f;
			}
		}

		if (!m_scheduler)
			return;

		for (size_t i = 0; i < _samples; ++i)
		{
			for (int h = 0; h < kHostInstructionsPerSample; ++h)
			{
				if (!m_host.step())
					break;
			}

			const auto startCycle = std::min({
				m_loader.cores()[0].cycles(),
				m_loader.cores()[1].cycles(),
				m_loader.cores()[2].cycles()
			});
			const auto deadline = startCycle + static_cast<uint64_t>(kInstructionsPerSample);

			while (std::min({
					m_loader.cores()[0].cycles(),
					m_loader.cores()[1].cycles(),
					m_loader.cores()[2].cycles()}) < deadline)
			{
				h3000::scheduler::BoundaryResult boundary{};
				if (m_scheduler->step_boundary(boundary) != h3000::scheduler::Status::ok)
					break;
			}
		}
	}

	bool Device::sendMidi(const synthLib::SMidiEvent& /*_ev*/, std::vector<synthLib::SMidiEvent>& /*_response*/)
	{
		return false;
	}
}
