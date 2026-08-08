#include "device.h"

#include <algorithm>

namespace h3Lib
{
	Device::Device(const synthLib::DeviceCreateParams& _params)
		: synthLib::Device(_params)
		, m_bus(2, h3000::hardware::DelayPagePolicy::base_plus_circular_expansion)
		, m_pels{h3000::Tms32010(0), h3000::Tms32010(1), h3000::Tms32010(2)}
	{
		for (auto& pel : m_pels)
			pel.setPortBus(&m_bus);

		const std::array<h3000::tms32010::Core*, 3> cores{
			&m_pels[0].core(),
			&m_pels[1].core(),
			&m_pels[2].core()
		};
		m_scheduler = std::make_unique<h3000::scheduler::ThreePELScheduler>(
			cores,
			&m_signals,
			h3000::scheduler::CollisionPolicy::coexecute_pel_order);

		m_valid = !_params.romData.empty();
		if (m_valid)
			m_host.loadRom(_params.romData.data(), _params.romData.size());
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

			// One audio sample ~= 104 PEL instruction cycles on hardware.
			const auto startCycle = std::min({
				m_pels[0].getCycles(),
				m_pels[1].getCycles(),
				m_pels[2].getCycles()
			});
			const auto deadline = startCycle + static_cast<uint64_t>(kInstructionsPerSample);

			while (std::min({m_pels[0].getCycles(), m_pels[1].getCycles(), m_pels[2].getCycles()}) < deadline)
			{
				h3000::scheduler::BoundaryResult boundary{};
				const auto status = m_scheduler->step_boundary(boundary);
				if (status != h3000::scheduler::Status::ok)
					break;
			}
		}
	}

	bool Device::sendMidi(const synthLib::SMidiEvent& /*_ev*/, std::vector<synthLib::SMidiEvent>& /*_response*/)
	{
		return false;
	}
}
