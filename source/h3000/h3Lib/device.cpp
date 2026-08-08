#include "device.h"

#include "romLoader.h"
#include "rom/romBundle.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <mutex>

namespace h3Lib
{
	namespace
	{
		int16_t signed16(uint16_t _value)
		{
			return static_cast<int16_t>(_value);
		}

		constexpr uint32_t masterBit(h3000::universal::UltraTapMaster _master)
		{
			return 1u << static_cast<uint32_t>(_master);
		}
	}

	Device::Device(const synthLib::DeviceCreateParams& _params)
		: synthLib::Device(_params)
	{
		// Plugin path boots from RomLoader search paths. Console / tests may call
		// loadUpgradeRomSet + loadAlgorithm explicitly instead.
		(void)_params;
		m_pendingMasterValues[static_cast<size_t>(h3000::universal::UltraTapMaster::leftMix)] = 50;
		m_pendingMasterValues[static_cast<size_t>(h3000::universal::UltraTapMaster::rightMix)] = 50;
		m_pendingMasterValues[static_cast<size_t>(h3000::universal::UltraTapMaster::length)] = 100;
		m_pendingMasterValues[static_cast<size_t>(h3000::universal::UltraTapMaster::diffusor)] = 100;
		m_pendingMasterValues[static_cast<size_t>(h3000::universal::UltraTapMaster::width)] = 30;
		m_pendingMasterValues[static_cast<size_t>(h3000::universal::UltraTapMaster::feedback)] = 0;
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

		std::lock_guard lock(m_audioMutex);
		m_runtime.reset();
		m_image = std::move(parsed.image);
		m_runtime = std::make_unique<h3000::universal::ProgramRuntime>(*m_image);
		m_valid = true;
		m_pendingMasterMask.store(0, std::memory_order_release);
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

		std::lock_guard lock(m_audioMutex);
		m_runtime.reset();
		m_image = std::move(parsed.image);
		m_runtime = std::make_unique<h3000::universal::ProgramRuntime>(*m_image);
		m_valid = true;
		m_pendingMasterMask.store(0, std::memory_order_release);
		return true;
	}

	bool Device::loadAlgorithm(const uint32_t _algorithmId)
	{
		if (!m_runtime)
			return false;

		std::lock_guard lock(m_audioMutex);
		const auto status = m_runtime->select_algorithm_default(_algorithmId);
		const bool ok = status == h3000::universal::RuntimeStatus::ok && m_runtime->ready();
		m_valid = ok;
		m_pendingMasterMask.store(0, std::memory_order_release);
		m_lengthTapsValid = false;
		if (ok)
			m_algorithmId = _algorithmId;
		if (ok && _algorithmId == 108U)
		{
			m_ultraTapMasters = {};
			m_smoothedLength = m_targetLength = 100.0f;
			m_smoothedDiffusor = m_targetDiffusor = 100.0f;
			m_smoothedWidth = m_targetWidth = 30.0f;
			h3000::universal::ultratap_detail::computeLengthTaps(m_smoothedLength, m_currentLengthTaps);
			m_targetLengthTaps = m_currentLengthTaps;
			m_lengthTapsValid = true;
			if (auto* machine = m_runtime->machine())
				h3000::universal::publishAllUltraTapMasters(machine->cores(), m_ultraTapMasters);
		}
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

	bool Device::setUltraTapMaster(const h3000::universal::UltraTapMaster _master, const int _value)
	{
		const auto index = static_cast<size_t>(_master);
		if (index >= m_pendingMasterValues.size())
			return false;

		m_pendingMasterValues[index].store(static_cast<int16_t>(_value), std::memory_order_relaxed);
		m_pendingMasterMask.fetch_or(masterBit(_master), std::memory_order_release);
		return true;
	}

	void Device::flushPendingMasters()
	{
		const auto mask = m_pendingMasterMask.exchange(0, std::memory_order_acq_rel);
		if (!mask)
			return;

		using Master = h3000::universal::UltraTapMaster;
		auto* machine = (m_runtime && m_runtime->ready()) ? m_runtime->machine() : nullptr;
		const bool ultraTapLive = machine && machine->algorithm_id() == 108U;

		for (uint32_t i = 0; i < m_pendingMasterValues.size(); ++i)
		{
			if ((mask & (1u << i)) == 0)
				continue;
			const auto value = static_cast<int>(m_pendingMasterValues[i].load(std::memory_order_relaxed));
			const auto master = static_cast<Master>(i);

			// Host dry/wet Mix is algorithm-agnostic.
			if (master == Master::leftMix)
			{
				m_ultraTapMasters.leftMix = static_cast<int16_t>(std::clamp(value, 0, 100));
				if (ultraTapLive)
					h3000::universal::ultratap_detail::publishMix(
						machine->cores(), m_ultraTapMasters.leftMix, m_ultraTapMasters.rightMix);
				continue;
			}
			if (master == Master::rightMix)
			{
				m_ultraTapMasters.rightMix = static_cast<int16_t>(std::clamp(value, 0, 100));
				if (ultraTapLive)
					h3000::universal::ultratap_detail::publishMix(
						machine->cores(), m_ultraTapMasters.leftMix, m_ultraTapMasters.rightMix);
				continue;
			}

			if (!ultraTapLive)
				continue;

			// Delay-path masters are slewed in slewDelayMasters(); only latch targets here.
			if (master == Master::length)
			{
				m_targetLength = static_cast<float>(std::clamp(value, 1, 100));
				m_ultraTapMasters.length = static_cast<int16_t>(std::lround(m_targetLength));
				h3000::universal::ultratap_detail::computeLengthTaps(m_targetLength, m_targetLengthTaps);
				m_lengthTapsValid = true;
				continue;
			}
			if (master == Master::diffusor)
			{
				m_targetDiffusor = static_cast<float>(std::clamp(value, 0, 100));
				m_ultraTapMasters.diffusor = static_cast<int16_t>(std::lround(m_targetDiffusor));
				continue;
			}
			if (master == Master::width)
			{
				m_targetWidth = static_cast<float>(std::clamp(value, -100, 100));
				m_ultraTapMasters.width = static_cast<int16_t>(std::lround(m_targetWidth));
				continue;
			}
			h3000::universal::applyUltraTapMaster(
				machine->cores(),
				m_ultraTapMasters,
				master,
				value);
		}
	}

	void Device::slewDelayMasters(const size_t _samples)
	{
		if (!m_runtime || !m_runtime->ready() || !m_lengthTapsValid)
			return;
		auto* machine = m_runtime->machine();
		if (!machine || machine->algorithm_id() != 108U)
			return;

		// ~120 ms to traverse the full Length range; step tap words toward the
		// new encoding so delay-read discontinuities stay small.
		constexpr float kSlewSeconds = 0.12f;
		const float slewPerSample = 100.0f / (kSlewSeconds * getSamplerate());
		const auto maxWordStep = static_cast<int>(
			std::max(1.0f, std::ceil(800.0f / (kSlewSeconds * getSamplerate()))));

		bool tapsMoved = false;
		bool diffusorMoved = false;
		bool widthMoved = false;

		for (size_t n = 0; n < _samples; ++n)
		{
			const float lengthDiff = m_targetLength - m_smoothedLength;
			if (std::fabs(lengthDiff) > 1.0e-4f)
			{
				m_smoothedLength += std::clamp(lengthDiff, -slewPerSample, slewPerSample);
				h3000::universal::ultratap_detail::computeLengthTaps(m_smoothedLength, m_targetLengthTaps);
			}

			for (size_t i = 0; i < m_currentLengthTaps.size(); ++i)
			{
				const int cur = static_cast<int>(m_currentLengthTaps[i]);
				const int tgt = static_cast<int>(m_targetLengthTaps[i]);
				if (cur == tgt)
					continue;
				const int delta = std::clamp(tgt - cur, -maxWordStep, maxWordStep);
				m_currentLengthTaps[i] = static_cast<uint16_t>(cur + delta);
				tapsMoved = true;
			}

			const float diffusorDiff = m_targetDiffusor - m_smoothedDiffusor;
			if (std::fabs(diffusorDiff) > 1.0e-4f)
			{
				m_smoothedDiffusor += std::clamp(diffusorDiff, -slewPerSample, slewPerSample);
				diffusorMoved = true;
			}

			const float widthDiff = m_targetWidth - m_smoothedWidth;
			if (std::fabs(widthDiff) > 1.0e-4f)
			{
				m_smoothedWidth += std::clamp(widthDiff, -slewPerSample, slewPerSample);
				widthMoved = true;
			}
		}

		if (tapsMoved)
		{
			h3000::universal::ultratap_detail::publishLengthTaps(machine->cores(), m_currentLengthTaps);
			m_ultraTapMasters.length = static_cast<int16_t>(std::lround(m_smoothedLength));
		}
		if (diffusorMoved)
		{
			h3000::universal::ultratap_detail::publishDiffusor(
				machine->cores(), static_cast<int>(std::lround(m_smoothedDiffusor)));
			m_ultraTapMasters.diffusor = static_cast<int16_t>(std::lround(m_smoothedDiffusor));
		}
		if (widthMoved)
		{
			h3000::universal::ultratap_detail::publishWidth(
				machine->cores(), static_cast<int>(std::lround(m_smoothedWidth)));
			m_ultraTapMasters.width = static_cast<int16_t>(std::lround(m_smoothedWidth));
		}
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

		auto writeDry = [&](size_t i)
		{
			const float l = inL ? inL[i] : 0.0f;
			const float r = inR ? inR[i] : l;
			if (outL)
				outL[i] = l;
			if (outR)
				outR[i] = r;
		};

		std::lock_guard lock(m_audioMutex);

		if (!m_runtime || !m_runtime->ready())
		{
			for (size_t i = 0; i < _samples; ++i)
				writeDry(i);
			return;
		}

		flushPendingMasters();
		slewDelayMasters(_samples);

		for (size_t i = 0; i < _samples; ++i)
		{
			const float dryL = inL ? inL[i] : 0.0f;
			const float dryR = inR ? inR[i] : dryL;
			h3000::realtime::RawStereoFrame input{
				floatToRaw(dryL),
				floatToRaw(dryR)
			};
			h3000::realtime::RawStereoFrame output{};
			if (m_runtime->process_sample_period(input, output) != h3000::realtime::MachineStatus::ok)
			{
				// Keep dry through transient faults. Sample deadline is not
				// advanced on failure, so the wet path can recover next frame.
				writeDry(i);
				continue;
			}

			// Host dry/wet follows Left/Right Mix so the faders are audible even
			// when the PEL T/D40 path is latched for the current frame.
			const float mixL = static_cast<float>(std::clamp<int>(m_ultraTapMasters.leftMix, 0, 100)) * 0.01f;
			const float mixR = static_cast<float>(std::clamp<int>(m_ultraTapMasters.rightMix, 0, 100)) * 0.01f;
			const float wetL = rawToFloat(output.left);
			const float wetR = rawToFloat(output.right);
			if (outL)
				outL[i] = dryL * (1.0f - mixL) + wetL * mixL;
			if (outR)
				outR[i] = dryR * (1.0f - mixR) + wetR * mixR;
		}
	}

	bool Device::sendMidi(const synthLib::SMidiEvent& /*_ev*/, std::vector<synthLib::SMidiEvent>& /*_response*/)
	{
		return false;
	}
}
