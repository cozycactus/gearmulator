#pragma once

#include "synthLib/device.h"

#include "rom/runtime_rom.hpp"
#include "universal/universal_program_runtime.hpp"

#include <array>
#include <memory>
#include <vector>

namespace h3Lib
{
	// Eventide H3000 Ultra-Harmonizer device.
	// Audio path: Upgrade ROM host activation + three-PEL realtime machine via
	// ProgramRuntime (ULTRA-TAP / catalog programs).
	class Device : public synthLib::Device
	{
	public:
		explicit Device(const synthLib::DeviceCreateParams& _params);

		float getSamplerate() const override;
		bool isValid() const override;
#if SYNTHLIB_DEMO_MODE == 0
		bool getState(std::vector<uint8_t>& _state, synthLib::StateType _type) override;
		bool setState(const std::vector<uint8_t>& _state, synthLib::StateType _type) override;
#endif
		uint32_t getChannelCountIn() override;
		uint32_t getChannelCountOut() override;

		bool setDspClockPercent(uint32_t _percent) override;
		uint32_t getDspClockPercent() const override;
		uint64_t getDspClockHz() const override;

		// Parse Upgrade ROM1-ROM5 (+ optional PEL boot PROMs).
		bool loadUpgradeRomBundle(
			const std::array<std::vector<uint8_t>, 5>& _upgradeRoms,
			const std::array<std::vector<uint8_t>, 3>& _pelBootProms);

		// Parse Upgrade ROM1-ROM5 without boot PROMs.
		bool loadUpgradeRomSet(const std::array<std::vector<uint8_t>, 5>& _upgradeRoms);

		// Activate an algorithm default (host + transport + ULTRA-TAP handoff).
		bool loadAlgorithm(uint32_t _algorithmId);

		// Find Upgrade ROM1-5 on disk and activate the default algorithm (108).
		bool bootFromSearchPath(uint32_t _algorithmId = 108);

		bool isRuntimeReady() const { return m_runtime && m_runtime->ready(); }
		const h3000::runtime_rom::Image* getRomImage() const { return m_image.get(); }
		h3000::universal::ProgramRuntime* getRuntime() { return m_runtime.get(); }

	protected:
		void readMidiOut(std::vector<synthLib::SMidiEvent>& _midiOut) override;
		void processAudio(const synthLib::TAudioInputs& _inputs, const synthLib::TAudioOutputs& _outputs, size_t _samples) override;
		bool sendMidi(const synthLib::SMidiEvent& _ev, std::vector<synthLib::SMidiEvent>& _response) override;

	private:
		static uint16_t floatToRaw(float _sample);
		static float rawToFloat(uint16_t _code);

		std::unique_ptr<h3000::runtime_rom::Image> m_image;
		std::unique_ptr<h3000::universal::ProgramRuntime> m_runtime;
		bool m_valid = false;
	};
}
