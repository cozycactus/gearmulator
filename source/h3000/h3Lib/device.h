#pragma once

#include "synthLib/device.h"

#include "bus/h3000_physical_bus.hpp"
#include "m6809/m6809.h"
#include "rom/rom_algorithm_loader.hpp"
#include "rom/runtime_rom.hpp"
#include "scheduler/three_pel_scheduler.hpp"

#include <array>
#include <memory>
#include <vector>

namespace h3Lib
{
	class QuietSignals final : public h3000::scheduler::SignalSource
	{
	public:
		bool bio(uint64_t /*_cycle*/, int /*_pel*/, bool& _high) noexcept override
		{
			_high = true;
			return true;
		}

		bool interrupt(uint64_t /*_cycle*/, int /*_pel*/, bool& _high) noexcept override
		{
			_high = true; // inactive (active-low style in core)
			return true;
		}
	};

	// Skeleton device for Eventide H3000 Ultra-Harmonizer.
	// Target hardware: Motorola 6809 host + 3x TMS32010 PELs + delay RAM + global bus.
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

		// Parse Upgrade ROM1-ROM5 + 3 PEL boot PROM images (caller-owned bytes).
		bool loadUpgradeRomBundle(
			const std::array<std::vector<uint8_t>, 5>& _upgradeRoms,
			const std::array<std::vector<uint8_t>, 3>& _pelBootProms);

		// Load one algorithm's PEL microcode plan onto the three DSP cores.
		bool loadAlgorithm(uint32_t _algorithmId);

		h3000::tms32010::Core& getPelCore(size_t _index) { return m_loader.cores().at(_index); }
		const h3000::tms32010::Core& getPelCore(size_t _index) const { return m_loader.cores().at(_index); }
		h3000::hardware::PhysicalBus& getBus() { return m_bus; }
		h3000::M6809& getHost() { return m_host; }
		const h3000::runtime_rom::Image* getRomImage() const { return m_image.get(); }

	protected:
		void readMidiOut(std::vector<synthLib::SMidiEvent>& _midiOut) override;
		void processAudio(const synthLib::TAudioInputs& _inputs, const synthLib::TAudioOutputs& _outputs, size_t _samples) override;
		bool sendMidi(const synthLib::SMidiEvent& _ev, std::vector<synthLib::SMidiEvent>& _response) override;

	private:
		static constexpr int kInstructionsPerSample = 104;
		static constexpr int kHostInstructionsPerSample = 4;

		void rebindScheduler();
		void installNopPrograms();

		h3000::M6809 m_host;
		h3000::hardware::PhysicalBus m_bus;
		QuietSignals m_signals;
		h3000::algorithm::ROMAlgorithmLoader m_loader;
		std::unique_ptr<h3000::runtime_rom::Image> m_image;
		std::unique_ptr<h3000::scheduler::ThreePELScheduler> m_scheduler;
		bool m_valid = false;
		bool m_algorithmLoaded = false;
	};
}
