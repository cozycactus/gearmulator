#pragma once

#include "tms32010_core.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace h3000
{
	// Thin gearmulator-facing wrapper around the H3000 TMS32010 interpreter core.
	class Tms32010
	{
	public:
		static constexpr size_t kProgramWords = tms32010::kProgramWords;
		static constexpr size_t kDataWords = tms32010::kDataWords;
		static constexpr uint16_t kNopOpcode = 0x7F80;

		explicit Tms32010(int _pelIndex = 0)
			: m_pelIndex(_pelIndex)
		{
			m_core.configure(m_pelIndex, &m_nullPorts);
			fillNops();
			m_core.reset(tms32010::State{});
		}

		void reset()
		{
			fillNops();
			m_core.reset(tms32010::State{});
		}

		void setPortBus(tms32010::PortBus* _ports)
		{
			m_core.configure(m_pelIndex, _ports ? _ports : &m_nullPorts);
		}

		bool loadProgram(const uint16_t* _words, size_t _count, uint16_t _origin = 0)
		{
			return m_core.load_program(_origin, _words, _count, true) == tms32010::Status::ok;
		}

		// Execute one instruction. Returns false on illegal/fault.
		bool step()
		{
			return m_core.step() == tms32010::Status::ok;
		}

		uint64_t getCycles() const { return m_core.cycles(); }
		tms32010::Core& core() { return m_core; }
		const tms32010::Core& core() const { return m_core; }

	private:
		class NullPortBus final : public tms32010::PortBus
		{
		public:
			bool read(uint64_t, int, int, uint16_t, uint16_t& _value) noexcept override
			{
				_value = 0;
				return true;
			}

			bool write(uint64_t, int, int, uint16_t, uint16_t) noexcept override
			{
				return true;
			}
		};

		void fillNops()
		{
			std::array<uint16_t, kProgramWords> nops{};
			nops.fill(kNopOpcode);
			m_core.clear_program();
			m_core.load_program(0, nops.data(), nops.size(), true);
		}

		int m_pelIndex = 0;
		NullPortBus m_nullPorts;
		tms32010::Core m_core;
	};
}
