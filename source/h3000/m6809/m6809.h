#pragma once

#include "m6809_core.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace h3000
{
	// Thin gearmulator-facing wrapper around the H3000 M6809 interpreter core.
	class M6809
	{
	public:
		M6809()
			: m_core(m_memory)
		{
			reset();
		}

		void reset()
		{
			m_memory.clear(0);
			m_core.reset(m6809::State{});
		}

		void loadRom(const uint8_t* _data, size_t _size, uint16_t _origin = 0)
		{
			m_memory.load(_origin, _data, _size);
			m6809::State st{};
			// Reset vector is at FFFE/FFFF on 6809
			st.pc = m_memory.peek16(0xFFFE);
			m_core.reset(st);
		}

		void loadRom(const std::vector<uint8_t>& _rom, uint16_t _origin = 0)
		{
			loadRom(_rom.data(), _rom.size(), _origin);
		}

		bool step()
		{
			return m_core.step() == m6809::Status::ok;
		}

		uint64_t getCycles() const { return m_core.e_cycles(); }
		uint64_t getInstructions() const { return m_core.instructions(); }

		m6809::Core& core() { return m_core; }
		const m6809::Core& core() const { return m_core; }
		m6809::Memory& memory() { return m_memory; }
		const m6809::Memory& memory() const { return m_memory; }

	private:
		m6809::Memory m_memory;
		m6809::Core m_core;
	};
}
