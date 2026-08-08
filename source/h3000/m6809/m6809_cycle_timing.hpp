#ifndef H3000_M6809_CYCLE_TIMING_HPP
#define H3000_M6809_CYCLE_TIMING_HPP

#include <cstdint>

namespace h3000::m6809::timing {

enum class OpcodePage : std::uint8_t {
    base,
    page_2,
    page_3,
};

struct OpcodeTiming {
    std::uint8_t base_cycles = 0;
    std::uint8_t taken_branch_extra_cycles = 0;
    bool indexed = false;
    bool stack_mask = false;
    bool rti_entire_state = false;

    [[nodiscard]] constexpr bool legal() const noexcept {
        return base_cycles != 0U;
    }
};

struct DynamicCycleInputs {
    std::uint8_t indexed_postbyte = 0;
    std::uint8_t stack_register_mask = 0;
    bool branch_taken = false;
    bool rti_entire_state = false;
};

// Returned for a reserved/illegal indexed postbyte. Legal surcharges are 0..8.
inline constexpr std::uint8_t kInvalidIndexedSurcharge = 0xFFU;
inline constexpr std::uint8_t kInvalidIndexedOperandBytes = 0xFFU;

// Motorola M6809PM Appendix C/F base E/Q-cycle timing. Prefix cost is already
// included in page_2/page_3 entries. A zero base denotes an illegal opcode.
[[nodiscard]] OpcodeTiming opcode_timing(
    OpcodePage page,
    std::uint8_t opcode) noexcept;

// Motorola M6809PM Table F-2 indexed-mode additions. These helpers validate
// the complete postbyte, including the sole legal extended-indirect form 9F.
[[nodiscard]] std::uint8_t indexed_cycle_surcharge(
    std::uint8_t postbyte) noexcept;
[[nodiscard]] std::uint8_t indexed_operand_bytes(
    std::uint8_t postbyte) noexcept;

// PSHS/PULS/PSHU/PULU add one E/Q cycle for every transferred byte.
[[nodiscard]] std::uint8_t stack_register_bytes(
    std::uint8_t register_mask) noexcept;

// Resolves all documented variable additions. Zero means an illegal opcode or
// indexed postbyte; every legal M6809 instruction takes at least two cycles.
[[nodiscard]] std::uint8_t instruction_cycles(
    OpcodePage page,
    std::uint8_t opcode,
    const DynamicCycleInputs &inputs = {}) noexcept;

}  // namespace h3000::m6809::timing

#endif  // H3000_M6809_CYCLE_TIMING_HPP
