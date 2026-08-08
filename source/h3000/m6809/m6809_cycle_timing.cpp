#include "m6809_cycle_timing.hpp"

#include <array>
#include <cstddef>

namespace h3000::m6809::timing {
namespace {

using CycleTable = std::array<std::uint8_t, 256>;

// Motorola M6809PM Appendix C, Table C-1. Indexed and push/pull additions are
// deliberately excluded here and resolved by the public helpers below.
constexpr CycleTable kBaseCycles{
    6, 0, 0, 6, 6, 0, 6, 6, 6, 6, 6, 0, 6, 6, 3, 6,
    0, 0, 2, 4, 0, 0, 5, 9, 0, 2, 3, 0, 3, 2, 8, 6,
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
    4, 4, 4, 4, 5, 5, 5, 5, 0, 5, 3, 6, 20, 11, 0, 19,
    2, 0, 0, 2, 2, 0, 2, 2, 2, 2, 2, 0, 2, 2, 0, 2,
    2, 0, 0, 2, 2, 0, 2, 2, 2, 2, 2, 0, 2, 2, 0, 2,
    6, 0, 0, 6, 6, 0, 6, 6, 6, 6, 6, 0, 6, 6, 3, 6,
    7, 0, 0, 7, 7, 0, 7, 7, 7, 7, 7, 0, 7, 7, 4, 7,
    2, 2, 2, 4, 2, 2, 2, 0, 2, 2, 2, 2, 4, 7, 3, 0,
    4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 6, 7, 5, 5,
    4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 6, 7, 5, 5,
    5, 5, 5, 7, 5, 5, 5, 5, 5, 5, 5, 5, 7, 8, 6, 6,
    2, 2, 2, 4, 2, 2, 2, 0, 2, 2, 2, 2, 3, 0, 3, 0,
    4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5,
    4, 4, 4, 6, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5,
    5, 5, 5, 7, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6,
};

constexpr CycleTable make_page_2_cycles() noexcept {
    CycleTable result{};
    result[0x21] = 5;
    for (std::size_t opcode = 0x22; opcode <= 0x2F; ++opcode) {
        result[opcode] = 5;
    }
    result[0x3F] = 20;
    result[0x83] = 5;
    result[0x8C] = 5;
    result[0x8E] = 4;
    result[0x93] = 7;
    result[0x9C] = 7;
    result[0x9E] = 6;
    result[0x9F] = 6;
    result[0xA3] = 7;
    result[0xAC] = 7;
    result[0xAE] = 6;
    result[0xAF] = 6;
    result[0xB3] = 8;
    result[0xBC] = 8;
    result[0xBE] = 7;
    result[0xBF] = 7;
    result[0xCE] = 4;
    result[0xDE] = 6;
    result[0xDF] = 6;
    result[0xEE] = 6;
    result[0xEF] = 6;
    result[0xFE] = 7;
    result[0xFF] = 7;
    return result;
}

constexpr CycleTable make_page_3_cycles() noexcept {
    CycleTable result{};
    result[0x3F] = 20;
    result[0x83] = 5;
    result[0x8C] = 5;
    result[0x93] = 7;
    result[0x9C] = 7;
    result[0xA3] = 7;
    result[0xAC] = 7;
    result[0xB3] = 8;
    result[0xBC] = 8;
    return result;
}

constexpr CycleTable kPage2Cycles = make_page_2_cycles();
constexpr CycleTable kPage3Cycles = make_page_3_cycles();

constexpr bool base_indexed(std::uint8_t opcode) noexcept {
    if (opcode >= 0x30U && opcode <= 0x33U) {
        return true;
    }
    if (opcode >= 0x60U && opcode <= 0x6FU) {
        return kBaseCycles[opcode] != 0U;
    }
    return (opcode >= 0xA0U && opcode <= 0xAFU) ||
        (opcode >= 0xE0U && opcode <= 0xEFU);
}

constexpr bool prefixed_indexed(
    OpcodePage page,
    std::uint8_t opcode) noexcept {
    if (page == OpcodePage::page_2) {
        return opcode == 0xA3U || opcode == 0xACU ||
            opcode == 0xAEU || opcode == 0xAFU ||
            opcode == 0xEEU || opcode == 0xEFU;
    }
    return page == OpcodePage::page_3 &&
        (opcode == 0xA3U || opcode == 0xACU);
}

constexpr const CycleTable &table_for(OpcodePage page) noexcept {
    switch (page) {
    case OpcodePage::base: return kBaseCycles;
    case OpcodePage::page_2: return kPage2Cycles;
    case OpcodePage::page_3: return kPage3Cycles;
    }
    return kBaseCycles;
}

}  // namespace

OpcodeTiming opcode_timing(
    OpcodePage page,
    std::uint8_t opcode) noexcept {
    OpcodeTiming result{};
    result.base_cycles = table_for(page)[opcode];
    if (result.base_cycles == 0U) {
        return result;
    }
    result.indexed = page == OpcodePage::base
        ? base_indexed(opcode)
        : prefixed_indexed(page, opcode);
    result.stack_mask = page == OpcodePage::base &&
        opcode >= 0x34U && opcode <= 0x37U;
    result.rti_entire_state = page == OpcodePage::base && opcode == 0x3BU;
    result.taken_branch_extra_cycles = page == OpcodePage::page_2 &&
            opcode >= 0x22U && opcode <= 0x2FU
        ? 1U
        : 0U;
    return result;
}

std::uint8_t indexed_cycle_surcharge(std::uint8_t postbyte) noexcept {
    if ((postbyte & 0x80U) == 0U) {
        return 1U;
    }
    switch (postbyte & 0x1FU) {
    case 0x00U: return 2U;
    case 0x01U: return 3U;
    case 0x02U: return 2U;
    case 0x03U: return 3U;
    case 0x04U: return 0U;
    case 0x05U:
    case 0x06U:
    case 0x08U:
    case 0x0CU:
        return 1U;
    case 0x09U:
    case 0x0BU:
        return 4U;
    case 0x0DU: return 5U;
    case 0x11U:
    case 0x13U:
        return 6U;
    case 0x14U: return 3U;
    case 0x15U:
    case 0x16U:
    case 0x18U:
    case 0x1CU:
        return 4U;
    case 0x19U:
    case 0x1BU:
        return 7U;
    case 0x1DU: return 8U;
    case 0x1FU:
        return postbyte == 0x9FU ? 5U : kInvalidIndexedSurcharge;
    default: return kInvalidIndexedSurcharge;
    }
}

std::uint8_t indexed_operand_bytes(std::uint8_t postbyte) noexcept {
    if ((postbyte & 0x80U) == 0U) {
        return 0U;
    }
    switch (postbyte & 0x1FU) {
    case 0x00U:
    case 0x01U:
    case 0x02U:
    case 0x03U:
    case 0x04U:
    case 0x05U:
    case 0x06U:
    case 0x0BU:
    case 0x11U:
    case 0x13U:
    case 0x14U:
    case 0x15U:
    case 0x16U:
    case 0x1BU:
        return 0U;
    case 0x08U:
    case 0x0CU:
    case 0x18U:
    case 0x1CU:
        return 1U;
    case 0x09U:
    case 0x0DU:
    case 0x19U:
    case 0x1DU:
        return 2U;
    case 0x1FU:
        return postbyte == 0x9FU ? 2U : kInvalidIndexedOperandBytes;
    default: return kInvalidIndexedOperandBytes;
    }
}

std::uint8_t stack_register_bytes(std::uint8_t register_mask) noexcept {
    std::uint8_t bytes = 0U;
    for (std::uint8_t bit = 0U; bit < 8U; ++bit) {
        if ((register_mask & static_cast<std::uint8_t>(1U << bit)) != 0U) {
            bytes = static_cast<std::uint8_t>(
                bytes + (bit >= 4U ? 2U : 1U));
        }
    }
    return bytes;
}

std::uint8_t instruction_cycles(
    OpcodePage page,
    std::uint8_t opcode,
    const DynamicCycleInputs &inputs) noexcept {
    const auto timing = opcode_timing(page, opcode);
    if (!timing.legal()) {
        return 0U;
    }
    std::uint16_t cycles = timing.base_cycles;
    if (timing.indexed) {
        const auto surcharge = indexed_cycle_surcharge(inputs.indexed_postbyte);
        if (surcharge == kInvalidIndexedSurcharge) {
            return 0U;
        }
        cycles = static_cast<std::uint16_t>(cycles + surcharge);
    }
    if (timing.stack_mask) {
        cycles = static_cast<std::uint16_t>(
            cycles + stack_register_bytes(inputs.stack_register_mask));
    }
    if (timing.rti_entire_state && inputs.rti_entire_state) {
        cycles = static_cast<std::uint16_t>(cycles + 9U);
    }
    if (inputs.branch_taken) {
        cycles = static_cast<std::uint16_t>(
            cycles + timing.taken_branch_extra_cycles);
    }
    return static_cast<std::uint8_t>(cycles);
}

}  // namespace h3000::m6809::timing
