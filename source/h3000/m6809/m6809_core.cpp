#include "m6809_core.hpp"

#include "m6809_cycle_timing.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace h3000::m6809 {
namespace {

constexpr std::uint16_t increment16(
    std::uint16_t value,
    std::uint16_t amount = 1U) noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(value) + amount) & 0xFFFFU);
}

constexpr std::uint16_t decrement16(
    std::uint16_t value,
    std::uint16_t amount = 1U) noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(value) - amount) & 0xFFFFU);
}

constexpr std::int32_t signed8(std::uint8_t value) noexcept {
    return value < 0x80U
        ? static_cast<std::int32_t>(value)
        : static_cast<std::int32_t>(value) - 0x100;
}

constexpr std::int32_t signed16(std::uint16_t value) noexcept {
    return value < 0x8000U
        ? static_cast<std::int32_t>(value)
        : static_cast<std::int32_t>(value) - 0x10000;
}

constexpr std::uint16_t add_offset(
    std::uint16_t base,
    std::int32_t offset) noexcept {
    std::int32_t result = static_cast<std::int32_t>(base) + offset;
    result %= 0x10000;
    if (result < 0) {
        result += 0x10000;
    }
    return static_cast<std::uint16_t>(result);
}

const char *branch_mnemonic(std::uint8_t opcode) noexcept {
    switch (opcode) {
    case 0x21U: return "brn";
    case 0x22U: return "bhi";
    case 0x23U: return "bls";
    case 0x24U: return "bcc";
    case 0x25U: return "bcs";
    case 0x26U: return "bne";
    case 0x27U: return "beq";
    case 0x28U: return "bvc";
    case 0x29U: return "bvs";
    case 0x2AU: return "bpl";
    case 0x2BU: return "bmi";
    case 0x2CU: return "bge";
    case 0x2DU: return "blt";
    case 0x2EU: return "bgt";
    case 0x2FU: return "ble";
    default: return "";
    }
}

const char *long_branch_mnemonic(std::uint8_t opcode) noexcept {
    switch (opcode) {
    case 0x21U: return "lbrn";
    case 0x22U: return "lbhi";
    case 0x23U: return "lbls";
    case 0x24U: return "lbcc";
    case 0x25U: return "lbcs";
    case 0x26U: return "lbne";
    case 0x27U: return "lbeq";
    case 0x28U: return "lbvc";
    case 0x29U: return "lbvs";
    case 0x2AU: return "lbpl";
    case 0x2BU: return "lbmi";
    case 0x2CU: return "lbge";
    case 0x2DU: return "lblt";
    case 0x2EU: return "lbgt";
    case 0x2FU: return "lble";
    default: return "";
    }
}

}  // namespace

void Memory::clear(std::uint8_t fill) noexcept {
    data_.fill(fill);
    finish(MemoryStatus::ok);
}

MemoryStatus Memory::replace(const std::uint8_t *bytes, std::size_t size) noexcept {
    if (bytes == nullptr || size != data_.size()) {
        return finish(MemoryStatus::invalid_argument);
    }
    std::copy(bytes, bytes + size, data_.begin());
    return finish(MemoryStatus::ok);
}

MemoryStatus Memory::load(
    std::uint16_t origin,
    const std::uint8_t *bytes,
    std::size_t size) noexcept {
    const std::size_t start = origin;
    if (bytes == nullptr || size > data_.size() - start) {
        return finish(MemoryStatus::range_error);
    }
    std::copy(bytes, bytes + size, data_.begin() + start);
    return finish(MemoryStatus::ok);
}

std::uint8_t Memory::peek8(std::uint16_t address) const noexcept {
    return data_[address];
}

std::uint16_t Memory::peek16(std::uint16_t address) const noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(data_[address]) << 8U) |
        data_[increment16(address)]);
}

void Memory::poke8(std::uint16_t address, std::uint8_t value) noexcept {
    data_[address] = value;
}

void Memory::poke16(std::uint16_t address, std::uint16_t value) noexcept {
    data_[address] = static_cast<std::uint8_t>(value >> 8U);
    data_[increment16(address)] = static_cast<std::uint8_t>(value & 0x00FFU);
}

MemoryStatus Memory::read8(
    std::uint16_t address,
    std::uint8_t &value) noexcept {
    if (device_ != nullptr) {
        switch (device_->read(address, value)) {
        case DeviceAccess::handled:
            return finish(MemoryStatus::ok);
        case DeviceAccess::fault:
            return fail_device(address, MemoryAccess::read);
        case DeviceAccess::pause:
            return pause_device(address, MemoryAccess::read);
        case DeviceAccess::unhandled:
            break;
        }
    }
    value = data_[address];
    return finish(MemoryStatus::ok);
}

MemoryStatus Memory::read16(
    std::uint16_t address,
    std::uint16_t &value) noexcept {
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    auto status = read8(address, high);
    if (status != MemoryStatus::ok) {
        return status;
    }
    status = read8(increment16(address), low);
    if (status != MemoryStatus::ok) {
        return status;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return finish(MemoryStatus::ok);
}

MemoryStatus Memory::write8(
    std::uint16_t address,
    std::uint8_t value) noexcept {
    if (device_ != nullptr) {
        switch (device_->write(address, value)) {
        case DeviceAccess::handled:
            return finish(MemoryStatus::ok);
        case DeviceAccess::fault:
            return fail_device(address, MemoryAccess::write);
        case DeviceAccess::pause:
            return pause_device(address, MemoryAccess::write);
        case DeviceAccess::unhandled:
            break;
        }
    }
    data_[address] = value;
    return finish(MemoryStatus::ok);
}

MemoryStatus Memory::write16(
    std::uint16_t address,
    std::uint16_t value) noexcept {
    auto status = write8(address, static_cast<std::uint8_t>(value >> 8U));
    if (status != MemoryStatus::ok) {
        return status;
    }
    status = write8(
        increment16(address),
        static_cast<std::uint8_t>(value & 0x00FFU));
    if (status != MemoryStatus::ok) {
        return status;
    }
    return finish(MemoryStatus::ok);
}

MemoryStatus Memory::synchronize(
    const MemoryAccessTiming &timing) noexcept {
    if (device_ == nullptr) {
        return finish(MemoryStatus::ok);
    }
    switch (device_->synchronize(timing)) {
    case DeviceAccess::handled:
    case DeviceAccess::unhandled:
        return finish(MemoryStatus::ok);
    case DeviceAccess::fault:
        return fail_device(timing.address, timing.access);
    case DeviceAccess::pause:
        return pause_device(timing.address, timing.access);
    }
    return fail_device(timing.address, timing.access);
}

MemoryStatus Memory::finish(MemoryStatus status) noexcept {
    last_status_ = status;
    if (status == MemoryStatus::ok) {
        fault_address_ = 0;
        fault_access_ = MemoryAccess::none;
    }
    return status;
}

MemoryStatus Memory::fail_device(
    std::uint16_t address,
    MemoryAccess access) noexcept {
    last_status_ = MemoryStatus::device_fault;
    fault_address_ = address;
    fault_access_ = access;
    return last_status_;
}

MemoryStatus Memory::pause_device(
    std::uint16_t address,
    MemoryAccess access) noexcept {
    last_status_ = MemoryStatus::device_paused;
    fault_address_ = address;
    fault_access_ = access;
    return last_status_;
}

Core::Core(
    Memory &memory,
    const State &state,
    SubroutineHookBoundary *hooks) noexcept
    : memory_(memory), state_(state), hooks_(hooks) {}

void Core::reset(const State &state) noexcept {
    state_ = state;
    instructions_ = 0;
    e_cycles_ = 0;
    last_status_ = Status::ok;
    last_step_ = {};
    fault_pc_ = 0;
    fault_opcode_ = 0;
    fault_postbyte_ = 0;
    current_indexed_postbyte_ = 0;
    current_stack_mask_ = 0;
    current_branch_taken_ = false;
    current_rti_entire_state_ = false;
}

std::uint16_t Core::d() const noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(state_.a) << 8U) | state_.b);
}

void Core::set_d(std::uint16_t value) noexcept {
    state_.a = static_cast<std::uint8_t>(value >> 8U);
    state_.b = static_cast<std::uint8_t>(value & 0x00FFU);
}

Status Core::fail(
    Status status,
    std::uint16_t pc,
    std::uint16_t opcode) noexcept {
    last_status_ = status;
    fault_pc_ = pc;
    fault_opcode_ = opcode;
    last_step_.status = status;
    last_step_.next_pc = state_.pc;
    return status;
}

Status Core::succeed(StepResult *result) noexcept {
    const auto cycles = current_instruction_e_cycles();
    if (cycles == 0U) {
        return fail(
            Status::unsupported_opcode,
            last_step_.pc,
            last_step_.opcode);
    }
    last_step_.e_cycles = cycles;
    e_cycles_ += cycles;
    ++instructions_;
    last_status_ = Status::ok;
    last_step_.status = Status::ok;
    last_step_.next_pc = state_.pc;
    if (result != nullptr) {
        *result = last_step_;
    }
    return Status::ok;
}

std::uint8_t Core::current_instruction_e_cycles() const noexcept {
    timing::OpcodePage page = timing::OpcodePage::base;
    auto opcode = static_cast<std::uint8_t>(last_step_.opcode & 0x00FFU);
    if ((last_step_.opcode & 0xFF00U) == 0x1000U) {
        page = timing::OpcodePage::page_2;
    } else if ((last_step_.opcode & 0xFF00U) == 0x1100U) {
        page = timing::OpcodePage::page_3;
    }
    return timing::instruction_cycles(
        page,
        opcode,
        timing::DynamicCycleInputs{
            current_indexed_postbyte_,
            current_stack_mask_,
            current_branch_taken_,
            current_rti_entire_state_,
        });
}

Status Core::synchronize_access(
    std::uint16_t address,
    MemoryAccess access,
    std::uint8_t cycles_before_end,
    std::uint8_t byte_ordinal,
    std::uint8_t byte_count) noexcept {
    const auto total = current_instruction_e_cycles();
    if (total == 0U || cycles_before_end >= total) {
        last_status_ = Status::unsupported_opcode;
        return last_status_;
    }
    const auto offset = static_cast<std::uint8_t>(
        total - cycles_before_end);
    const MemoryAccessTiming timing_event{
        instructions_,
        e_cycles_,
        e_cycles_ + offset,
        last_step_.pc,
        last_step_.opcode,
        address,
        total,
        offset,
        byte_ordinal,
        byte_count,
        access,
        TimingPoint::data_access,
    };
    const auto memory_status = memory_.synchronize(timing_event);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
    }
    return last_status_;
}

Status Core::synchronize_instruction_complete() noexcept {
    const auto total = current_instruction_e_cycles();
    if (total == 0U) {
        last_status_ = Status::unsupported_opcode;
        return last_status_;
    }
    const MemoryAccessTiming timing_event{
        instructions_,
        e_cycles_,
        e_cycles_ + total,
        last_step_.pc,
        last_step_.opcode,
        0U,
        total,
        total,
        0U,
        0U,
        MemoryAccess::none,
        TimingPoint::instruction_complete,
    };
    const auto memory_status = memory_.synchronize(timing_event);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
    }
    return last_status_;
}

Status Core::fetch8(std::uint8_t &value) noexcept {
    const auto memory_status = memory_.read8(state_.pc, value);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
        return last_status_;
    }
    state_.pc = increment16(state_.pc);
    return Status::ok;
}

Status Core::fetch16(std::uint16_t &value) noexcept {
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    auto status = fetch8(high);
    if (status != Status::ok) {
        return status;
    }
    status = fetch8(low);
    if (status != Status::ok) {
        return status;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return Status::ok;
}

Status Core::read8(std::uint16_t address, std::uint8_t &value) noexcept {
    auto status = synchronize_access(
        address,
        MemoryAccess::read,
        0U,
        0U,
        1U);
    if (status != Status::ok) {
        return status;
    }
    const auto memory_status = memory_.read8(address, value);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
    }
    return last_status_;
}

Status Core::read16(std::uint16_t address, std::uint16_t &value) noexcept {
    std::uint8_t high = 0U;
    std::uint8_t low = 0U;
    auto status = synchronize_access(
        address,
        MemoryAccess::read,
        1U,
        0U,
        2U);
    if (status != Status::ok) return status;
    auto memory_status = memory_.read8(address, high);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
        return last_status_;
    }
    const auto low_address = increment16(address);
    status = synchronize_access(
        low_address,
        MemoryAccess::read,
        0U,
        1U,
        2U);
    if (status != Status::ok) return status;
    memory_status = memory_.read8(low_address, low);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
        return last_status_;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return last_status_;
}

Status Core::write8(std::uint16_t address, std::uint8_t value) noexcept {
    auto status = synchronize_access(
        address,
        MemoryAccess::write,
        0U,
        0U,
        1U);
    if (status != Status::ok) {
        return status;
    }
    const auto memory_status = memory_.write8(address, value);
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
    }
    return last_status_;
}

Status Core::write16(std::uint16_t address, std::uint16_t value) noexcept {
    auto status = synchronize_access(
        address,
        MemoryAccess::write,
        1U,
        0U,
        2U);
    if (status != Status::ok) return status;
    auto memory_status = memory_.write8(
        address,
        static_cast<std::uint8_t>(value >> 8U));
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
        return last_status_;
    }
    const auto low_address = increment16(address);
    status = synchronize_access(
        low_address,
        MemoryAccess::write,
        0U,
        1U,
        2U);
    if (status != Status::ok) return status;
    memory_status = memory_.write8(
        low_address,
        static_cast<std::uint8_t>(value & 0x00FFU));
    if (memory_status != MemoryStatus::ok) {
        last_status_ = memory_status == MemoryStatus::device_paused
            ? Status::paused
            : Status::memory_fault;
    }
    return last_status_;
}

void Core::set_flag(std::uint8_t flag, bool enabled) noexcept {
    if (enabled) {
        state_.cc = static_cast<std::uint8_t>(state_.cc | flag);
    } else {
        state_.cc = static_cast<std::uint8_t>(
            state_.cc & static_cast<std::uint8_t>(~flag));
    }
}

void Core::set_nz8(std::uint8_t value) noexcept {
    constexpr std::uint8_t clear = kCCNegative | kCCZero | kCCOverflow;
    state_.cc = static_cast<std::uint8_t>(
        state_.cc & static_cast<std::uint8_t>(~clear));
    set_flag(kCCNegative, (value & 0x80U) != 0);
    set_flag(kCCZero, value == 0);
}

void Core::set_nz16(std::uint16_t value) noexcept {
    constexpr std::uint8_t clear = kCCNegative | kCCZero | kCCOverflow;
    state_.cc = static_cast<std::uint8_t>(
        state_.cc & static_cast<std::uint8_t>(~clear));
    set_flag(kCCNegative, (value & 0x8000U) != 0);
    set_flag(kCCZero, value == 0);
}

std::uint8_t Core::add8(
    std::uint8_t left,
    std::uint8_t right,
    std::uint8_t carry_in) noexcept {
    const std::uint16_t total = static_cast<std::uint16_t>(left) +
        static_cast<std::uint16_t>(right) + carry_in;
    const auto result = static_cast<std::uint8_t>(total & 0x00FFU);
    set_nz8(result);
    set_flag(
        kCCHalfCarry,
        static_cast<std::uint16_t>(left & 0x0FU) +
                static_cast<std::uint16_t>(right & 0x0FU) + carry_in >
            0x0FU);
    set_flag(kCCCarry, total > 0x00FFU);
    const std::uint32_t left32 = left;
    const std::uint32_t right32 = right;
    const std::uint32_t result32 = result;
    set_flag(
        kCCOverflow,
        ((~(left32 ^ right32) & (left32 ^ result32) & 0x80U) != 0));
    return result;
}

std::uint16_t Core::add16(
    std::uint16_t left,
    std::uint16_t right) noexcept {
    const std::uint32_t total = static_cast<std::uint32_t>(left) + right;
    const auto result = static_cast<std::uint16_t>(total & 0xFFFFU);
    set_nz16(result);
    set_flag(kCCCarry, total > 0xFFFFU);
    const std::uint32_t left32 = left;
    const std::uint32_t right32 = right;
    const std::uint32_t result32 = result;
    set_flag(
        kCCOverflow,
        ((~(left32 ^ right32) & (left32 ^ result32) & 0x8000U) != 0));
    return result;
}

std::uint8_t Core::subtract8(
    std::uint8_t left,
    std::uint8_t right) noexcept {
    const auto result = static_cast<std::uint8_t>(
        (static_cast<std::uint16_t>(left) - right) & 0x00FFU);
    set_nz8(result);
    set_flag(kCCCarry, right > left);
    const std::uint32_t left32 = left;
    const std::uint32_t right32 = right;
    const std::uint32_t result32 = result;
    set_flag(
        kCCOverflow,
        (((left32 ^ right32) & (left32 ^ result32) & 0x80U) != 0));
    return result;
}

std::uint16_t Core::subtract16(
    std::uint16_t left,
    std::uint16_t right) noexcept {
    const auto result = static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(left) - right) & 0xFFFFU);
    set_nz16(result);
    set_flag(kCCCarry, right > left);
    const std::uint32_t left32 = left;
    const std::uint32_t right32 = right;
    const std::uint32_t result32 = result;
    set_flag(
        kCCOverflow,
        (((left32 ^ right32) & (left32 ^ result32) & 0x8000U) != 0));
    return result;
}

void Core::compare8(std::uint8_t left, std::uint8_t right) noexcept {
    static_cast<void>(subtract8(left, right));
}

Status Core::logical_shift_right_memory(std::uint16_t address) noexcept {
    std::uint8_t old = 0;
    auto status = read8(address, old);
    if (status != Status::ok) {
        return status;
    }
    const auto value = static_cast<std::uint8_t>(old >> 1U);
    status = write8(address, value);
    if (status != Status::ok) {
        return status;
    }
    set_nz8(value);
    set_flag(kCCCarry, (old & 0x01U) != 0U);
    set_flag(kCCOverflow, (state_.cc & kCCCarry) != 0U);
    return Status::ok;
}

Status Core::rotate_right_memory(std::uint16_t address) noexcept {
    std::uint8_t old = 0;
    auto status = read8(address, old);
    if (status != Status::ok) {
        return status;
    }
    const std::uint8_t carry_in =
        (state_.cc & kCCCarry) != 0U ? 1U : 0U;
    const auto value = static_cast<std::uint8_t>(
        (static_cast<std::uint16_t>(carry_in) << 7U) | (old >> 1U));
    status = write8(address, value);
    if (status != Status::ok) {
        return status;
    }
    set_nz8(value);
    set_flag(kCCCarry, (old & 0x01U) != 0U);
    set_flag(
        kCCOverflow,
        ((state_.cc & kCCNegative) != 0U) !=
            ((state_.cc & kCCCarry) != 0U));
    return Status::ok;
}

Status Core::rotate_left_memory(std::uint16_t address) noexcept {
    std::uint8_t old = 0;
    auto status = read8(address, old);
    if (status != Status::ok) {
        return status;
    }
    const std::uint8_t carry_in =
        (state_.cc & kCCCarry) != 0 ? 1U : 0U;
    const auto value = static_cast<std::uint8_t>(
        ((static_cast<std::uint32_t>(old) << 1U) | carry_in) & 0x00FFU);
    status = write8(address, value);
    if (status != Status::ok) {
        return status;
    }
    set_nz8(value);
    set_flag(kCCCarry, (old & 0x80U) != 0);
    set_flag(
        kCCOverflow,
        ((state_.cc & kCCNegative) != 0) != ((state_.cc & kCCCarry) != 0));
    return Status::ok;
}

Status Core::decrement_memory(std::uint16_t address) noexcept {
    std::uint8_t old = 0;
    auto status = read8(address, old);
    if (status != Status::ok) {
        return status;
    }
    const auto value = static_cast<std::uint8_t>(
        (static_cast<std::uint16_t>(old) - 1U) & 0x00FFU);
    status = write8(address, value);
    if (status != Status::ok) {
        return status;
    }
    set_nz8(value);
    set_flag(kCCOverflow, old == 0x80U);
    return Status::ok;
}

Status Core::increment_memory(std::uint16_t address) noexcept {
    std::uint8_t old = 0;
    auto status = read8(address, old);
    if (status != Status::ok) {
        return status;
    }
    const auto value = static_cast<std::uint8_t>(
        (static_cast<std::uint16_t>(old) + 1U) & 0x00FFU);
    status = write8(address, value);
    if (status != Status::ok) {
        return status;
    }
    set_nz8(value);
    set_flag(kCCOverflow, old == 0x7FU);
    return Status::ok;
}

std::uint16_t &Core::stack_pointer(Stack stack) noexcept {
    return stack == Stack::system ? state_.s : state_.u;
}

Status Core::push8(Stack stack, std::uint8_t value) noexcept {
    const std::uint16_t pointer = decrement16(stack_pointer(stack));
    if (memory_.write8(pointer, value) != MemoryStatus::ok) {
        last_status_ = Status::stack_fault;
        return last_status_;
    }
    stack_pointer(stack) = pointer;
    return Status::ok;
}

Status Core::push16(Stack stack, std::uint16_t value) noexcept {
    auto status = push8(stack, static_cast<std::uint8_t>(value & 0x00FFU));
    if (status != Status::ok) {
        return status;
    }
    return push8(stack, static_cast<std::uint8_t>(value >> 8U));
}

Status Core::pull8(Stack stack, std::uint8_t &value) noexcept {
    const std::uint16_t pointer = stack_pointer(stack);
    if (memory_.read8(pointer, value) != MemoryStatus::ok) {
        last_status_ = Status::stack_fault;
        return last_status_;
    }
    stack_pointer(stack) = increment16(pointer);
    return Status::ok;
}

Status Core::pull16(Stack stack, std::uint16_t &value) noexcept {
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    auto status = pull8(stack, high);
    if (status != Status::ok) {
        return status;
    }
    status = pull8(stack, low);
    if (status != Status::ok) {
        return status;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return Status::ok;
}

Status Core::push_mask(Stack stack, std::uint8_t mask) noexcept {
    const Stack other = stack == Stack::system ? Stack::user : Stack::system;
    if ((mask & 0x80U) != 0) {
        const auto status = push16(stack, state_.pc);
        if (status != Status::ok) return status;
    }
    if ((mask & 0x40U) != 0) {
        const auto status = push16(stack, stack_pointer(other));
        if (status != Status::ok) return status;
    }
    if ((mask & 0x20U) != 0) {
        const auto status = push16(stack, state_.y);
        if (status != Status::ok) return status;
    }
    if ((mask & 0x10U) != 0) {
        const auto status = push16(stack, state_.x);
        if (status != Status::ok) return status;
    }
    if ((mask & 0x08U) != 0) {
        const auto status = push8(stack, state_.dp);
        if (status != Status::ok) return status;
    }
    if ((mask & 0x04U) != 0) {
        const auto status = push8(stack, state_.b);
        if (status != Status::ok) return status;
    }
    if ((mask & 0x02U) != 0) {
        const auto status = push8(stack, state_.a);
        if (status != Status::ok) return status;
    }
    if ((mask & 0x01U) != 0) {
        return push8(stack, state_.cc);
    }
    return Status::ok;
}

Status Core::pull_mask(Stack stack, std::uint8_t mask) noexcept {
    const Stack other = stack == Stack::system ? Stack::user : Stack::system;
    std::uint8_t byte = 0;
    std::uint16_t word = 0;
    if ((mask & 0x01U) != 0) {
        const auto status = pull8(stack, byte);
        if (status != Status::ok) return status;
        state_.cc = byte;
    }
    if ((mask & 0x02U) != 0) {
        const auto status = pull8(stack, byte);
        if (status != Status::ok) return status;
        state_.a = byte;
    }
    if ((mask & 0x04U) != 0) {
        const auto status = pull8(stack, byte);
        if (status != Status::ok) return status;
        state_.b = byte;
    }
    if ((mask & 0x08U) != 0) {
        const auto status = pull8(stack, byte);
        if (status != Status::ok) return status;
        state_.dp = byte;
    }
    if ((mask & 0x10U) != 0) {
        const auto status = pull16(stack, word);
        if (status != Status::ok) return status;
        state_.x = word;
    }
    if ((mask & 0x20U) != 0) {
        const auto status = pull16(stack, word);
        if (status != Status::ok) return status;
        state_.y = word;
    }
    if ((mask & 0x40U) != 0) {
        const auto status = pull16(stack, word);
        if (status != Status::ok) return status;
        stack_pointer(other) = word;
    }
    if ((mask & 0x80U) != 0) {
        const auto status = pull16(stack, word);
        if (status != Status::ok) return status;
        state_.pc = word;
    }
    return Status::ok;
}

std::uint16_t &Core::index_register(std::uint8_t selector) noexcept {
    switch (selector & 0x03U) {
    case 0U: return state_.x;
    case 1U: return state_.y;
    case 2U: return state_.u;
    default: return state_.s;
    }
}

Status Core::indexed_address(std::uint16_t &address) noexcept {
    std::uint8_t postbyte = 0;
    auto status = fetch8(postbyte);
    if (status != Status::ok) {
        return status;
    }
    fault_postbyte_ = postbyte;
    current_indexed_postbyte_ = postbyte;
    const std::uint8_t selector =
        static_cast<std::uint8_t>((postbyte >> 5U) & 0x03U);
    auto &selected = index_register(selector);
    std::uint16_t base = selected;

    if ((postbyte & 0x80U) == 0) {
        std::int32_t offset = postbyte & 0x1FU;
        if ((offset & 0x10) != 0) {
            offset -= 0x20;
        }
        address = add_offset(base, offset);
        return Status::ok;
    }

    const bool indirect = (postbyte & 0x10U) != 0;
    const std::uint8_t mode = postbyte & 0x0FU;
    if (indirect && (mode == 0x00U || mode == 0x02U)) {
        last_status_ = Status::unsupported_indexed_mode;
        return last_status_;
    }

    switch (mode) {
    case 0x00U:
        address = base;
        selected = increment16(base);
        break;
    case 0x01U:
        address = base;
        selected = increment16(base, 2U);
        break;
    case 0x02U:
        base = decrement16(base);
        selected = base;
        address = base;
        break;
    case 0x03U:
        base = decrement16(base, 2U);
        selected = base;
        address = base;
        break;
    case 0x04U:
        address = base;
        break;
    case 0x05U:
        address = add_offset(base, signed8(state_.b));
        break;
    case 0x06U:
        address = add_offset(base, signed8(state_.a));
        break;
    case 0x08U: {
        std::uint8_t raw = 0;
        status = fetch8(raw);
        if (status != Status::ok) return status;
        address = add_offset(base, signed8(raw));
        break;
    }
    case 0x09U: {
        std::uint16_t raw = 0;
        status = fetch16(raw);
        if (status != Status::ok) return status;
        address = add_offset(base, signed16(raw));
        break;
    }
    case 0x0BU:
        address = add_offset(base, signed16(d()));
        break;
    case 0x0CU: {
        std::uint8_t raw = 0;
        status = fetch8(raw);
        if (status != Status::ok) return status;
        address = add_offset(state_.pc, signed8(raw));
        break;
    }
    case 0x0DU: {
        std::uint16_t raw = 0;
        status = fetch16(raw);
        if (status != Status::ok) return status;
        address = add_offset(state_.pc, signed16(raw));
        break;
    }
    case 0x0FU:
        if (!indirect) {
            last_status_ = Status::unsupported_indexed_mode;
            return last_status_;
        }
        status = fetch16(address);
        if (status != Status::ok) return status;
        break;
    default:
        last_status_ = Status::unsupported_indexed_mode;
        return last_status_;
    }

    if (!indirect) {
        return Status::ok;
    }
    std::uint16_t indirect_address = 0;
    status = read16(address, indirect_address);
    if (status != Status::ok) {
        return status;
    }
    address = indirect_address;
    return Status::ok;
}

Status Core::register_value(
    std::uint8_t code,
    RegisterValue &result) noexcept {
    switch (code) {
    case 0x00U: result = {d(), 16U}; return Status::ok;
    case 0x01U: result = {state_.x, 16U}; return Status::ok;
    case 0x02U: result = {state_.y, 16U}; return Status::ok;
    case 0x03U: result = {state_.u, 16U}; return Status::ok;
    case 0x04U: result = {state_.s, 16U}; return Status::ok;
    case 0x05U: result = {state_.pc, 16U}; return Status::ok;
    case 0x08U: result = {state_.a, 8U}; return Status::ok;
    case 0x09U: result = {state_.b, 8U}; return Status::ok;
    case 0x0AU: result = {state_.cc, 8U}; return Status::ok;
    case 0x0BU: result = {state_.dp, 8U}; return Status::ok;
    default:
        last_status_ = Status::unsupported_register;
        return last_status_;
    }
}

Status Core::set_register_value(
    std::uint8_t code,
    const RegisterValue &value) noexcept {
    if (value.width == 16U) {
        switch (code) {
        case 0x00U: set_d(value.value); return Status::ok;
        case 0x01U: state_.x = value.value; return Status::ok;
        case 0x02U: state_.y = value.value; return Status::ok;
        case 0x03U: state_.u = value.value; return Status::ok;
        case 0x04U: state_.s = value.value; return Status::ok;
        case 0x05U: state_.pc = value.value; return Status::ok;
        default: break;
        }
    } else if (value.width == 8U) {
        const auto byte = static_cast<std::uint8_t>(value.value & 0x00FFU);
        switch (code) {
        case 0x08U: state_.a = byte; return Status::ok;
        case 0x09U: state_.b = byte; return Status::ok;
        case 0x0AU: state_.cc = byte; return Status::ok;
        case 0x0BU: state_.dp = byte; return Status::ok;
        default: break;
        }
    }
    RegisterValue destination{};
    const auto status = register_value(code, destination);
    if (status != Status::ok) {
        return status;
    }
    last_status_ = Status::register_width_mismatch;
    return last_status_;
}

Status Core::branch8(bool condition) noexcept {
    std::uint8_t raw = 0;
    const auto status = fetch8(raw);
    if (status != Status::ok) {
        return status;
    }
    if (condition) {
        state_.pc = add_offset(state_.pc, signed8(raw));
    }
    current_branch_taken_ = condition;
    return Status::ok;
}

bool Core::branch_condition(std::uint8_t opcode) const noexcept {
    const bool negative = (state_.cc & kCCNegative) != 0;
    const bool zero = (state_.cc & kCCZero) != 0;
    const bool overflow = (state_.cc & kCCOverflow) != 0;
    const bool carry = (state_.cc & kCCCarry) != 0;
    switch (opcode) {
    case 0x21U: return false;
    case 0x22U: return !(carry || zero);
    case 0x23U: return carry || zero;
    case 0x24U: return !carry;
    case 0x25U: return carry;
    case 0x26U: return !zero;
    case 0x27U: return zero;
    case 0x28U: return !overflow;
    case 0x29U: return overflow;
    case 0x2AU: return !negative;
    case 0x2BU: return negative;
    case 0x2CU: return negative == overflow;
    case 0x2DU: return negative != overflow;
    case 0x2EU: return !zero && negative == overflow;
    case 0x2FU: return zero || negative != overflow;
    default: return false;
    }
}

Status Core::call_target(std::uint16_t target) noexcept {
    last_step_.call_target = target;
    last_step_.has_call_target = true;
    if (hooks_ != nullptr) {
        switch (hooks_->invoke(target, *this)) {
        case HookResult::handled:
            last_step_.hooked = true;
            return Status::ok;
        case HookResult::fault:
            last_status_ = Status::hook_fault;
            return last_status_;
        case HookResult::unhandled:
            break;
        }
    }
    const auto status = push16(Stack::system, state_.pc);
    if (status != Status::ok) {
        return status;
    }
    state_.pc = target;
    return Status::ok;
}

Status Core::step_prefix10(
    std::uint16_t,
    std::uint8_t opcode) noexcept {
    if (opcode >= 0x21U && opcode <= 0x2FU) {
        std::uint16_t raw = 0;
        auto status = fetch16(raw);
        if (status != Status::ok) return status;
        const bool taken = branch_condition(opcode);
        if (taken) {
            state_.pc = add_offset(state_.pc, signed16(raw));
        }
        current_branch_taken_ = taken;
        last_step_.mnemonic = long_branch_mnemonic(opcode);
        return Status::ok;
    }

    std::uint16_t value = 0;
    std::uint16_t address = 0;
    auto status = Status::ok;
    switch (opcode) {
    case 0x83U:
        status = fetch16(value);
        if (status != Status::ok) return status;
        static_cast<void>(subtract16(d(), value));
        last_step_.mnemonic = "cmpd";
        return Status::ok;
    case 0xA3U:
        status = indexed_address(address);
        if (status != Status::ok) return status;
        status = read16(address, value);
        if (status != Status::ok) return status;
        static_cast<void>(subtract16(d(), value));
        last_step_.mnemonic = "cmpd";
        return Status::ok;
    case 0xB3U:
        status = fetch16(address);
        if (status != Status::ok) return status;
        status = read16(address, value);
        if (status != Status::ok) return status;
        static_cast<void>(subtract16(d(), value));
        last_step_.mnemonic = "cmpd";
        return Status::ok;
    case 0x8CU:
        status = fetch16(value);
        if (status != Status::ok) return status;
        static_cast<void>(subtract16(state_.y, value));
        last_step_.mnemonic = "cmpy";
        return Status::ok;
    case 0x8EU:
        status = fetch16(state_.y);
        if (status != Status::ok) return status;
        set_nz16(state_.y);
        last_step_.mnemonic = "ldy";
        return Status::ok;
    case 0xAEU:
        status = indexed_address(address);
        if (status != Status::ok) return status;
        status = read16(address, state_.y);
        if (status != Status::ok) return status;
        set_nz16(state_.y);
        last_step_.mnemonic = "ldy";
        return Status::ok;
    case 0xAFU:
        status = indexed_address(address);
        if (status != Status::ok) return status;
        status = write16(address, state_.y);
        if (status != Status::ok) return status;
        set_nz16(state_.y);
        last_step_.mnemonic = "sty";
        return Status::ok;
    case 0xBEU:
        status = fetch16(address);
        if (status != Status::ok) return status;
        status = read16(address, state_.y);
        if (status != Status::ok) return status;
        set_nz16(state_.y);
        last_step_.mnemonic = "ldy";
        return Status::ok;
    case 0xBFU:
        status = fetch16(address);
        if (status != Status::ok) return status;
        status = write16(address, state_.y);
        if (status != Status::ok) return status;
        set_nz16(state_.y);
        last_step_.mnemonic = "sty";
        return Status::ok;
    case 0xCEU:
        status = fetch16(state_.s);
        if (status != Status::ok) return status;
        set_nz16(state_.s);
        last_step_.mnemonic = "lds";
        return Status::ok;
    case 0xEEU:
        status = indexed_address(address);
        if (status != Status::ok) return status;
        status = read16(address, state_.s);
        if (status != Status::ok) return status;
        set_nz16(state_.s);
        last_step_.mnemonic = "lds";
        return Status::ok;
    case 0xEFU:
        status = indexed_address(address);
        if (status != Status::ok) return status;
        status = write16(address, state_.s);
        if (status != Status::ok) return status;
        set_nz16(state_.s);
        last_step_.mnemonic = "sts";
        return Status::ok;
    case 0xFEU:
        status = fetch16(address);
        if (status != Status::ok) return status;
        status = read16(address, state_.s);
        if (status != Status::ok) return status;
        set_nz16(state_.s);
        last_step_.mnemonic = "lds";
        return Status::ok;
    case 0xFFU:
        status = fetch16(address);
        if (status != Status::ok) return status;
        status = write16(address, state_.s);
        if (status != Status::ok) return status;
        set_nz16(state_.s);
        last_step_.mnemonic = "sts";
        return Status::ok;
    default:
        last_status_ = Status::unsupported_opcode;
        return last_status_;
    }
}

Status Core::step(StepResult *result) noexcept {
    last_status_ = Status::ok;
    fault_pc_ = 0;
    fault_opcode_ = 0;
    fault_postbyte_ = 0;
    current_indexed_postbyte_ = 0;
    current_stack_mask_ = 0;
    current_branch_taken_ = false;
    current_rti_entire_state_ = false;
    const State state_before = state_;
    const std::uint16_t pc = state_.pc;
    last_step_ = {};
    last_step_.pc = pc;
    last_step_.next_pc = pc;

    const auto fail_current =
        [this, pc, result, &state_before](Status status) noexcept {
        if (status == Status::paused) {
            state_ = state_before;
        }
        const auto failed = fail(status, pc, last_step_.opcode);
        if (result != nullptr) {
            *result = last_step_;
        }
        return failed;
    };

    std::uint8_t opcode = 0;
    auto status = fetch8(opcode);
    if (status != Status::ok) {
        return fail_current(status);
    }
    last_step_.opcode = opcode;

    std::uint8_t byte = 0;
    std::uint8_t old = 0;
    std::uint16_t word = 0;
    std::uint16_t address = 0;
    std::uint16_t target = 0;
    RegisterValue source{};
    RegisterValue destination{};

    switch (opcode) {
    case 0x10U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        last_step_.opcode = static_cast<std::uint16_t>(0x1000U | byte);
        status = step_prefix10(pc, byte);
        if (status != Status::ok) return fail_current(status);
        break;
    case 0x12U:
        last_step_.mnemonic = "nop";
        break;
    case 0x16U:
        status = fetch16(word);
        if (status != Status::ok) return fail_current(status);
        state_.pc = add_offset(state_.pc, signed16(word));
        last_step_.mnemonic = "lbra";
        break;
    case 0x17U:
        status = fetch16(word);
        if (status != Status::ok) return fail_current(status);
        target = add_offset(state_.pc, signed16(word));
        status = call_target(target);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "lbsr";
        break;
    case 0x1AU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.cc = static_cast<std::uint8_t>(state_.cc | byte);
        last_step_.mnemonic = "orcc";
        break;
    case 0x1CU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.cc = static_cast<std::uint8_t>(state_.cc & byte);
        last_step_.mnemonic = "andcc";
        break;
    case 0x1DU:
        state_.a = (state_.b & 0x80U) != 0 ? 0xFFU : 0x00U;
        set_nz16(d());
        last_step_.mnemonic = "sex";
        break;
    case 0x1EU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        status = register_value(static_cast<std::uint8_t>(byte >> 4U), source);
        if (status != Status::ok) return fail_current(status);
        status = register_value(
            static_cast<std::uint8_t>(byte & 0x0FU), destination);
        if (status != Status::ok) return fail_current(status);
        if (source.width != destination.width) {
            return fail_current(Status::register_width_mismatch);
        }
        status = set_register_value(
            static_cast<std::uint8_t>(byte >> 4U), destination);
        if (status != Status::ok) return fail_current(status);
        status = set_register_value(
            static_cast<std::uint8_t>(byte & 0x0FU), source);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "exg";
        break;
    case 0x1FU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        status = register_value(static_cast<std::uint8_t>(byte >> 4U), source);
        if (status != Status::ok) return fail_current(status);
        status = set_register_value(
            static_cast<std::uint8_t>(byte & 0x0FU), source);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "tfr";
        break;
    case 0x20U:
        status = branch8(true);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "bra";
        break;
    case 0x21U:
    case 0x22U:
    case 0x23U:
    case 0x24U:
    case 0x25U:
    case 0x26U:
    case 0x27U:
    case 0x28U:
    case 0x29U:
    case 0x2AU:
    case 0x2BU:
    case 0x2CU:
    case 0x2DU:
    case 0x2EU:
    case 0x2FU:
        status = branch8(branch_condition(opcode));
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = branch_mnemonic(opcode);
        break;
    case 0x30U:
    case 0x31U:
    case 0x32U:
    case 0x33U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        switch (opcode) {
        case 0x30U:
            state_.x = address;
            set_flag(kCCZero, address == 0);
            last_step_.mnemonic = "leax";
            break;
        case 0x31U:
            state_.y = address;
            set_flag(kCCZero, address == 0);
            last_step_.mnemonic = "leay";
            break;
        case 0x32U:
            state_.s = address;
            last_step_.mnemonic = "leas";
            break;
        default:
            state_.u = address;
            last_step_.mnemonic = "leau";
            break;
        }
        break;
    case 0x34U:
    case 0x36U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        current_stack_mask_ = byte;
        status = push_mask(
            opcode == 0x34U ? Stack::system : Stack::user,
            byte);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = opcode == 0x34U ? "pshs" : "pshu";
        break;
    case 0x35U:
    case 0x37U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        current_stack_mask_ = byte;
        status = pull_mask(
            opcode == 0x35U ? Stack::system : Stack::user,
            byte);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = opcode == 0x35U ? "puls" : "pulu";
        break;
    case 0x39U:
        status = pull16(Stack::system, state_.pc);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "rts";
        break;
    case 0x3AU:
        state_.x = static_cast<std::uint16_t>(
            (static_cast<std::uint32_t>(state_.x) + state_.b) & 0xFFFFU);
        last_step_.mnemonic = "abx";
        break;
    case 0x3BU:
        // RTI always restores the stacked CC and PC. IRQ/NMI/SWI frames have
        // E set in the stacked CC and therefore restore the entire register
        // file; a fast-interrupt frame has E clear and restores only CC/PC.
        // Capture E from the frame (rather than the pre-RTI live CC) so the
        // cycle oracle selects the documented 6E/15E form exactly.
        status = pull8(Stack::system, byte);
        if (status != Status::ok) return fail_current(status);
        state_.cc = byte;
        current_rti_entire_state_ =
            (state_.cc & kCCEntire) != 0U;
        if (current_rti_entire_state_) {
            status = pull_mask(Stack::system, 0xFEU);
        } else {
            status = pull16(Stack::system, state_.pc);
        }
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "rti";
        break;
    case 0x3DU:
        word = static_cast<std::uint16_t>(state_.a) * state_.b;
        set_d(word);
        set_flag(kCCZero, word == 0);
        set_flag(kCCCarry, (word & 0x0080U) != 0);
        last_step_.mnemonic = "mul";
        break;
    case 0x40U:
        state_.a = subtract8(0U, state_.a);
        last_step_.mnemonic = "nega";
        break;
    case 0x43U:
        state_.a = static_cast<std::uint8_t>(~state_.a);
        set_nz8(state_.a);
        set_flag(kCCCarry, true);
        last_step_.mnemonic = "coma";
        break;
    case 0x44U:
        old = state_.a;
        state_.a = static_cast<std::uint8_t>(old >> 1U);
        set_nz8(state_.a);
        set_flag(kCCCarry, (old & 0x01U) != 0);
        set_flag(kCCOverflow, (state_.cc & kCCCarry) != 0);
        last_step_.mnemonic = "lsra";
        break;
    case 0x46U:
        old = state_.a;
        byte = (state_.cc & kCCCarry) != 0 ? 1U : 0U;
        state_.a = static_cast<std::uint8_t>(
            (static_cast<std::uint16_t>(byte) << 7U) | (old >> 1U));
        set_nz8(state_.a);
        set_flag(kCCCarry, (old & 0x01U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "rora";
        break;
    case 0x47U:
        old = state_.a;
        state_.a = static_cast<std::uint8_t>(
            (old & 0x80U) | (old >> 1U));
        set_nz8(state_.a);
        set_flag(kCCCarry, (old & 0x01U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "asra";
        break;
    case 0x48U:
        old = state_.a;
        state_.a = static_cast<std::uint8_t>(
            (static_cast<std::uint32_t>(old) << 1U) & 0x00FFU);
        set_nz8(state_.a);
        set_flag(kCCCarry, (old & 0x80U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "asla";
        break;
    case 0x49U:
        old = state_.a;
        byte = (state_.cc & kCCCarry) != 0 ? 1U : 0U;
        state_.a = static_cast<std::uint8_t>(
            ((static_cast<std::uint32_t>(old) << 1U) | byte) & 0x00FFU);
        set_nz8(state_.a);
        set_flag(kCCCarry, (old & 0x80U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "rola";
        break;
    case 0x4AU:
        old = state_.a;
        state_.a = static_cast<std::uint8_t>(
            (static_cast<std::uint16_t>(old) - 1U) & 0x00FFU);
        set_nz8(state_.a);
        set_flag(kCCOverflow, old == 0x80U);
        last_step_.mnemonic = "deca";
        break;
    case 0x4CU:
        old = state_.a;
        state_.a = static_cast<std::uint8_t>(
            (static_cast<std::uint16_t>(old) + 1U) & 0x00FFU);
        set_nz8(state_.a);
        set_flag(kCCOverflow, old == 0x7FU);
        last_step_.mnemonic = "inca";
        break;
    case 0x4DU:
        set_nz8(state_.a);
        last_step_.mnemonic = "tsta";
        break;
    case 0x4FU: {
        constexpr std::uint8_t clear = kCCNegative | kCCOverflow | kCCCarry;
        state_.a = 0;
        state_.cc = static_cast<std::uint8_t>(
            state_.cc & static_cast<std::uint8_t>(~clear));
        state_.cc = static_cast<std::uint8_t>(state_.cc | kCCZero);
        last_step_.mnemonic = "clra";
        break;
    }
    case 0x50U:
        state_.b = subtract8(0U, state_.b);
        last_step_.mnemonic = "negb";
        break;
    case 0x53U:
        state_.b = static_cast<std::uint8_t>(~state_.b);
        set_nz8(state_.b);
        set_flag(kCCCarry, true);
        last_step_.mnemonic = "comb";
        break;
    case 0x54U:
        old = state_.b;
        state_.b = static_cast<std::uint8_t>(old >> 1U);
        set_nz8(state_.b);
        set_flag(kCCCarry, (old & 0x01U) != 0);
        set_flag(kCCOverflow, (state_.cc & kCCCarry) != 0);
        last_step_.mnemonic = "lsrb";
        break;
    case 0x56U:
        old = state_.b;
        byte = (state_.cc & kCCCarry) != 0 ? 1U : 0U;
        state_.b = static_cast<std::uint8_t>(
            (static_cast<std::uint16_t>(byte) << 7U) | (old >> 1U));
        set_nz8(state_.b);
        set_flag(kCCCarry, (old & 0x01U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "rorb";
        break;
    case 0x57U:
        old = state_.b;
        state_.b = static_cast<std::uint8_t>(
            (old & 0x80U) | (old >> 1U));
        set_nz8(state_.b);
        set_flag(kCCCarry, (old & 0x01U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "asrb";
        break;
    case 0x58U:
        old = state_.b;
        state_.b = static_cast<std::uint8_t>(
            (static_cast<std::uint32_t>(old) << 1U) & 0x00FFU);
        set_nz8(state_.b);
        set_flag(kCCCarry, (old & 0x80U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "aslb";
        break;
    case 0x59U:
        old = state_.b;
        byte = (state_.cc & kCCCarry) != 0 ? 1U : 0U;
        state_.b = static_cast<std::uint8_t>(
            ((static_cast<std::uint32_t>(old) << 1U) | byte) & 0x00FFU);
        set_nz8(state_.b);
        set_flag(kCCCarry, (old & 0x80U) != 0);
        set_flag(
            kCCOverflow,
            ((state_.cc & kCCNegative) != 0) !=
                ((state_.cc & kCCCarry) != 0));
        last_step_.mnemonic = "rolb";
        break;
    case 0x5AU:
        old = state_.b;
        state_.b = static_cast<std::uint8_t>(
            (static_cast<std::uint16_t>(old) - 1U) & 0x00FFU);
        set_nz8(state_.b);
        set_flag(kCCOverflow, old == 0x80U);
        last_step_.mnemonic = "decb";
        break;
    case 0x5CU:
        old = state_.b;
        state_.b = static_cast<std::uint8_t>(
            (static_cast<std::uint16_t>(old) + 1U) & 0x00FFU);
        set_nz8(state_.b);
        set_flag(kCCOverflow, old == 0x7FU);
        last_step_.mnemonic = "incb";
        break;
    case 0x5DU:
        set_nz8(state_.b);
        last_step_.mnemonic = "tstb";
        break;
    case 0x5FU: {
        constexpr std::uint8_t clear = kCCNegative | kCCOverflow | kCCCarry;
        state_.b = 0;
        state_.cc = static_cast<std::uint8_t>(
            state_.cc & static_cast<std::uint8_t>(~clear));
        state_.cc = static_cast<std::uint8_t>(state_.cc | kCCZero);
        last_step_.mnemonic = "clrb";
        break;
    }
    case 0x64U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = logical_shift_right_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "lsr";
        break;
    case 0x66U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = rotate_right_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "ror";
        break;
    case 0x69U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = rotate_left_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "rol";
        break;
    case 0x6AU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = decrement_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "dec";
        break;
    case 0x6CU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = increment_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "inc";
        break;
    case 0x6DU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(byte);
        last_step_.mnemonic = "tst";
        break;
    case 0x6EU:
        status = indexed_address(target);
        if (status != Status::ok) return fail_current(status);
        state_.pc = target;
        last_step_.mnemonic = "jmp";
        break;
    case 0x6FU: {
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = write8(address, 0);
        if (status != Status::ok) return fail_current(status);
        constexpr std::uint8_t clear = kCCNegative | kCCOverflow | kCCCarry;
        state_.cc = static_cast<std::uint8_t>(
            state_.cc & static_cast<std::uint8_t>(~clear));
        state_.cc = static_cast<std::uint8_t>(state_.cc | kCCZero);
        last_step_.mnemonic = "clr";
        break;
    }
    case 0x73U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        byte = static_cast<std::uint8_t>(~byte);
        status = write8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(byte);
        set_flag(kCCOverflow, false);
        set_flag(kCCCarry, true);
        last_step_.mnemonic = "com";
        break;
    case 0x79U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = rotate_left_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "rol";
        break;
    case 0x7CU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = increment_memory(address);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "inc";
        break;
    case 0x7DU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(byte);
        last_step_.mnemonic = "tst";
        break;
    case 0x7EU:
        status = fetch16(target);
        if (status != Status::ok) return fail_current(status);
        state_.pc = target;
        last_step_.mnemonic = "jmp";
        break;
    case 0x7FU: {
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = write8(address, 0);
        if (status != Status::ok) return fail_current(status);
        constexpr std::uint8_t clear = kCCNegative | kCCOverflow | kCCCarry;
        state_.cc = static_cast<std::uint8_t>(
            state_.cc & static_cast<std::uint8_t>(~clear));
        state_.cc = static_cast<std::uint8_t>(state_.cc | kCCZero);
        last_step_.mnemonic = "clr";
        break;
    }
    case 0x80U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = subtract8(state_.a, byte);
        last_step_.mnemonic = "suba";
        break;
    case 0x81U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        compare8(state_.a, byte);
        last_step_.mnemonic = "cmpa";
        break;
    case 0x83U:
        status = fetch16(word);
        if (status != Status::ok) return fail_current(status);
        set_d(subtract16(d(), word));
        last_step_.mnemonic = "subd";
        break;
    case 0x84U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a & byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "anda";
        break;
    case 0x85U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(static_cast<std::uint8_t>(state_.a & byte));
        last_step_.mnemonic = "bita";
        break;
    case 0x86U:
        status = fetch8(state_.a);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.a);
        last_step_.mnemonic = "lda";
        break;
    case 0x89U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = add8(
            state_.a,
            byte,
            (state_.cc & kCCCarry) != 0 ? 1U : 0U);
        last_step_.mnemonic = "adca";
        break;
    case 0x8AU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a | byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "ora";
        break;
    case 0x8CU:
        status = fetch16(word);
        if (status != Status::ok) return fail_current(status);
        static_cast<void>(subtract16(state_.x, word));
        last_step_.mnemonic = "cmpx";
        break;
    case 0x8DU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        target = add_offset(state_.pc, signed8(byte));
        status = call_target(target);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "bsr";
        break;
    case 0x8EU:
        status = fetch16(state_.x);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.x);
        last_step_.mnemonic = "ldx";
        break;
    case 0xA0U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = subtract8(state_.a, byte);
        last_step_.mnemonic = "suba";
        break;
    case 0xA1U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        compare8(state_.a, byte);
        last_step_.mnemonic = "cmpa";
        break;
    case 0xA3U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        set_d(subtract16(d(), word));
        last_step_.mnemonic = "subd";
        break;
    case 0xA4U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a & byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "anda";
        break;
    case 0xA5U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(static_cast<std::uint8_t>(state_.a & byte));
        last_step_.mnemonic = "bita";
        break;
    case 0xA6U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, state_.a);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.a);
        last_step_.mnemonic = "lda";
        break;
    case 0xA7U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = write8(address, state_.a);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.a);
        last_step_.mnemonic = "sta";
        break;
    case 0xA8U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a ^ byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "eora";
        break;
    case 0xAAU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a | byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "ora";
        break;
    case 0xACU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        static_cast<void>(subtract16(state_.x, word));
        last_step_.mnemonic = "cmpx";
        break;
    case 0xADU:
        status = indexed_address(target);
        if (status != Status::ok) return fail_current(status);
        status = call_target(target);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "jsr";
        break;
    case 0xAEU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, state_.x);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.x);
        last_step_.mnemonic = "ldx";
        break;
    case 0xAFU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = write16(address, state_.x);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.x);
        last_step_.mnemonic = "stx";
        break;
    case 0xB1U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        compare8(state_.a, byte);
        last_step_.mnemonic = "cmpa";
        break;
    case 0xB3U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        set_d(subtract16(d(), word));
        last_step_.mnemonic = "subd";
        break;
    case 0xB4U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a & byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "anda";
        break;
    case 0xB5U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(static_cast<std::uint8_t>(state_.a & byte));
        last_step_.mnemonic = "bita";
        break;
    case 0xB6U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, state_.a);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.a);
        last_step_.mnemonic = "lda";
        break;
    case 0xB7U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = write8(address, state_.a);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.a);
        last_step_.mnemonic = "sta";
        break;
    case 0xB8U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.a = static_cast<std::uint8_t>(state_.a ^ byte);
        set_nz8(state_.a);
        last_step_.mnemonic = "eora";
        break;
    case 0xBDU:
        status = fetch16(target);
        if (status != Status::ok) return fail_current(status);
        status = call_target(target);
        if (status != Status::ok) return fail_current(status);
        last_step_.mnemonic = "jsr";
        break;
    case 0xBEU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, state_.x);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.x);
        last_step_.mnemonic = "ldx";
        break;
    case 0xBFU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = write16(address, state_.x);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.x);
        last_step_.mnemonic = "stx";
        break;
    case 0xC0U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = subtract8(state_.b, byte);
        last_step_.mnemonic = "subb";
        break;
    case 0xC1U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        compare8(state_.b, byte);
        last_step_.mnemonic = "cmpb";
        break;
    case 0xC3U:
        status = fetch16(word);
        if (status != Status::ok) return fail_current(status);
        set_d(add16(d(), word));
        last_step_.mnemonic = "addd";
        break;
    case 0xC4U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = static_cast<std::uint8_t>(state_.b & byte);
        set_nz8(state_.b);
        last_step_.mnemonic = "andb";
        break;
    case 0xC5U:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(static_cast<std::uint8_t>(state_.b & byte));
        last_step_.mnemonic = "bitb";
        break;
    case 0xC6U:
        status = fetch8(state_.b);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.b);
        last_step_.mnemonic = "ldb";
        break;
    case 0xCAU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = static_cast<std::uint8_t>(state_.b | byte);
        set_nz8(state_.b);
        last_step_.mnemonic = "orb";
        break;
    case 0xCBU:
        status = fetch8(byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = add8(state_.b, byte);
        last_step_.mnemonic = "addb";
        break;
    case 0xCCU:
        status = fetch16(word);
        if (status != Status::ok) return fail_current(status);
        set_d(word);
        set_nz16(word);
        last_step_.mnemonic = "ldd";
        break;
    case 0xCEU:
        status = fetch16(state_.u);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.u);
        last_step_.mnemonic = "ldu";
        break;
    case 0xE0U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = subtract8(state_.b, byte);
        last_step_.mnemonic = "subb";
        break;
    case 0xE3U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        set_d(add16(d(), word));
        last_step_.mnemonic = "addd";
        break;
    case 0xE4U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = static_cast<std::uint8_t>(state_.b & byte);
        set_nz8(state_.b);
        last_step_.mnemonic = "andb";
        break;
    case 0xE5U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(static_cast<std::uint8_t>(state_.b & byte));
        last_step_.mnemonic = "bitb";
        break;
    case 0xE6U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, state_.b);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.b);
        last_step_.mnemonic = "ldb";
        break;
    case 0xE7U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = write8(address, state_.b);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.b);
        last_step_.mnemonic = "stb";
        break;
    case 0xE8U:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = static_cast<std::uint8_t>(state_.b ^ byte);
        set_nz8(state_.b);
        last_step_.mnemonic = "eorb";
        break;
    case 0xEAU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = static_cast<std::uint8_t>(state_.b | byte);
        set_nz8(state_.b);
        last_step_.mnemonic = "orb";
        break;
    case 0xEBU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = add8(state_.b, byte);
        last_step_.mnemonic = "addb";
        break;
    case 0xECU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        set_d(word);
        set_nz16(word);
        last_step_.mnemonic = "ldd";
        break;
    case 0xEDU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = write16(address, d());
        if (status != Status::ok) return fail_current(status);
        set_nz16(d());
        last_step_.mnemonic = "std";
        break;
    case 0xEEU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, state_.u);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.u);
        last_step_.mnemonic = "ldu";
        break;
    case 0xEFU:
        status = indexed_address(address);
        if (status != Status::ok) return fail_current(status);
        status = write16(address, state_.u);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.u);
        last_step_.mnemonic = "stu";
        break;
    case 0xF0U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = subtract8(state_.b, byte);
        last_step_.mnemonic = "subb";
        break;
    case 0xF1U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        compare8(state_.b, byte);
        last_step_.mnemonic = "cmpb";
        break;
    case 0xF3U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        set_d(add16(d(), word));
        last_step_.mnemonic = "addd";
        break;
    case 0xF4U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = static_cast<std::uint8_t>(state_.b & byte);
        set_nz8(state_.b);
        last_step_.mnemonic = "andb";
        break;
    case 0xF5U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        set_nz8(static_cast<std::uint8_t>(state_.b & byte));
        last_step_.mnemonic = "bitb";
        break;
    case 0xF6U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, state_.b);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.b);
        last_step_.mnemonic = "ldb";
        break;
    case 0xF7U:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = write8(address, state_.b);
        if (status != Status::ok) return fail_current(status);
        set_nz8(state_.b);
        last_step_.mnemonic = "stb";
        break;
    case 0xFBU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read8(address, byte);
        if (status != Status::ok) return fail_current(status);
        state_.b = add8(state_.b, byte);
        last_step_.mnemonic = "addb";
        break;
    case 0xFCU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, word);
        if (status != Status::ok) return fail_current(status);
        set_d(word);
        set_nz16(word);
        last_step_.mnemonic = "ldd";
        break;
    case 0xFDU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = write16(address, d());
        if (status != Status::ok) return fail_current(status);
        set_nz16(d());
        last_step_.mnemonic = "std";
        break;
    case 0xFEU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = read16(address, state_.u);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.u);
        last_step_.mnemonic = "ldu";
        break;
    case 0xFFU:
        status = fetch16(address);
        if (status != Status::ok) return fail_current(status);
        status = write16(address, state_.u);
        if (status != Status::ok) return fail_current(status);
        set_nz16(state_.u);
        last_step_.mnemonic = "stu";
        break;
    default:
        return fail_current(Status::unsupported_opcode);
    }

    status = synchronize_instruction_complete();
    if (status != Status::ok) return fail_current(status);
    return succeed(result);
}

RunResult Core::run(
    std::uint16_t stop_pc,
    std::uint64_t max_instructions,
    const bool *pause_requested) noexcept {
    RunResult result{};
    result.start_pc = state_.pc;
    result.stop_pc = stop_pc;
    const std::uint64_t start_instructions = instructions_;
    const std::uint64_t start_e_cycles = e_cycles_;
    if (max_instructions == 0) {
        result.status = Status::invalid_argument;
        last_status_ = result.status;
        return result;
    }
    while (state_.pc != stop_pc) {
        if (pause_requested != nullptr && *pause_requested) {
            result.status = Status::ok;
            result.instructions = instructions_ - start_instructions;
            result.e_cycles = e_cycles_ - start_e_cycles;
            result.paused = true;
            last_status_ = Status::ok;
            return result;
        }
        if (instructions_ - start_instructions >= max_instructions) {
            result.status = Status::budget_exhausted;
            result.instructions = instructions_ - start_instructions;
            result.e_cycles = e_cycles_ - start_e_cycles;
            last_status_ = result.status;
            return result;
        }
        const auto status = step();
        if (status != Status::ok) {
            result.status = status;
            result.instructions = instructions_ - start_instructions;
            result.e_cycles = e_cycles_ - start_e_cycles;
            return result;
        }
    }
    result.status = Status::ok;
    result.instructions = instructions_ - start_instructions;
    result.e_cycles = e_cycles_ - start_e_cycles;
    last_status_ = Status::ok;
    return result;
}

RunResult Core::call(
    std::uint16_t entry,
    std::uint16_t return_pc,
    std::uint64_t max_instructions,
    const bool *pause_requested) noexcept {
    if (max_instructions == 0) {
        last_status_ = Status::invalid_argument;
        return {last_status_, state_.pc, return_pc, 0, 0, false};
    }
    const auto status = push16(Stack::system, return_pc);
    if (status != Status::ok) {
        return {status, state_.pc, return_pc, 0, 0, false};
    }
    state_.pc = entry;
    return run(return_pc, max_instructions, pause_requested);
}

const char *memory_status_message(MemoryStatus status) noexcept {
    switch (status) {
    case MemoryStatus::ok: return "ok";
    case MemoryStatus::invalid_argument: return "invalid memory argument";
    case MemoryStatus::range_error: return "memory load crosses 64K boundary";
    case MemoryStatus::device_fault: return "memory device fault";
    case MemoryStatus::device_paused: return "memory device requested a pause";
    }
    return "unknown M6809 memory status";
}

const char *status_message(Status status) noexcept {
    switch (status) {
    case Status::ok: return "ok";
    case Status::invalid_argument: return "invalid argument";
    case Status::unsupported_opcode: return "unsupported opcode";
    case Status::unsupported_indexed_mode: return "unsupported indexed mode";
    case Status::unsupported_register: return "unsupported transfer register";
    case Status::register_width_mismatch: return "register width mismatch";
    case Status::memory_fault: return "memory access fault";
    case Status::stack_fault: return "stack access fault";
    case Status::hook_fault: return "subroutine hook fault";
    case Status::budget_exhausted: return "instruction budget exhausted";
    case Status::paused: return "execution paused by memory device";
    }
    return "unknown M6809 status";
}

}  // namespace h3000::m6809
