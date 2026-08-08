#include "tms32010_core.hpp"

#include <algorithm>
#include <cstring>
#include <cstdint>
#include <limits>

namespace h3000::tms32010 {
namespace {

std::int16_t signed16(std::uint16_t value) noexcept {
    std::int16_t out;
    std::memcpy(&out, &value, sizeof(out));
    return out;
}

std::int32_t signed32(std::uint32_t value) noexcept {
    std::int32_t out;
    std::memcpy(&out, &value, sizeof(out));
    return out;
}

std::uint32_t saturated_add(
    std::uint32_t left,
    std::uint32_t right,
    bool ovm,
    bool &overflow_latch) noexcept {
    const std::int64_t result = static_cast<std::int64_t>(signed32(left)) +
        static_cast<std::int64_t>(signed32(right));
    const bool overflow =
        result < std::numeric_limits<std::int32_t>::min() ||
        result > std::numeric_limits<std::int32_t>::max();
    overflow_latch = overflow_latch || overflow;
    if (overflow && ovm) {
        return result < 0 ? 0x80000000U : 0x7FFFFFFFU;
    }
    return static_cast<std::uint32_t>(result);
}

std::uint32_t saturated_subtract(
    std::uint32_t left,
    std::uint32_t right,
    bool ovm,
    bool &overflow_latch) noexcept {
    const std::int64_t result = static_cast<std::int64_t>(signed32(left)) -
        static_cast<std::int64_t>(signed32(right));
    const bool overflow =
        result < std::numeric_limits<std::int32_t>::min() ||
        result > std::numeric_limits<std::int32_t>::max();
    overflow_latch = overflow_latch || overflow;
    if (overflow && ovm) {
        return result < 0 ? 0x80000000U : 0x7FFFFFFFU;
    }
    return static_cast<std::uint32_t>(result);
}

std::uint32_t multiply16(std::uint16_t left, std::uint16_t right) noexcept {
    if (left == 0x8000U && right == 0x8000U) {
        return 0xC0000000U;
    }
    return static_cast<std::uint32_t>(
        static_cast<std::int32_t>(signed16(left)) *
        static_cast<std::int32_t>(signed16(right)));
}

std::int16_t signed13(std::uint16_t value) noexcept {
    const std::uint16_t raw = value & 0x1FFFU;
    return static_cast<std::int16_t>(
        (raw & 0x1000U) != 0 ? raw | 0xE000U : raw);
}

bool valid_branch_target(std::uint16_t word) noexcept {
    return (word & 0xF000U) == 0;
}

std::uint16_t physical_data_address(std::uint16_t logical) noexcept {
    // The TMS32010/C10 has a 128-word page 0 and a 16-word page 1.  Its
    // eight-bit logical data address therefore selects page 1 with bit 7,
    // while only bits 3..0 select one of its physical cells.  H3000 ROM code
    // relies on the resulting $80-$FF mirrors at both $FD (SST direct) and
    // $FF (an indirect MPY *- / MPY *+ boundary pair).
    return logical < 0x80U
        ? logical
        : static_cast<std::uint16_t>(0x80U | (logical & 0x0FU));
}

}  // namespace

void Core::configure(int pel, PortBus *ports) noexcept {
    pel_ = pel;
    ports_ = ports;
}

void Core::clear_program() noexcept {
    program_.fill(0);
    program_initialized_.fill(false);
    program_read_only_.fill(false);
}

Status Core::load_program(
    std::uint16_t origin,
    const std::uint16_t *words,
    std::size_t word_count,
    bool overwrite) noexcept {
    const std::size_t start = origin;
    if (words == nullptr || word_count == 0 || start >= program_.size() ||
        word_count > program_.size() - start) {
        return fail(Status::invalid_argument);
    }
    for (std::size_t index = 0; index < word_count; ++index) {
        if (program_read_only_[start + index]) {
            return fail(Status::invalid_argument);
        }
    }
    if (!overwrite) {
        for (std::size_t index = 0; index < word_count; ++index) {
            if (program_initialized_[start + index]) {
                return fail(Status::invalid_argument);
            }
        }
    }
    std::copy(words, words + word_count, program_.begin() + start);
    std::fill(
        program_initialized_.begin() + start,
        program_initialized_.begin() + start + word_count,
        true);
    last_status_ = Status::ok;
    return Status::ok;
}

Status Core::set_program_read_only(
    std::uint16_t origin,
    std::size_t word_count,
    bool read_only) noexcept {
    const std::size_t start = origin;
    if (word_count == 0U || start >= program_read_only_.size() ||
        word_count > program_read_only_.size() - start) {
        return fail(Status::invalid_argument);
    }
    std::fill(
        program_read_only_.begin() + start,
        program_read_only_.begin() + start + word_count,
        read_only);
    last_status_ = Status::ok;
    return Status::ok;
}

void Core::reset(
    const State &state,
    const std::array<std::uint16_t, kDataWords> &data,
    std::uint64_t cycle_origin) noexcept {
    state_ = state;
    state_.pc &= 0x0FFFU;
    state_.arp &= 1U;
    state_.dp &= 1U;
    state_.stack_size = std::min<std::uint8_t>(state_.stack_size, 4U);
    for (auto &address : state_.stack) {
        address &= 0x0FFFU;
    }
    data_ = data;
    cycles_ = cycle_origin;
    instructions_ = 0;
    bio_high_ = true;
    int_high_ = true;
    int_latched_ = false;
    interrupt_defer_ = false;
    program_fault_address_ = 0U;
    program_fault_address_known_ = false;
    last_status_ = Status::ok;
}

void Core::set_bio(bool high) noexcept {
    bio_high_ = high;
}

void Core::set_interrupt(bool high) noexcept {
    if (int_high_ && !high) {
        int_latched_ = true;
    }
    int_high_ = high;
}

bool Core::interrupt_ready() const noexcept {
    return (int_latched_ || !int_high_) && !state_.intm && !interrupt_defer_;
}

Status Core::service_interrupt() noexcept {
    if (!interrupt_ready()) {
        last_status_ = Status::ok;
        return Status::ok;
    }
    if (!push(state_.pc)) {
        return last_status_;
    }
    state_.pc = 0x0002;
    state_.intm = true;
    int_latched_ = false;
    interrupt_defer_ = false;
    ++cycles_;
    last_status_ = Status::ok;
    return Status::ok;
}

Status Core::fail(Status status) noexcept {
    last_status_ = status;
    return status;
}

bool Core::fetch(std::uint16_t address, std::uint16_t &word) noexcept {
    address &= 0x0FFFU;
    if (!program_initialized_[address]) {
        program_fault_address_ = address;
        program_fault_address_known_ = true;
        fail(Status::uninitialized_program);
        return false;
    }
    word = program_[address];
    return true;
}

std::uint16_t &Core::ar(int index) noexcept {
    return index == 0 ? state_.ar0 : state_.ar1;
}

bool Core::operand_address(
    std::uint8_t low,
    OperandAddress &result) noexcept {
    if ((low & 0x80U) == 0) {
        result.logical = static_cast<std::uint16_t>(
            (static_cast<unsigned>(state_.dp) << 7U) | (low & 0x7FU));
        result.old_arp = -1;
    } else {
        result.old_arp = state_.arp;
        result.logical = static_cast<std::uint16_t>(ar(state_.arp) & 0x00FFU);
    }
    result.address = physical_data_address(result.logical);
    return true;
}

// Both integers are kept adjacent because they mirror one decoded addressing
// operand; call sites always pass (raw operand, captured ARP).
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
void Core::finish_addressing(
    std::uint8_t low,
    int old_arp,
    bool suppress_post) noexcept {
    if ((low & 0x80U) == 0) {
        return;
    }
    if (!suppress_post) {
        const int post = (low & 0x20U) != 0 ? 1 :
            (low & 0x10U) != 0 ? -1 : 0;
        if (post != 0) {
            const std::uint16_t old = ar(old_arp);
            ar(old_arp) = static_cast<std::uint16_t>(
                (old & 0xFE00U) | ((static_cast<int>(old) + post) & 0x01FF));
        }
    }
    if ((low & 0x08U) == 0) {
        state_.arp = low & 1U;
    }
}
// NOLINTEND(bugprone-easily-swappable-parameters)

bool Core::read_operand(std::uint8_t low, std::uint16_t &value) noexcept {
    OperandAddress address{};
    if (!operand_address(low, address)) {
        return false;
    }
    value = data_[address.address];
    finish_addressing(low, address.old_arp);
    return true;
}

// The argument order follows read_operand(low, value) at every call site.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
bool Core::write_operand(std::uint8_t low, std::uint16_t value) noexcept {
    OperandAddress address{};
    if (!operand_address(low, address)) {
        return false;
    }
    data_[address.address] = value;
    finish_addressing(low, address.old_arp);
    return true;
}

bool Core::write_data(std::uint16_t address, std::uint16_t value) noexcept {
    if (address > 0x00FFU) {
        fail(Status::data_address_fault);
        return false;
    }
    data_[physical_data_address(address)] = value;
    return true;
}

bool Core::push(std::uint16_t value) noexcept {
    value &= 0x0FFFU;
    if (state_.stack_size == state_.stack.size()) {
        for (std::size_t index = 1; index < state_.stack.size(); ++index) {
            state_.stack[index - 1] = state_.stack[index];
        }
        state_.stack.back() = value;
        return true;
    }
    state_.stack[state_.stack_size++] = value;
    return true;
}

bool Core::pop(std::uint16_t &value) noexcept {
    if (state_.stack_size == 0) {
        fail(Status::stack_underflow);
        return false;
    }
    value = state_.stack[--state_.stack_size];
    return true;
}

void Core::use_table_stack_level() noexcept {
    // TBLR/TBLW temporarily push PC and then pop it again.  The visible top
    // entries are unchanged, but TI documents that a full four-level stack
    // loses its oldest entry.  Preserve the logical depth while reproducing
    // that physical-stack side effect.
    if (state_.stack_size == state_.stack.size()) {
        state_.stack[0] = state_.stack[1];
    }
}

void Core::add(std::uint32_t value) noexcept {
    state_.acc = saturated_add(state_.acc, value, state_.ovm, state_.ov);
}

void Core::subtract(std::uint32_t value) noexcept {
    state_.acc = saturated_subtract(state_.acc, value, state_.ovm, state_.ov);
}

void Core::absolute() noexcept {
    const std::int32_t value = signed32(state_.acc);
    if (value >= 0) {
        return;
    }
    if (value == std::numeric_limits<std::int32_t>::min()) {
        state_.ov = true;
        if (state_.ovm) {
            state_.acc = 0x7FFFFFFFU;
        }
        return;
    }
    state_.acc = static_cast<std::uint32_t>(-value);
}

std::uint16_t Core::status_word() const noexcept {
    return static_cast<std::uint16_t>(
        (state_.ov ? 0x8000U : 0U) |
        (state_.ovm ? 0x4000U : 0U) |
        (state_.intm ? 0x2000U : 0U) |
        0x1EFEU |
        (state_.arp != 0 ? 0x0100U : 0U) |
        state_.dp);
}

void Core::load_status(std::uint16_t value) noexcept {
    state_.ov = (value & 0x8000U) != 0;
    state_.ovm = (value & 0x4000U) != 0;
    state_.arp = static_cast<std::uint8_t>((value >> 8U) & 1U);
    state_.dp = static_cast<std::uint8_t>(value & 1U);
}

bool Core::program_initialized(std::uint16_t address) const noexcept {
    return program_initialized_[address & 0x0FFFU];
}

bool Core::program_read_only(std::uint16_t address) const noexcept {
    return program_read_only_[address & 0x0FFFU];
}

std::uint16_t Core::program_word(std::uint16_t address) const noexcept {
    return program_[address & 0x0FFFU];
}

bool Core::preview_next_io(IOPreview &preview) const noexcept {
    preview = {};
    const auto pc = static_cast<std::uint16_t>(state_.pc & 0x0FFFU);
    if (!program_initialized_[pc]) {
        return false;
    }
    const auto word = program_[pc];
    const auto high = static_cast<std::uint8_t>(word >> 8U);
    if (high < 0x40U || high > 0x4FU) {
        return false;
    }

    const auto low = static_cast<std::uint8_t>(word);
    const std::uint16_t logical = (low & 0x80U) == 0
        ? static_cast<std::uint16_t>(
              (static_cast<unsigned>(state_.dp) << 7U) | (low & 0x7FU))
        : static_cast<std::uint16_t>(
              (state_.arp == 0 ? state_.ar0 : state_.ar1) & 0x00FFU);
    preview.write = high >= 0x48U;
    preview.port = high & 7U;
    preview.data_address = physical_data_address(logical);
    if (preview.write) {
        preview.value = data_[preview.data_address];
    }
    return true;
}

Status Core::step() noexcept {
    program_fault_address_known_ = false;
    std::uint16_t word = 0;
    if (!fetch(state_.pc, word)) {
        return last_status_;
    }
    const std::uint16_t pc = state_.pc;
    const std::uint8_t high = static_cast<std::uint8_t>(word >> 8U);
    const std::uint8_t low = static_cast<std::uint8_t>(word);
    std::uint16_t next_pc = static_cast<std::uint16_t>((pc + 1U) & 0x0FFFU);
    std::uint64_t span = 1;
    const bool intm_before = state_.intm;
    bool next_interrupt_defer = false;

    if (high < 0x10) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        const auto operand = static_cast<std::uint32_t>(
            static_cast<std::int32_t>(signed16(value))) << high;
        add(operand);
    } else if (high < 0x20) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        const auto operand = static_cast<std::uint32_t>(
            static_cast<std::int32_t>(signed16(value))) << (high & 0x0FU);
        subtract(operand);
    } else if (high < 0x30) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        state_.acc = static_cast<std::uint32_t>(
            static_cast<std::int32_t>(signed16(value))) << (high & 0x0FU);
    } else if (high == 0x30 || high == 0x31) {
        OperandAddress address{};
        if (!operand_address(low, address)) return last_status_;
        const int auxiliary = high & 1;
        const bool self_update =
            address.old_arp == auxiliary && (low & 0x30U) != 0;
        if (self_update) {
            finish_addressing(low, address.old_arp);
            data_[address.address] = ar(auxiliary);
        } else {
            data_[address.address] = ar(auxiliary);
            finish_addressing(low, address.old_arp);
        }
    } else if (high == 0x38 || high == 0x39) {
        OperandAddress address{};
        if (!operand_address(low, address)) return last_status_;
        const int auxiliary = high & 1;
        ar(auxiliary) = data_[address.address];
        finish_addressing(low, address.old_arp, address.old_arp == auxiliary);
    } else if (high >= 0x40 && high <= 0x47) {
        OperandAddress address{};
        std::uint16_t value = 0;
        if (!operand_address(low, address)) {
            return last_status_;
        }
        if (ports_ == nullptr ||
            !ports_->read(cycles_, pel_, high & 7, address.address, value)) {
            return fail(Status::port_fault);
        }
        data_[address.address] = value;
        finish_addressing(low, address.old_arp);
        span = 2;
    } else if (high >= 0x48 && high <= 0x4F) {
        OperandAddress address{};
        if (!operand_address(low, address)) {
            return last_status_;
        }
        if (ports_ == nullptr || !ports_->write(
                cycles_, pel_, high & 7, address.address, data_[address.address])) {
            return fail(Status::port_fault);
        }
        finish_addressing(low, address.old_arp);
        span = 2;
    } else if (high == 0x50) {
        if (!write_operand(low, static_cast<std::uint16_t>(state_.acc))) {
            return last_status_;
        }
    } else if (high >= 0x58 && high <= 0x5F) {
        const unsigned shift = high & 7U;
        if (shift != 0 && shift != 1 && shift != 4) {
            return fail(Status::illegal_instruction);
        }
        const auto value = static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(state_.acc << shift) >> 16U);
        if (!write_operand(low, value)) return last_status_;
    } else if (high >= 0x60 && high <= 0x63) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        const std::uint32_t operand = (high & 1U) == 0
            ? static_cast<std::uint32_t>(value) << 16U
            : value;
        if (high < 0x62) add(operand); else subtract(operand);
    } else if (high == 0x64) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        // SUBC updates the sticky overflow flag from its subtraction, but TI
        // specifies that OVM does not saturate this instruction.
        const std::uint32_t candidate = saturated_subtract(
            state_.acc,
            static_cast<std::uint32_t>(value) << 15U,
            false,
            state_.ov);
        state_.acc = signed32(candidate) >= 0
            ? (candidate << 1U) | 1U
            : state_.acc << 1U;
    } else if (high == 0x65 || high == 0x66) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        state_.acc = high == 0x65
            ? static_cast<std::uint32_t>(value) << 16U
            : value;
    } else if (high == 0x67) {
        std::uint16_t value = 0;
        if (!fetch(static_cast<std::uint16_t>(state_.acc), value) ||
            !write_operand(low, value)) {
            return last_status_;
        }
        use_table_stack_level();
        span = 3;
    } else if (high == 0x68) {
        if (low == 0x80 || low == 0x81) {
            state_.arp = low & 1U;
        } else if ((low & 0x80U) == 0) {
            // TI defines direct-addressed MAR as a NOP.  In particular, it
            // performs no data-memory access, even when DP would form an
            // address beyond the TMS32010's sixteen-word second page.
        } else {
            // Indirect MAR changes only AR(ARP)/ARP.  The AR low byte is put
            // through no data-memory access and therefore cannot fault.
            finish_addressing(low, state_.arp);
        }
    } else if (high == 0x69) {
        OperandAddress address{};
        if (!operand_address(low, address)) return last_status_;
        const std::uint16_t value = data_[address.address];
        const std::uint16_t destination =
            static_cast<std::uint16_t>((address.logical + 1U) & 0x00FFU);
        if (!write_data(destination, value)) return last_status_;
        finish_addressing(low, address.old_arp);
    } else if (high >= 0x6A && high <= 0x6C) {
        OperandAddress address{};
        if (!operand_address(low, address)) return last_status_;
        const std::uint16_t destination =
            static_cast<std::uint16_t>((address.logical + 1U) & 0x00FFU);
        const std::uint16_t value = data_[address.address];
        if (high == 0x6B || high == 0x6C) add(state_.p);
        state_.t = value;
        if (high == 0x6B) {
            data_[physical_data_address(destination)] = value;
        }
        finish_addressing(low, address.old_arp);
    } else if (high == 0x6D) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        state_.p = multiply16(state_.t, value);
        next_interrupt_defer = true;
    } else if (high == 0x6E) {
        if (low > 1U) return fail(Status::illegal_instruction);
        state_.dp = low;
    } else if (high == 0x6F) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        state_.dp = static_cast<std::uint8_t>(value & 1U);
    } else if (high == 0x70 || high == 0x71) {
        ar(static_cast<int>(high & 1U)) = low;
    } else if (word == 0x7F80) {
        // NOP.
    } else if (word == 0x7F81) {
        state_.intm = true;
    } else if (word == 0x7F82) {
        state_.intm = false;
        next_interrupt_defer = intm_before;
    } else if (word == 0x7F88) {
        absolute();
    } else if (word == 0x7F89) {
        state_.acc = 0;
    } else if (word == 0x7F8A) {
        state_.ovm = false;
    } else if (word == 0x7F8B) {
        state_.ovm = true;
    } else if (word == 0x7F8C) {
        if (!push(next_pc)) return last_status_;
        next_pc = static_cast<std::uint16_t>(state_.acc & 0x0FFFU);
        span = 2;
    } else if (word == 0x7F8D) {
        if (!pop(next_pc)) return last_status_;
        span = 2;
    } else if (word == 0x7F8E) {
        state_.acc = state_.p;
    } else if (word == 0x7F8F) {
        add(state_.p);
    } else if (word == 0x7F90) {
        subtract(state_.p);
    } else if (word == 0x7F9C) {
        push(static_cast<std::uint16_t>(state_.acc));
        span = 2;
    } else if (word == 0x7F9D) {
        std::uint16_t value = 0;
        if (!pop(value)) return last_status_;
        state_.acc = value;
        span = 2;
    } else if (high == 0x78 || high == 0x79 || high == 0x7A) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        if (high == 0x78) state_.acc ^= value;
        if (high == 0x79) state_.acc &= value;
        if (high == 0x7A) state_.acc |= value;
    } else if (high == 0x7B) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        load_status(value);
    } else if (high == 0x7C) {
        if ((low & 0x80U) == 0) {
            // Direct SST is forced to data-memory page 1 on the TMS32010.
            // That page contains only 16 physical words, so only the low
            // address nibble is decoded. Eventide ROMs rely on this aliasing
            // (for example, the reached instruction 0x7C7D stores at 0x8D).
            const std::uint16_t address =
                static_cast<std::uint16_t>(0x80U | (low & 0x0FU));
            if (!write_data(address, status_word())) return last_status_;
        } else if (!write_operand(low, status_word())) {
            return last_status_;
        }
    } else if (high == 0x7D) {
        std::uint16_t value = 0;
        if (!read_operand(low, value)) return last_status_;
        const std::uint16_t address = static_cast<std::uint16_t>(state_.acc & 0x0FFFU);
        if (!program_read_only_[address]) {
            program_[address] = value;
            program_initialized_[address] = true;
        }
        use_table_stack_level();
        span = 3;
    } else if (high == 0x7E) {
        state_.acc = low;
    } else if (high >= 0x80 && high <= 0x9F) {
        state_.p = static_cast<std::uint32_t>(
            static_cast<std::int32_t>(signed16(state_.t)) * signed13(word));
        next_interrupt_defer = true;
    } else if (high >= 0xF4) {
        std::uint16_t target = 0;
        if (!fetch(static_cast<std::uint16_t>((pc + 1U) & 0x0FFFU), target)) {
            return last_status_;
        }
        if (!valid_branch_target(target)) {
            return fail(Status::illegal_instruction);
        }
        target &= 0x0FFFU;
        span = 2;
        next_pc = static_cast<std::uint16_t>((pc + 2U) & 0x0FFFU);
        bool take = false;
        switch (high) {
            case 0xF4: {
                const int current = state_.arp;
                const std::uint16_t old = ar(current);
                take = (old & 0x01FFU) != 0;
                ar(current) = static_cast<std::uint16_t>(
                    (old & 0xFE00U) | ((old - 1U) & 0x01FFU));
                break;
            }
            case 0xF5:
                take = state_.ov;
                if (take) state_.ov = false;
                break;
            case 0xF6:
                take = !bio_high_;
                break;
            case 0xF8:
                if (!push(next_pc)) return last_status_;
                take = true;
                break;
            case 0xF9: take = true; break;
            case 0xFA: take = signed32(state_.acc) < 0; break;
            case 0xFB: take = signed32(state_.acc) <= 0; break;
            case 0xFC: take = signed32(state_.acc) > 0; break;
            case 0xFD: take = signed32(state_.acc) >= 0; break;
            case 0xFE: take = state_.acc != 0; break;
            case 0xFF: take = state_.acc == 0; break;
            default: return fail(Status::illegal_instruction);
        }
        if (take) next_pc = target;
    } else {
        return fail(Status::illegal_instruction);
    }

    state_.pc = next_pc;
    cycles_ += span;
    ++instructions_;
    interrupt_defer_ = next_interrupt_defer;
    last_status_ = Status::ok;
    return Status::ok;
}

const char *status_message(Status status) noexcept {
    switch (status) {
        case Status::ok: return "ok";
        case Status::invalid_argument: return "invalid argument";
        case Status::uninitialized_program: return "uninitialized program word";
        case Status::illegal_instruction: return "illegal instruction";
        case Status::data_address_fault: return "data address fault";
        case Status::stack_underflow: return "stack underflow";
        case Status::port_fault: return "port transaction fault";
    }
    return "unknown TMS32010 status";
}

}  // namespace h3000::tms32010
