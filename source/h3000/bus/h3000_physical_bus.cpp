#include "h3000_physical_bus.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace h3000::hardware {
namespace {

constexpr std::size_t kWordsPerPage = 0x10000U;

constexpr bool isPowerOfTwo(std::size_t value) noexcept
{
	return value != 0 && (value & (value - 1U)) == 0;
}

}  // namespace

PhysicalBus::PhysicalBus(
    std::size_t delay_pages,
    DelayPagePolicy delay_page_policy)
    : delay_pages_(delay_pages),
      delay_page_policy_(delay_page_policy) {
    if (delay_pages == 0 ||
        delay_pages > 0x2000U ||
        delay_pages > std::numeric_limits<std::size_t>::max() / kWordsPerPage ||
        (delay_page_policy != DelayPagePolicy::strict_sparse &&
         delay_page_policy !=
             DelayPagePolicy::base_plus_circular_expansion) ||
        (delay_page_policy ==
             DelayPagePolicy::base_plus_circular_expansion &&
         (delay_pages < 2U || !isPowerOfTwo(delay_pages - 1U)))) {
        throw std::invalid_argument("delay_pages is outside the addressable range");
    }
    delay_words_.resize(delay_pages * kWordsPerPage);
    delay_known_.resize(delay_pages * kWordsPerPage);
    delay_slot_mapped_.resize(delay_pages);
    delay_page_slots_.fill(-1);
    delay_page_slots_[0] = 0;
    delay_slot_mapped_[0] = 1U;
    mapped_delay_pages_ = 1;
    reset(false);
}

void PhysicalBus::set_external_io(ExternalIO *external) noexcept {
    external_ = external;
}

void PhysicalBus::reset(bool clear_delay_contents) noexcept {
    delay_page_ = 0;
    delay_address_ = 0;
    delay_pending_ = false;
    delay_pending_value_ = 0;
    delay_commit_cycle_ = 0;
    mailboxes_.fill(0);
    mailbox_known_ = 0;
    host_address_ = 0;
    host_data_ = 0;
    host_address_known_ = false;
    host_data_known_ = false;
    flag_values_ = 0;
    flag_known_ = 0;
    pel_firq_pending_ = false;
    pel_firq_known_ = false;
    fasthand_ = false;
    frequency_synths_.reset_unknown();
    timeline_known_ = false;
    last_cycle_ = 0;
    transactions_ = 0;
    last_fault_ = BusFault::ok;
    last_left_dac_ = {};
    last_right_dac_ = {};
    left_dac_writes_ = 0;
    right_dac_writes_ = 0;
    last_control_write_ = {};
    last_write_known_ = false;
    last_write_cycle_ = 0;
    last_write_port_ = -1;
    last_write_data_address_ = 0;
    last_write_value_ = 0;
    last_write_pel_mask_ = 0;
    if (clear_delay_contents) {
        clear_delay();
    } else {
        std::fill(delay_known_.begin(), delay_known_.end(), 0U);
    }
}

void PhysicalBus::reset_delay_mapping(bool clear_delay_contents) noexcept {
    delay_page_slots_.fill(-1);
    delay_page_slots_[0] = 0;
    std::fill(delay_slot_mapped_.begin(), delay_slot_mapped_.end(), 0U);
    delay_slot_mapped_[0] = 1U;
    mapped_delay_pages_ = 1;
    reset(clear_delay_contents);
}

void PhysicalBus::clear_delay(std::uint16_t value) noexcept {
    std::fill(delay_words_.begin(), delay_words_.end(), value);
    std::fill(delay_known_.begin(), delay_known_.end(), 1U);
    delay_pending_ = false;
}

bool PhysicalBus::initialize_mailboxes(
    const std::array<std::uint16_t, 3> &values) noexcept {
    mailboxes_ = values;
    mailbox_known_ = 0x07U;
    last_fault_ = BusFault::ok;
    return true;
}

void PhysicalBus::invalidate_mailboxes() noexcept {
    mailbox_known_ = 0;
}

void PhysicalBus::publish_host_transport(
    std::uint16_t address,
    std::uint16_t data) noexcept {
    host_address_ = address;
    host_data_ = data;
    host_address_known_ = true;
    host_data_known_ = true;
}

void PhysicalBus::invalidate_host_transport() noexcept {
    host_address_known_ = false;
    host_data_known_ = false;
}

void PhysicalBus::initialize_flags(
    std::uint8_t known_mask,
    std::uint8_t value_mask) noexcept {
    flag_known_ = known_mask;
    flag_values_ = static_cast<std::uint8_t>(value_mask & known_mask);
}

void PhysicalBus::set_flag(std::uint8_t index, bool value) noexcept {
    if (index >= 8) {
        last_fault_ = BusFault::invalid_context;
        return;
    }
    const auto mask = static_cast<std::uint8_t>(1U << index);
    flag_known_ = static_cast<std::uint8_t>(flag_known_ | mask);
    if (value) {
        flag_values_ = static_cast<std::uint8_t>(flag_values_ | mask);
    } else {
        flag_values_ = static_cast<std::uint8_t>(flag_values_ & ~mask);
    }
    last_fault_ = BusFault::ok;
}

void PhysicalBus::initialize_pel_firq(bool pending) noexcept {
    pel_firq_pending_ = pending;
    pel_firq_known_ = true;
}

void PhysicalBus::initialize_frequency_synths(
    std::uint16_t left_divide_word,
    std::uint16_t right_divide_word) noexcept {
    frequency_synths_.reset_unknown();
    const auto left = static_cast<std::uint16_t>(
        0x2000U | (left_divide_word & 0x0FFFU));
    const auto right = static_cast<std::uint16_t>(
        0x3000U | (right_divide_word & 0x0FFFU));
    (void)frequency_synths_.apply(left);
    (void)frequency_synths_.apply(right);
}

void PhysicalBus::acknowledge_pel_firq() noexcept {
    pel_firq_pending_ = false;
    pel_firq_known_ = true;
}

void PhysicalBus::host_fasthand_access(bool ba0) noexcept {
    fasthand_ = ba0;
}

bool PhysicalBus::apply_host_safe_point_write(
    std::uint8_t port,
    std::uint16_t value) noexcept {
    if (port == 0U) {
        const auto action = static_cast<ControlAction>((value >> 13U) & 7U);
        switch (action) {
        case ControlAction::write_delay_page: {
            const auto requested = static_cast<std::uint16_t>(value & 0x1FFFU);
            std::size_t ignored = 0;
            if (!ensure_delay_page(requested, ignored)) {
                return false;
            }
            delay_page_ = requested;
            break;
        }
        case ControlAction::write_fsyn:
            if (!frequency_synths_.apply(value)) {
                return fail(BusFault::unsupported_control);
            }
            break;
        case ControlAction::write_flags: {
            const auto index = static_cast<std::uint8_t>((value >> 10U) & 7U);
            set_flag(index, (value & 1U) != 0U);
            break;
        }
        case ControlAction::reset_fasthand:
            fasthand_ = true;
            break;
        case ControlAction::set_pel_firq:
            pel_firq_pending_ = true;
            pel_firq_known_ = true;
            break;
        case ControlAction::unknown_q2:
        case ControlAction::unknown_q3:
        case ControlAction::unknown_q7:
            return fail(BusFault::unsupported_control);
        }
    } else if (port >= 1U && port <= 3U) {
        const auto index = static_cast<std::size_t>(port - 1U);
        mailboxes_[index] = value;
        mailbox_known_ = static_cast<std::uint8_t>(
            mailbox_known_ | (1U << index));
    } else if (port == 4U) {
        if (!write_delay_word(delay_page_, delay_address_, value)) {
            return false;
        }
    } else if (port == 7U) {
        delay_address_ = value;
    } else {
        return fail(BusFault::unsupported_control);
    }
    last_fault_ = BusFault::ok;
    return true;
}

bool PhysicalBus::fail(BusFault fault) noexcept {
    last_fault_ = fault;
    return false;
}

bool PhysicalBus::validate_context(
    std::uint64_t cycle,
    int pel,
    int port,
    std::uint16_t data_address) noexcept {
    if (pel < 0 || pel > 2 || port < 0 || port > 7 || data_address >= 0x90U) {
        return fail(BusFault::invalid_context);
    }
    return advance_to(cycle);
}

bool PhysicalBus::advance_to(std::uint64_t cycle) noexcept {
    if (timeline_known_ && cycle < last_cycle_) {
        return fail(BusFault::cycle_regression);
    }
    if (delay_pending_ && cycle >= delay_commit_cycle_) {
        std::size_t index = 0;
        if (!delay_index(index)) {
            return false;
        }
        delay_words_[index] = delay_pending_value_;
        delay_known_[index] = 1U;
        delay_pending_ = false;
    }
    last_cycle_ = cycle;
    timeline_known_ = true;
    return true;
}

bool PhysicalBus::delay_index(std::size_t &index) noexcept {
    std::size_t slot = 0;
    if (!ensure_delay_page(delay_page_, slot)) {
        return false;
    }
    index = slot * kWordsPerPage + delay_address_;
    return true;
}

bool PhysicalBus::ensure_delay_page(
    std::uint16_t page,
    std::size_t &slot) noexcept {
    if (page >= delay_page_slots_.size()) {
        return fail(BusFault::delay_address_fault);
    }
    if (delay_page_policy_ ==
        DelayPagePolicy::base_plus_circular_expansion) {
        if (page != 0U && (page & 0x1000U) == 0U) {
            return fail(BusFault::delay_address_fault);
        }
        const std::size_t expansion_pages = delay_pages_ - 1U;
        slot = page == 0U
            ? 0U
            : 1U + (static_cast<std::size_t>(page) &
                    (expansion_pages - 1U));
        delay_page_slots_[page] = static_cast<std::int16_t>(slot);
        if (delay_slot_mapped_[slot] == 0U) {
            delay_slot_mapped_[slot] = 1U;
            ++mapped_delay_pages_;
        }
        return true;
    }
    const auto existing = delay_page_slots_[page];
    if (existing >= 0) {
        slot = static_cast<std::size_t>(existing);
        return true;
    }
    if (mapped_delay_pages_ >= delay_pages_) {
        return fail(BusFault::delay_address_fault);
    }
    slot = mapped_delay_pages_++;
    delay_page_slots_[page] = static_cast<std::int16_t>(slot);
    delay_slot_mapped_[slot] = 1U;
    return true;
}

bool PhysicalBus::delay_slot_for_read(
    std::uint16_t page,
    std::size_t &slot) const noexcept {
    if (page >= delay_page_slots_.size()) {
        return false;
    }
    if (delay_page_policy_ ==
        DelayPagePolicy::base_plus_circular_expansion) {
        if (page != 0U && (page & 0x1000U) == 0U) {
            return false;
        }
        const std::size_t expansion_pages = delay_pages_ - 1U;
        slot = page == 0U
            ? 0U
            : 1U + (static_cast<std::size_t>(page) &
                    (expansion_pages - 1U));
        return true;
    }
    const auto existing = delay_page_slots_[page];
    if (existing < 0) {
        return false;
    }
    slot = static_cast<std::size_t>(existing);
    return true;
}

bool PhysicalBus::read_status(
    std::uint64_t cycle,
    int pel,
    std::uint16_t data_address,
    std::uint16_t &value) noexcept {
    if (flag_known_ != 0xFFU || !pel_firq_known_) {
        return fail(BusFault::unknown_status_latch);
    }
    if (external_ == nullptr) {
        return fail(BusFault::external_io_fault);
    }
    std::uint16_t external = 0;
    if (!external_->read_status(cycle, pel, data_address, external)) {
        return fail(BusFault::external_io_fault);
    }
    if ((external & (kFlagStatusMask | kPelFirqStatusMask)) != 0) {
        return fail(BusFault::external_status_conflict);
    }
    std::uint16_t owned = pel_firq_pending_ ? kPelFirqStatusMask : 0U;
    for (std::size_t index = 0; index < kFlagStatusBits.size(); ++index) {
        if ((flag_values_ & (1U << index)) != 0) {
            owned = static_cast<std::uint16_t>(owned | kFlagStatusBits[index]);
        }
    }
    value = static_cast<std::uint16_t>(external | owned);
    return true;
}

bool PhysicalBus::read(
    std::uint64_t cycle,
    int pel,
    int port,
    std::uint16_t data_address,
    std::uint16_t &value) noexcept {
    if (!validate_context(cycle, pel, port, data_address)) {
        return false;
    }
    // A legal fan-out read is still a real transaction per PEL. It also ends
    // any contiguous identical-write group presented by the scheduler.
    last_write_known_ = false;

    if (port == 0) {
        if (!read_status(cycle, pel, data_address, value)) {
            return false;
        }
    } else if (port >= 1 && port <= 3) {
        const auto index = static_cast<std::size_t>(port - 1);
        if ((mailbox_known_ & (1U << index)) == 0) {
            return fail(BusFault::unknown_mailbox);
        }
        value = mailboxes_[index];
    } else if (port == 4) {
        if (delay_pending_) {
            return fail(BusFault::delay_write_pending);
        }
        std::size_t index = 0;
        if (!delay_index(index)) {
            return false;
        }
        if (delay_known_[index] == 0) {
            return fail(BusFault::unknown_delay_word);
        }
        value = delay_words_[index];
        if (delay_address_ == 0xFFFFU) {
            delay_address_ = 0;
            if (delay_page_policy_ ==
                DelayPagePolicy::base_plus_circular_expansion) {
                delay_page_ = delay_page_ == 0U
                    ? 0U
                    : static_cast<std::uint16_t>(
                          0x1000U | ((delay_page_ + 1U) & 0x0FFFU));
            } else {
                delay_page_ = static_cast<std::uint16_t>(
                    (delay_page_ + 1U) & 0x1FFFU);
            }
        } else {
            ++delay_address_;
        }
    } else if (port == 5) {
        if (!host_address_known_) {
            return fail(BusFault::unknown_host_address);
        }
        value = host_address_;
    } else if (port == 6) {
        if (!host_data_known_) {
            return fail(BusFault::unknown_host_data);
        }
        value = host_data_;
    } else {
        if (external_ == nullptr ||
            !external_->read_adc(cycle, pel, data_address, value)) {
            return fail(BusFault::external_io_fault);
        }
    }

    ++transactions_;
    last_fault_ = BusFault::ok;
    return true;
}

bool PhysicalBus::write_control(
    std::uint64_t cycle,
    int pel,
    std::uint16_t value) noexcept {
    const auto action = static_cast<ControlAction>((value >> 13U) & 7U);
    last_control_write_ = {cycle, pel, action, value};
    switch (action) {
    case ControlAction::write_delay_page:
        if (delay_pending_) {
            return fail(BusFault::delay_write_pending);
        }
        {
            const auto requested = static_cast<std::uint16_t>(value & 0x1FFFU);
            std::size_t ignored = 0;
            if (!ensure_delay_page(requested, ignored)) {
                return false;
            }
            delay_page_ = requested;
        }
        return true;
    case ControlAction::write_fsyn:
        if (external_ == nullptr || !external_->write_fsyn(last_control_write_)) {
            return fail(BusFault::external_io_fault);
        }
        if (!frequency_synths_.apply(value)) {
            return fail(BusFault::unsupported_control);
        }
        return true;
    case ControlAction::write_flags: {
        const auto index = static_cast<std::uint8_t>((value >> 10U) & 7U);
        set_flag(index, (value & 1U) != 0);
        return true;
    }
    case ControlAction::reset_fasthand:
        fasthand_ = true;
        return true;
    case ControlAction::set_pel_firq:
        pel_firq_pending_ = true;
        pel_firq_known_ = true;
        return true;
    case ControlAction::unknown_q2:
    case ControlAction::unknown_q3:
    case ControlAction::unknown_q7:
        return fail(BusFault::unsupported_control);
    }
    return fail(BusFault::unsupported_control);
}

bool PhysicalBus::write(
    std::uint64_t cycle,
    int pel,
    int port,
    std::uint16_t data_address,
    std::uint16_t value) noexcept {
    if (!validate_context(cycle, pel, port, data_address)) {
        return false;
    }
    if (coalesce_identical_write(cycle, pel, port, data_address, value)) {
        last_fault_ = BusFault::ok;
        return true;
    }
    // A different call, including a repeated call from the same PEL, ends the
    // contiguous fan-out group even if the new physical transaction faults.
    last_write_known_ = false;

    if (port == 0) {
        if (!write_control(cycle, pel, value)) {
            return false;
        }
    } else if (port >= 1 && port <= 3) {
        const auto index = static_cast<std::size_t>(port - 1);
        mailboxes_[index] = value;
        mailbox_known_ = static_cast<std::uint8_t>(
            mailbox_known_ | (1U << index));
    } else if (port == 4) {
        if (delay_pending_) {
            return fail(BusFault::delay_write_pending);
        }
        std::size_t ignored = 0;
        if (!delay_index(ignored)) {
            return false;
        }
        delay_pending_ = true;
        delay_pending_value_ = value;
        delay_commit_cycle_ = cycle + 1U;
    } else if (port == 7) {
        if (delay_pending_) {
            return fail(BusFault::delay_write_pending);
        }
        delay_address_ = value;
    } else {
        const DACWrite event{cycle, pel, port, data_address, value};
        if (port == 5) {
            last_left_dac_ = event;
            ++left_dac_writes_;
        } else {
            last_right_dac_ = event;
            ++right_dac_writes_;
        }
        if (external_ != nullptr) {
            external_->write_dac(event);
        }
    }

    remember_write(cycle, pel, port, data_address, value);
    ++transactions_;
    last_fault_ = BusFault::ok;
    return true;
}

bool PhysicalBus::coalesce_identical_write(
    std::uint64_t cycle,
    int pel,
    int port,
    std::uint16_t data_address,
    std::uint16_t value) noexcept {
    const auto pel_mask = static_cast<std::uint8_t>(1U << pel);
    if (!last_write_known_ || last_write_cycle_ != cycle ||
        last_write_port_ != port ||
        last_write_data_address_ != data_address ||
        last_write_value_ != value ||
        (last_write_pel_mask_ & pel_mask) != 0) {
        return false;
    }
    // ROM4/ROM5 id112 proves that two PELs can deliberately drive the exact
    // same PA7/PA4 tuple in one shared bus slot. Electrically this is one bus
    // transaction, so the second core must advance without repeating a delay,
    // control, or DAC side effect.
    last_write_pel_mask_ = static_cast<std::uint8_t>(
        last_write_pel_mask_ | pel_mask);
    return true;
}

void PhysicalBus::remember_write(
    std::uint64_t cycle,
    int pel,
    int port,
    std::uint16_t data_address,
    std::uint16_t value) noexcept {
    last_write_known_ = true;
    last_write_cycle_ = cycle;
    last_write_port_ = port;
    last_write_data_address_ = data_address;
    last_write_value_ = value;
    last_write_pel_mask_ = static_cast<std::uint8_t>(1U << pel);
}

bool PhysicalBus::read_delay_word(
    std::uint16_t page,
    std::uint16_t address,
    std::uint16_t &value) const noexcept {
    std::size_t slot = 0;
    if (!delay_slot_for_read(page, slot)) {
        return false;
    }
    const std::size_t index = slot * kWordsPerPage + address;
    if (delay_known_[index] == 0) {
        return false;
    }
    value = delay_words_[index];
    return true;
}

bool PhysicalBus::write_delay_word(
    std::uint16_t page,
    std::uint16_t address,
    std::uint16_t value) noexcept {
    std::size_t slot = 0;
    if (!ensure_delay_page(page, slot)) {
        return false;
    }
    const std::size_t index = slot * kWordsPerPage + address;
    delay_words_[index] = value;
    delay_known_[index] = 1U;
    last_fault_ = BusFault::ok;
    return true;
}

const char *bus_fault_message(BusFault fault) noexcept {
    switch (fault) {
    case BusFault::ok: return "ok";
    case BusFault::invalid_configuration: return "invalid configuration";
    case BusFault::invalid_context: return "invalid PEL/port/data context";
    case BusFault::cycle_regression: return "physical-bus cycle regression";
    case BusFault::unknown_mailbox: return "mailbox power-on word is unknown";
    case BusFault::unknown_host_address: return "Host Address latch is unknown";
    case BusFault::unknown_host_data: return "Host Data latch is unknown";
    case BusFault::unknown_status_latch: return "PA0 status latch is unknown";
    case BusFault::external_status_conflict: return "external PA0 provider overlaps an owned status bit";
    case BusFault::external_io_fault: return "external status/ADC/FSYN provider failed";
    case BusFault::delay_address_fault: return "delay page is outside configured storage";
    case BusFault::unknown_delay_word: return "delay word has not been initialized";
    case BusFault::delay_write_pending: return "delay write has not reached its commit cycle";
    case BusFault::unsupported_control: return "unidentified PA0 control selector";
    }
    return "unknown physical-bus fault";
}

}  // namespace h3000::hardware
