#include "sampler_host_actions.hpp"

#include "activation/host_activation_resolver.hpp"

#include <cstddef>
#include <cstdint>
#include <utility>

namespace h3000::sampler {
namespace {

constexpr std::uint16_t kBuilderCallAddress = 0x0547U;
constexpr std::uint16_t kTablePrefixAddress = 0x056BU;
constexpr std::uint16_t kTableAddress = 0x0573U;
constexpr std::uint16_t kTableReturnAddress = 0x057FU;

bool page_byte(
    const runtime_rom::Image &image,
    const runtime_rom::RuntimeRecord &module,
    std::uint16_t address,
    std::uint8_t &value) noexcept {
    if (address > 0x3FFFU || module.rom_slot < 2U || module.rom_slot > 5U ||
        module.physical_bank >= 16U) {
        return false;
    }
    const auto &rom = image.upgrade_roms[module.rom_slot - 2U];
    const std::size_t offset =
        static_cast<std::size_t>(module.physical_bank) * 0x4000U + address;
    if (offset >= rom.size()) {
        return false;
    }
    value = rom[offset];
    return true;
}

bool indirect_vector_call(
    const runtime_rom::Image &image,
    const runtime_rom::RuntimeRecord &module,
    std::uint16_t address,
    std::uint16_t vector) noexcept {
    std::uint8_t opcode = 0;
    std::uint8_t indexed_mode = 0;
    std::uint8_t vector_high = 0;
    std::uint8_t vector_low = 0;
    return page_byte(image, module, address, opcode) && opcode == 0xADU &&
        page_byte(
            image,
            module,
            static_cast<std::uint16_t>(address + 1U),
            indexed_mode) &&
        indexed_mode == 0x9FU &&
        page_byte(
            image,
            module,
            static_cast<std::uint16_t>(address + 2U),
            vector_high) &&
        page_byte(
            image,
            module,
            static_cast<std::uint16_t>(address + 3U),
            vector_low) &&
        vector_high == static_cast<std::uint8_t>(vector >> 8U) &&
        vector_low == static_cast<std::uint8_t>(vector);
}

bool body_word(
    const runtime_rom::Image &image,
    const runtime_rom::RuntimeRecord &module,
    std::uint16_t address,
    std::uint16_t &value) noexcept {
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    if (!page_byte(image, module, address, high) ||
        address == 0xFFFFU ||
        !page_byte(
            image,
            module,
            static_cast<std::uint16_t>(address + 1U),
            low)) {
        return false;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return true;
}

HostActionStatus status_from_execution(
    const activation::NativeHostActivationResult &result,
    bool during_activation) noexcept {
    using activation::NativeHostBoundaryKind;
    using activation::NativeHostStatus;
    if (result.status == NativeHostStatus::returned &&
        result.boundary.kind == NativeHostBoundaryKind::none) {
        return HostActionStatus::ok;
    }
    if (result.status == NativeHostStatus::boundary &&
        result.boundary.kind == NativeHostBoundaryKind::brain_port_read) {
        return during_activation
            ? HostActionStatus::activation_not_ready
            : HostActionStatus::readback_unavailable;
    }
    if (result.status == NativeHostStatus::boundary &&
        result.boundary.kind ==
            NativeHostBoundaryKind::brain_port_provider) {
        if (result.boundary.has_value &&
            result.boundary.value == static_cast<std::uint8_t>(
                activation::NativeHostReadbackStatus::unavailable)) {
            return during_activation
                ? HostActionStatus::activation_not_ready
                : HostActionStatus::readback_unavailable;
        }
        return HostActionStatus::host_failure;
    }
    if (result.status == NativeHostStatus::boundary &&
        result.boundary.kind ==
            NativeHostBoundaryKind::host_transport_provider) {
        return result.boundary.has_value &&
                result.boundary.value == static_cast<std::uint8_t>(
                    activation::NativeHostTransportStatus::unavailable)
            ? HostActionStatus::transport_unavailable
            : HostActionStatus::host_failure;
    }
    if (result.status == NativeHostStatus::boundary) {
        return HostActionStatus::host_boundary;
    }
    return HostActionStatus::host_failure;
}

HostMode mode_after(HostAction action) noexcept {
    switch (action) {
    case HostAction::record: return HostMode::record_selected;
    case HostAction::stop: return HostMode::idle;
    case HostAction::play_1: return HostMode::play_1_selected;
    case HostAction::play_2: return HostMode::play_2_selected;
    }
    return HostMode::idle;
}

bool same_trace_cursor(
    const activation::NativeHostTraceCursor &left,
    const activation::NativeHostTraceCursor &right) noexcept {
    return left.page_writes == right.page_writes &&
        left.mmio_writes == right.mmio_writes &&
        left.bus_publications == right.bus_publications &&
        left.pel_program_transfers == right.pel_program_transfers &&
        left.pel_data_publications == right.pel_data_publications &&
        left.fixed_port_writes == right.fixed_port_writes &&
        left.fixed_port_reads == right.fixed_port_reads &&
        left.fader_captures == right.fader_captures &&
        left.control_latch_writes == right.control_latch_writes &&
        left.pelfirq_acknowledgements == right.pelfirq_acknowledgements &&
        left.quick_status_reads == right.quick_status_reads &&
        left.lcd_phases == right.lcd_phases &&
        left.abi_events == right.abi_events &&
        left.pel_data_writes == right.pel_data_writes &&
        left.registered_callbacks == right.registered_callbacks &&
        left.catalog_sram_writes == right.catalog_sram_writes;
}

bool continuable_action_pause(
    const activation::NativeHostActivationResult &result) noexcept {
    using activation::NativeHostBoundaryKind;
    using activation::NativeHostReadbackStatus;
    using activation::NativeHostStatus;
    using activation::NativeHostTransportStatus;
    if (result.status != NativeHostStatus::boundary ||
        !result.boundary.has_value) {
        return false;
    }
    if (result.boundary.kind ==
            NativeHostBoundaryKind::brain_port_provider) {
        return result.boundary.core_status == m6809::Status::paused &&
            result.boundary.value == static_cast<std::uint8_t>(
                NativeHostReadbackStatus::unavailable);
    }
    return result.boundary.kind ==
            NativeHostBoundaryKind::host_transport_provider &&
        result.boundary.core_status == m6809::Status::ok &&
        result.boundary.value == static_cast<std::uint8_t>(
            NativeHostTransportStatus::unavailable);
}

}  // namespace

std::uint16_t HostActionTable::entry(HostAction action) const noexcept {
    const auto index = static_cast<std::size_t>(action);
    return index < entries.size() ? entries[index] : 0U;
}

HostActionStatus resolve_host_action_table(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    std::uint32_t catalog_index,
    HostActionTable &out) noexcept {
    activation::ResolvedInputs inputs;
    const auto resolve = activation::resolve_activation_inputs(
        image,
        algorithm_id,
        catalog_index,
        inputs);
    if (resolve == activation::ResolveStatus::algorithm_not_found) {
        return HostActionStatus::unsupported_algorithm;
    }
    if (resolve != activation::ResolveStatus::ok ||
        inputs.host_module == nullptr) {
        return HostActionStatus::resolve_error;
    }
    const auto &module = *inputs.host_module;
    std::uint8_t return_opcode = 0;
    const bool builder_call = indirect_vector_call(
        image,
        module,
        kBuilderCallAddress,
        0xFE02U);
    const bool table_builder_call = indirect_vector_call(
        image,
        module,
        kTablePrefixAddress,
        0xFDF2U);
    const bool table_dispatch_call = indirect_vector_call(
        image,
        module,
        static_cast<std::uint16_t>(kTablePrefixAddress + 4U),
        0xFE00U);
    if (!builder_call && !table_builder_call && !table_dispatch_call) {
        return HostActionStatus::unsupported_algorithm;
    }
    if (!builder_call || !table_builder_call || !table_dispatch_call ||
        !page_byte(image, module, kTableReturnAddress, return_opcode) ||
        return_opcode != 0x39U) {
        return HostActionStatus::rom_contract_mismatch;
    }

    HostActionTable candidate;
    candidate.table_address = kTableAddress;
    candidate.module_page = static_cast<std::uint8_t>(
        ((module.rom_slot - 2U) << 4U) | module.physical_bank);
    for (std::size_t index = 0; index < 6U; ++index) {
        std::uint16_t address = 0;
        if (!body_word(
                image,
                module,
                static_cast<std::uint16_t>(kTableAddress + index * 2U),
                address) ||
            address > 0x3FFFU) {
            return HostActionStatus::rom_contract_mismatch;
        }
        if (index < candidate.entries.size()) {
            candidate.entries[index] = address;
        } else {
            candidate.trailing_entries[index - candidate.entries.size()] =
                address;
        }
    }
    for (std::size_t left = 0; left < candidate.entries.size(); ++left) {
        for (std::size_t right = left + 1U;
             right < candidate.entries.size();
             ++right) {
            if (candidate.entries[left] == candidate.entries[right]) {
                return HostActionStatus::rom_contract_mismatch;
            }
        }
    }
    out = candidate;
    return HostActionStatus::ok;
}

HostActionMachine::HostActionMachine(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    std::uint32_t catalog_index) noexcept
    : image_(&image),
      algorithm_id_(algorithm_id),
      catalog_index_(catalog_index) {
    table_status_ = resolve_host_action_table(
        image,
        algorithm_id,
        catalog_index,
        table_);
}

HostActionStatus HostActionMachine::initialize(
    const activation::NativeHostActivationOptions &options) {
    if (image_ == nullptr || table_status_ != HostActionStatus::ok ||
        options.algorithm_id != algorithm_id_ ||
        options.catalog_index != catalog_index_) {
        return table_status_ == HostActionStatus::ok
            ? HostActionStatus::invalid_argument
            : table_status_;
    }
    auto candidate = activation::run_native_host_activation(*image_, options);
    const auto status = status_from_execution(candidate, true);
    if (status == HostActionStatus::ok) {
        state_ = std::move(candidate);
        mode_ = HostMode::idle;
        completion_pending_ = false;
        ready_ = true;
    }
    return status;
}

HostActionStatus HostActionMachine::adopt_initialized(
    const activation::NativeHostActivationResult &initialized) {
    if (image_ == nullptr || table_status_ != HostActionStatus::ok) {
        return table_status_ == HostActionStatus::ok
            ? HostActionStatus::invalid_argument
            : table_status_;
    }
    if (initialized.algorithm_id != algorithm_id_ ||
        initialized.catalog_index != catalog_index_) {
        return HostActionStatus::invalid_argument;
    }
    const auto status = status_from_execution(initialized, true);
    if (status != HostActionStatus::ok) {
        return status;
    }
    state_ = initialized;
    mode_ = HostMode::idle;
    completion_pending_ = false;
    ready_ = true;
    return HostActionStatus::ok;
}

HostActionResult HostActionMachine::dispatch(
    HostAction action,
    const activation::NativeHostActivationOptions &options) {
    HostActionResult result;
    result.action = action;
    result.mode_before = mode_;
    result.mode_after = mode_;
    if (!ready_ || image_ == nullptr) {
        result.status = HostActionStatus::activation_not_ready;
        return result;
    }
    if (options.algorithm_id != algorithm_id_ ||
        options.catalog_index != catalog_index_) {
        result.status = HostActionStatus::invalid_argument;
        return result;
    }
    result.callback_address = table_.entry(action);
    if (result.callback_address == 0U) {
        result.status = HostActionStatus::invalid_argument;
        return result;
    }
    activation::NativeHostCallbackInvocation invocation;
    invocation.address = result.callback_address;
    invocation.max_instructions = options.max_instructions;
    result.execution = activation::run_native_host_callback(
        *image_,
        options,
        state_,
        invocation);
    result.status = status_from_execution(result.execution.result, false);
    if (result.status != HostActionStatus::ok) {
        if (continuable_action_pause(result.execution.result)) {
            pending_action_ = action;
            pending_trace_ = result.execution.trace_begin;
            completion_pending_ = true;
        } else {
            completion_pending_ = false;
        }
        return result;
    }
    state_ = result.execution.result;
    mode_ = mode_after(action);
    completion_pending_ = false;
    result.mode_after = mode_;
    return result;
}

HostActionStatus HostActionMachine::commit_completed_action(
    HostAction action,
    activation::NativeHostCallbackExecution completed) {
    if (!ready_ || image_ == nullptr || table_status_ != HostActionStatus::ok) {
        return HostActionStatus::activation_not_ready;
    }
    if (!completion_pending_ || action != pending_action_ ||
        table_.entry(action) == 0U ||
        completed.result.algorithm_id != algorithm_id_ ||
        completed.result.catalog_index != catalog_index_ ||
        !same_trace_cursor(completed.trace_begin, pending_trace_) ||
        !same_trace_cursor(
            completed.trace_begin,
            activation::native_host_trace_cursor(state_))) {
        return HostActionStatus::invalid_argument;
    }
    const auto status = status_from_execution(completed.result, false);
    if (status != HostActionStatus::ok) {
        return status;
    }
    state_ = std::move(completed.result);
    mode_ = mode_after(action);
    completion_pending_ = false;
    return HostActionStatus::ok;
}

const char *host_action_status_message(HostActionStatus status) noexcept {
    switch (status) {
    case HostActionStatus::ok: return "ok";
    case HostActionStatus::invalid_argument: return "invalid argument";
    case HostActionStatus::unsupported_algorithm: return "not a sampler algorithm";
    case HostActionStatus::resolve_error: return "sampler host module resolve failed";
    case HostActionStatus::rom_contract_mismatch:
        return "sampler front-panel action table mismatch";
    case HostActionStatus::activation_not_ready:
        return "sampler host activation is not ready";
    case HostActionStatus::readback_unavailable:
        return "live PEL readback is unavailable";
    case HostActionStatus::host_boundary: return "host action reached a boundary";
    case HostActionStatus::host_failure: return "host action failed";
    case HostActionStatus::out_of_memory: return "out of memory";
    case HostActionStatus::transport_unavailable:
        return "live host transport is unavailable";
    }
    return "unknown sampler host action status";
}

}  // namespace h3000::sampler
