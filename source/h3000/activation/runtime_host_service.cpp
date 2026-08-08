#include "runtime_host_service.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

namespace h3000::activation {
namespace {

constexpr std::size_t kSystemROMBytes = 0x10000U;
constexpr std::uint16_t kFixedSystemStart = 0x8400U;
constexpr std::uint16_t kProcessorSRAMStart = 0x6000U;
constexpr std::uint16_t kProcessorSRAMEnd = 0x7FFFU;
constexpr std::uint16_t kFIRQVector = 0xFFF6U;
constexpr std::uint16_t kCallbackRegistrationVector = 0xFC62U;
constexpr std::uint16_t kControlLowVector = 0xFC54U;
constexpr std::uint16_t kControlHighVector = 0xFC56U;
constexpr std::uint16_t kAcknowledgeVector = 0xFD76U;
constexpr std::uint16_t kFixedPortReadVector = 0xFD42U;
constexpr std::uint16_t kDelayVector = 0xFD20U;
constexpr std::uint16_t kPelPublicationVector = 0xFD2EU;
constexpr std::uint16_t kAlternateStoreVector = 0xFCC4U;
constexpr std::uint16_t kRelocationAddress = 0x600DU;
constexpr std::size_t kHandlerBytes = 51U;

bool read_system_byte(
    const runtime_rom::Image &image,
    std::uint16_t address,
    std::uint8_t &value) noexcept {
    if (image.system_rom.size() != kSystemROMBytes ||
        address < kFixedSystemStart) {
        return false;
    }
    value = image.system_rom[static_cast<std::size_t>(address & 0x7FFFU)];
    return true;
}

bool read_system_word(
    const runtime_rom::Image &image,
    std::uint16_t address,
    std::uint16_t &value) noexcept {
    if (address == 0xFFFFU) {
        return false;
    }
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    if (!read_system_byte(image, address, high) ||
        !read_system_byte(
            image,
            static_cast<std::uint16_t>(address + 1U),
            low)) {
        return false;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return true;
}

bool read_sram_byte(
    const NativeHostActivationResult &state,
    std::uint16_t address,
    std::uint8_t &value) noexcept {
    if (address < kProcessorSRAMStart || address > kProcessorSRAMEnd) {
        return false;
    }
    value = state.processor_sram[static_cast<std::size_t>(
        address - kProcessorSRAMStart)];
    return true;
}

bool read_sram_word(
    const NativeHostActivationResult &state,
    std::uint16_t address,
    std::uint16_t &value) noexcept {
    if (address < kProcessorSRAMStart || address >= kProcessorSRAMEnd) {
        return false;
    }
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    if (!read_sram_byte(state, address, high) ||
        !read_sram_byte(
            state,
            static_cast<std::uint16_t>(address + 1U),
            low)) {
        return false;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return true;
}

bool write_sram_word(
    NativeHostActivationResult &state,
    std::uint16_t address,
    std::uint16_t value) noexcept {
    if (address < kProcessorSRAMStart || address >= kProcessorSRAMEnd) {
        return false;
    }
    const auto offset = static_cast<std::size_t>(
        address - kProcessorSRAMStart);
    state.processor_sram[offset] = static_cast<std::uint8_t>(value >> 8U);
    state.processor_sram[offset + 1U] = static_cast<std::uint8_t>(value);
    return true;
}

template <typename Events>
void include_last_event_sequence(
    const Events &events,
    bool &known,
    std::uint64_t &maximum) noexcept {
    for (const auto &event : events) {
        if (!known || event.event_sequence > maximum) {
            maximum = event.event_sequence;
            known = true;
        }
    }
}

std::uint64_t next_event_sequence(
    const NativeHostActivationResult &result) noexcept {
    bool known = false;
    std::uint64_t maximum = 0U;
    include_last_event_sequence(result.page_writes, known, maximum);
    include_last_event_sequence(result.mmio_writes, known, maximum);
    include_last_event_sequence(result.bus_publications, known, maximum);
    include_last_event_sequence(result.pel_program_transfers, known, maximum);
    include_last_event_sequence(result.pel_data_publications, known, maximum);
    include_last_event_sequence(result.fixed_port_writes, known, maximum);
    include_last_event_sequence(result.fixed_port_reads, known, maximum);
    include_last_event_sequence(result.fader_captures, known, maximum);
    include_last_event_sequence(result.control_latch_writes, known, maximum);
    include_last_event_sequence(
        result.pelfirq_acknowledgements,
        known,
        maximum);
    include_last_event_sequence(result.quick_status_reads, known, maximum);
    include_last_event_sequence(result.lcd_phases, known, maximum);
    include_last_event_sequence(result.abi_events, known, maximum);
    include_last_event_sequence(result.pel_data_writes, known, maximum);
    include_last_event_sequence(result.registered_callbacks, known, maximum);
    include_last_event_sequence(result.catalog_sram_writes, known, maximum);
    return known ? maximum + 1U : 0U;
}

bool is_two_byte_instruction(
    const std::array<std::uint8_t, kHandlerBytes> &handler,
    std::size_t offset,
    std::uint8_t opcode,
    std::uint8_t operand) noexcept {
    return offset + 1U < handler.size() && handler[offset] == opcode &&
        handler[offset + 1U] == operand;
}

bool is_indirect_vector_call(
    const std::array<std::uint8_t, kHandlerBytes> &handler,
    std::size_t offset,
    std::uint16_t vector) noexcept {
    return offset + 3U < handler.size() && handler[offset] == 0xADU &&
        handler[offset + 1U] == 0x9FU &&
        handler[offset + 2U] == static_cast<std::uint8_t>(vector >> 8U) &&
        handler[offset + 3U] == static_cast<std::uint8_t>(vector);
}

bool decode_control_leaf(
    const runtime_rom::Image &image,
    std::uint16_t vector,
    std::uint16_t &target,
    std::uint16_t &address,
    std::uint8_t &value) noexcept {
    if (!read_system_word(image, vector, target)) {
        return false;
    }
    std::array<std::uint8_t, 9> bytes{};
    for (std::size_t index = 0; index < bytes.size(); ++index) {
        const auto candidate = static_cast<std::uint32_t>(target) +
            static_cast<std::uint32_t>(index);
        if (candidate > 0xFFFFU ||
            !read_system_byte(
                image,
                static_cast<std::uint16_t>(candidate),
                bytes[index])) {
            return false;
        }
    }
    if (bytes[0] != 0x34U || bytes[1] != 0x02U || bytes[2] != 0x86U ||
        bytes[4] != 0xB7U || bytes[7] != 0x35U || bytes[8] != 0x82U) {
        return false;
    }
    value = bytes[3];
    address = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(bytes[5]) << 8U) | bytes[6]);
    const std::uint16_t control_select = static_cast<std::uint16_t>(
        address & 0xFEF8U);
    return control_select == 0x80A0U;
}

bool decode_acknowledge_leaf(
    const runtime_rom::Image &image,
    RuntimeHostServicePlan &plan) noexcept {
    if (!read_system_word(image, kAcknowledgeVector, plan.acknowledge_target)) {
        return false;
    }
    std::array<std::uint8_t, 4> bytes{};
    for (std::size_t index = 0; index < bytes.size(); ++index) {
        const auto candidate = static_cast<std::uint32_t>(
            plan.acknowledge_target) + static_cast<std::uint32_t>(index);
        if (candidate > 0xFFFFU ||
            !read_system_byte(
                image,
                static_cast<std::uint16_t>(candidate),
                bytes[index])) {
            return false;
        }
    }
    if (bytes[0] != 0xB7U || bytes[3] != 0x39U) {
        return false;
    }
    plan.acknowledge_address = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(bytes[1]) << 8U) | bytes[2]);
    return plan.acknowledge_address == 0x8055U ||
        plan.acknowledge_address == 0x8155U;
}

bool decode_firq_entry(
    const runtime_rom::Image &image,
    RuntimeHostServicePlan &plan) noexcept {
    plan.firq_vector = kFIRQVector;
    if (!read_system_word(image, kFIRQVector, plan.firq_entry)) {
        return false;
    }
    std::array<std::uint8_t, 5> bytes{};
    for (std::size_t index = 0; index < bytes.size(); ++index) {
        const auto candidate = static_cast<std::uint32_t>(plan.firq_entry) +
            static_cast<std::uint32_t>(index);
        if (candidate > 0xFFFFU ||
            !read_system_byte(
                image,
                static_cast<std::uint16_t>(candidate),
                bytes[index])) {
            return false;
        }
    }
    if (bytes[0] != 0x1CU || bytes[1] != 0xEFU || bytes[2] != 0x16U) {
        return false;
    }
    const std::uint16_t raw_displacement = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(bytes[3]) << 8U) | bytes[4]);
    const std::int32_t displacement = raw_displacement < 0x8000U
        ? static_cast<std::int32_t>(raw_displacement)
        : static_cast<std::int32_t>(raw_displacement) - 0x10000;
    const std::int32_t destination =
        static_cast<std::int32_t>(plan.firq_entry) + 5 + displacement;
    plan.handler_address = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(destination) & 0xFFFFU);
    return plan.handler_address >= kProcessorSRAMStart &&
        plan.handler_address <= kProcessorSRAMEnd;
}

bool find_unique_foreground_call(
    const runtime_rom::Image &image,
    std::uint16_t slot,
    std::uint16_t &call_pc) noexcept {
    std::uint32_t count = 0;
    for (std::uint32_t address = kFixedSystemStart;
         address <= 0xFFFCU;
         ++address) {
        std::array<std::uint8_t, 4> bytes{};
        bool readable = true;
        for (std::size_t index = 0; index < bytes.size(); ++index) {
            readable = readable && read_system_byte(
                image,
                static_cast<std::uint16_t>(
                    address + static_cast<std::uint32_t>(index)),
                bytes[index]);
        }
        if (!readable || bytes[0] != 0xADU || bytes[1] != 0x9FU ||
            bytes[2] != static_cast<std::uint8_t>(slot >> 8U) ||
            bytes[3] != static_cast<std::uint8_t>(slot)) {
            continue;
        }
        ++count;
        call_pc = static_cast<std::uint16_t>(address);
    }
    return count == 1U;
}

bool decode_handler(
    const runtime_rom::Image &image,
    const NativeHostActivationResult &state,
    RuntimeHostServicePlan &plan) noexcept {
    if (!decode_firq_entry(image, plan) ||
        !decode_acknowledge_leaf(image, plan)) {
        return false;
    }

    std::array<std::uint8_t, kHandlerBytes> handler{};
    for (std::size_t index = 0; index < handler.size(); ++index) {
        const auto candidate = static_cast<std::uint32_t>(
            plan.handler_address) + static_cast<std::uint32_t>(index);
        if (candidate > kProcessorSRAMEnd ||
            !read_sram_byte(
                state,
                static_cast<std::uint16_t>(candidate),
                handler[index])) {
            return false;
        }
    }

    if (is_indirect_vector_call(handler, 0U, kAcknowledgeVector) &&
        handler[4] == 0x3BU) {
        plan.path = RuntimeHostServicePath::direct_acknowledgement;
        // FIRQ entry + ROM stub + JSR [FD76]; the leaf's extended STA commits
        // at 35E and the following RTI completes at 46E.
        plan.timing.acknowledge_commit_e = 35U;
        plan.timing.handler_complete_e = 46U;
        return true;
    }

    const std::uint16_t direct_store_address = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(handler[1]) << 8U) | handler[2]);
    if (handler[0] == 0xB7U &&
        direct_store_address == plan.acknowledge_address &&
        handler[3] == 0x3BU) {
        // ROM1 reset constructs this minimal STA-extended/RTI handler in SRAM.
        // Its operand must agree with the independently decoded FD76 leaf;
        // no compiled handler bytes or algorithm-specific fallback are used.
        plan.path = RuntimeHostServicePath::direct_acknowledgement;
        // FIRQ entry + ROM stub + installed STA-extended/RTI handler.
        plan.timing.acknowledge_commit_e = 23U;
        plan.timing.handler_complete_e = 29U;
        return true;
    }

    // Some installed handlers perform their complete service while still in
    // FIRQ context: read a retained PA word, choose a branch from its sign,
    // optionally delay and publish a PEL datum through FD2E, then acknowledge
    // and RTI. Decode the instruction graph and all operands independently;
    // the runtime executes the actual SRAM/ROM bytes, so neither branch data
    // nor loop timing is reduced to an algorithm-specific table.
    const auto word_at = [&handler](std::size_t offset) noexcept {
        return static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(handler[offset]) << 8U) |
            handler[offset + 1U]);
    };
    const auto branch_target = [&handler](std::size_t offset) noexcept {
        const auto raw = handler[offset + 1U];
        const auto displacement = raw < 0x80U
            ? static_cast<std::int32_t>(raw)
            : static_cast<std::int32_t>(raw) - 0x100;
        return static_cast<std::int32_t>(offset) + 2 + displacement;
    };
    if (is_two_byte_instruction(handler, 0U, 0x34U, 0x36U) &&
        is_indirect_vector_call(handler, 2U, kFixedPortReadVector) &&
        handler[6] == 0xFDU && handler[9] == 0x2BU &&
        branch_target(9U) == 37 && handler[11] == 0xCCU &&
        is_indirect_vector_call(handler, 14U, kDelayVector) &&
        handler[18] == 0x10U && handler[19] == 0x8EU &&
        handler[22] == 0xCCU &&
        is_indirect_vector_call(handler, 25U, kPelPublicationVector) &&
        handler[29] == 0xCCU && handler[32] == 0xFDU &&
        handler[35] == 0x20U && branch_target(35U) == 44 &&
        handler[37] == 0xFCU &&
        is_indirect_vector_call(handler, 40U, kAlternateStoreVector) &&
        is_indirect_vector_call(handler, 44U, kAcknowledgeVector) &&
        is_two_byte_instruction(handler, 48U, 0x35U, 0x36U) &&
        handler[50] == 0x3BU) {
        plan.path = RuntimeHostServicePath::interrupt_resident_execution;
        plan.has_interrupt_resident_service = true;
        plan.fixed_port_result_address = word_at(7U);
        plan.delay_count = word_at(12U);
        plan.publication_destination = word_at(20U);
        plan.publication_value = word_at(23U);
        plan.completion_value = word_at(30U);
        plan.completion_address = word_at(33U);
        plan.alternate_value_address = word_at(38U);
        if (plan.fixed_port_result_address < kProcessorSRAMStart ||
            plan.fixed_port_result_address >= kProcessorSRAMEnd ||
            plan.completion_address < kProcessorSRAMStart ||
            plan.completion_address >= kProcessorSRAMEnd ||
            plan.alternate_value_address < kProcessorSRAMStart ||
            plan.alternate_value_address >= kProcessorSRAMEnd ||
            !read_system_word(
                image,
                kFixedPortReadVector,
                plan.fixed_port_read_target) ||
            !read_system_word(image, kDelayVector, plan.delay_target) ||
            !read_system_word(
                image,
                kPelPublicationVector,
                plan.pel_publication_target) ||
            !read_system_word(
                image,
                kAlternateStoreVector,
                plan.alternate_store_target)) {
            return false;
        }
        return true;
    }

    // Decode the instruction contract one operation at a time. Keeping this
    // semantic avoids embedding any contiguous firmware signature/payload in
    // the application binary.
    if (!is_two_byte_instruction(handler, 0U, 0x34U, 0x36U) ||
        !is_two_byte_instruction(handler, 2U, 0x34U, 0x01U) ||
        !is_indirect_vector_call(handler, 4U, kControlLowVector) ||
        handler[8] != 0xFCU ||
        handler[12] != 0x15U || handler[13] != 0xCCU ||
        !is_indirect_vector_call(handler, 16U, kCallbackRegistrationVector) ||
        !is_indirect_vector_call(handler, 22U, kControlHighVector) ||
        !is_two_byte_instruction(handler, 26U, 0x35U, 0x01U) ||
        !is_two_byte_instruction(handler, 28U, 0x35U, 0x36U) ||
        !is_two_byte_instruction(handler, 30U, 0x32U, 0x61U) ||
        !is_two_byte_instruction(handler, 32U, 0x35U, 0x80U) ||
        !is_indirect_vector_call(handler, 34U, kAcknowledgeVector) ||
        !is_indirect_vector_call(handler, 38U, kControlHighVector) ||
        !is_two_byte_instruction(handler, 42U, 0x35U, 0x01U) ||
        !is_two_byte_instruction(handler, 44U, 0x35U, 0x36U) ||
        handler[46] != 0x3BU ||
        (handler[11] != 0x26U && handler[11] != 0x27U)) {
        return false;
    }

    plan.has_gate = true;
    plan.has_deferred_callback = true;
    plan.branch_opcode = handler[11];
    plan.gate_address = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(handler[9]) << 8U) | handler[10]);
    plan.linked_callback = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(handler[14]) << 8U) | handler[15]);
    plan.callback_slot = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(handler[20]) << 8U) | handler[21]);
    if (!read_sram_word(state, plan.gate_address, plan.gate_value) ||
        !read_sram_word(state, kRelocationAddress, plan.relocation) ||
        plan.callback_slot < kProcessorSRAMStart ||
        plan.callback_slot >= kProcessorSRAMEnd ||
        !read_system_word(
            image,
            kCallbackRegistrationVector,
            plan.callback_registration_target) ||
        !find_unique_foreground_call(
            image,
            plan.callback_slot,
            plan.foreground_call_pc)) {
        return false;
    }
    plan.runtime_callback = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(plan.linked_callback) + plan.relocation);
    const bool zero = plan.gate_value == 0U;
    plan.branch_taken = plan.branch_opcode == 0x27U ? zero : !zero;
    plan.path = plan.branch_taken
        ? RuntimeHostServicePath::direct_acknowledgement
        : RuntimeHostServicePath::deferred_foreground_callback;

    std::uint16_t low_address = 0;
    std::uint16_t high_address = 0;
    if (!decode_control_leaf(
            image,
            kControlLowVector,
            plan.control_low_target,
            low_address,
            plan.control_low_value) ||
        !decode_control_leaf(
            image,
            kControlHighVector,
            plan.control_high_target,
            high_address,
            plan.control_high_value) ||
        low_address != high_address || plan.control_low_value != 0U ||
        plan.control_high_value != 0xFFU) {
        return false;
    }
    plan.control_address = low_address;
    plan.has_control_envelope = true;
    plan.timing.control_low_commit_e = 60U;
    if (plan.path == RuntimeHostServicePath::direct_acknowledgement) {
        plan.timing.acknowledge_commit_e = 94U;
        plan.timing.control_high_commit_e = 124U;
        plan.timing.handler_complete_e = 155U;
    } else {
        plan.timing.callback_registration_complete_e = 153U;
        plan.timing.control_high_commit_e = 178U;
        plan.timing.handler_complete_e = 215U;
    }
    return true;
}

RuntimeHostServiceStatus transport_status(
    NativeHostTransportStatus status) noexcept {
    switch (status) {
    case NativeHostTransportStatus::accepted:
        return RuntimeHostServiceStatus::ok;
    case NativeHostTransportStatus::unavailable:
        return RuntimeHostServiceStatus::transport_unavailable;
    case NativeHostTransportStatus::fault:
        return RuntimeHostServiceStatus::transport_fault;
    }
    return RuntimeHostServiceStatus::transport_fault;
}

void set_transport_boundary(
    NativeHostActivationResult &state,
    std::uint16_t address) noexcept {
    state.status = NativeHostStatus::boundary;
    state.boundary = {};
    state.boundary.kind = NativeHostBoundaryKind::host_transport_provider;
    state.boundary.address = address;
    state.boundary.has_address = true;
}

RuntimeHostServiceStatus advance_service_timing(
    NativeHostActivationResult &state,
    const NativeHostActivationOptions &options,
    std::uint64_t service_base_e,
    std::uint16_t service_offset_e,
    std::uint64_t instruction,
    std::uint16_t pc,
    std::uint8_t opcode,
    std::uint16_t address,
    m6809::MemoryAccess access,
    m6809::TimingPoint point,
    std::uint8_t instruction_e_cycles = 0U) noexcept {
    if (service_offset_e == 0U ||
        service_base_e > std::numeric_limits<std::uint64_t>::max() -
            service_offset_e) {
        set_transport_boundary(state, address);
        return RuntimeHostServiceStatus::transport_fault;
    }
    const auto absolute_e = service_base_e + service_offset_e;
    const auto instruction_start_e =
        instruction_e_cycles <= service_offset_e
        ? absolute_e - instruction_e_cycles
        : service_base_e;
    const bool data_access = point == m6809::TimingPoint::data_access;
    const NativeHostCycleEvent event{
        instruction,
        instruction_start_e,
        absolute_e,
        pc,
        opcode,
        address,
        instruction_e_cycles,
        static_cast<std::uint8_t>(
            data_access ? instruction_e_cycles : 0U),
        0U,
        static_cast<std::uint8_t>(data_access ? 1U : 0U),
        access,
        point,
        false,
    };
    const auto provider_status = options.transport_provider == nullptr
        ? NativeHostTransportStatus::accepted
        : options.transport_provider->on_host_cycle(event);
    const auto status = transport_status(provider_status);
    if (status != RuntimeHostServiceStatus::ok) {
        set_transport_boundary(state, address);
        return status;
    }
    state.e_cycles = absolute_e;
    return RuntimeHostServiceStatus::ok;
}

RuntimeHostServiceStatus append_control_write(
    NativeHostActivationResult &state,
    const NativeHostActivationOptions &options,
    std::uint16_t target,
    std::uint16_t address,
    std::uint8_t value,
    std::uint64_t instruction) {
    const std::uint64_t event_sequence = next_event_sequence(state);
    const auto pc_after_operand = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(target) + 7U);
    state.mmio_writes.push_back(NativeMMIOWrite{
        static_cast<std::uint64_t>(state.mmio_writes.size()),
        event_sequence,
        instruction,
        pc_after_operand,
        address,
        value,
        NativeMMIOWriteKind::control_latch,
    });
    const auto output = static_cast<std::uint8_t>(address & 0x0007U);
    const auto mask = static_cast<std::uint8_t>(1U << output);
    const bool previous_known =
        (state.control_output_known_mask & mask) != 0U;
    const bool previous = (state.control_output_value_mask & mask) != 0U;
    const bool current = value != 0U;
    state.control_latch_writes.push_back(NativeControlLatchWrite{
        static_cast<std::uint64_t>(state.control_latch_writes.size()),
        event_sequence,
        instruction,
        pc_after_operand,
        address,
        output,
        current,
        previous_known,
        previous,
    });
    state.control_output_known_mask = static_cast<std::uint8_t>(
        state.control_output_known_mask | mask);
    if (current) {
        state.control_output_value_mask = static_cast<std::uint8_t>(
            state.control_output_value_mask | mask);
    } else {
        state.control_output_value_mask = static_cast<std::uint8_t>(
            state.control_output_value_mask &
            static_cast<std::uint8_t>(~mask));
    }
    const auto provider_status = options.transport_provider == nullptr
        ? NativeHostTransportStatus::accepted
        : options.transport_provider->on_control_latch_write(
              state.control_latch_writes.back());
    const auto status = transport_status(provider_status);
    if (status != RuntimeHostServiceStatus::ok) {
        set_transport_boundary(state, address);
    }
    return status;
}

bool append_callback_registration(
    NativeHostActivationResult &state,
    const RuntimeHostServicePlan &plan,
    const RuntimeHostServiceRequest &request) {
    if (!write_sram_word(
            state,
            plan.callback_slot,
            plan.runtime_callback)) {
        return false;
    }
    const std::uint64_t event_sequence = next_event_sequence(state);
    const std::uint64_t instruction = 13U;
    const auto call_pc = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(plan.handler_address) + 16U);
    state.abi_events.push_back(NativeHostABIEvent{
        static_cast<std::uint64_t>(state.abi_events.size()),
        event_sequence,
        instruction,
        call_pc,
        kCallbackRegistrationVector,
        plan.callback_registration_target,
        plan.linked_callback,
        request.callback_registers.x,
        request.callback_registers.y,
        request.callback_registers.u,
    });
    state.registered_callbacks.push_back(NativeRegisteredCallback{
        static_cast<std::uint64_t>(state.registered_callbacks.size()),
        event_sequence,
        instruction,
        call_pc,
        plan.callback_slot,
        plan.linked_callback,
        plan.runtime_callback,
    });
    return true;
}

RuntimeHostServiceStatus append_acknowledgement(
    NativeHostActivationResult &state,
    const NativeHostActivationOptions &options,
    const RuntimeHostServicePlan &plan,
    std::uint8_t value,
    std::uint64_t instruction) {
    const std::uint64_t event_sequence = next_event_sequence(state);
    const auto pc_after_operand = static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(plan.acknowledge_target) + 3U);
    state.mmio_writes.push_back(NativeMMIOWrite{
        static_cast<std::uint64_t>(state.mmio_writes.size()),
        event_sequence,
        instruction,
        pc_after_operand,
        plan.acknowledge_address,
        value,
        NativeMMIOWriteKind::pelfirq_acknowledge,
    });
    state.pelfirq_acknowledgements.push_back(
        NativePelFIRQAcknowledgement{
            static_cast<std::uint64_t>(
                state.pelfirq_acknowledgements.size()),
            event_sequence,
            instruction,
            pc_after_operand,
            plan.acknowledge_address,
            value,
        });
    state.pelfirq_known = true;
    state.pelfirq_pending = false;
    const auto provider_status = options.transport_provider == nullptr
        ? NativeHostTransportStatus::accepted
        : options.transport_provider->on_pelfirq_acknowledgement(
              state.pelfirq_acknowledgements.back());
    const auto status = transport_status(provider_status);
    if (status != RuntimeHostServiceStatus::ok) {
        set_transport_boundary(state, plan.acknowledge_address);
    }
    return status;
}

}  // namespace

RuntimeHostServiceStatus resolve_runtime_host_service_plan(
    const runtime_rom::Image &image,
    const NativeHostActivationResult &initialized,
    RuntimeHostServicePlan &out) noexcept {
    if (initialized.algorithm_id == 0U) {
        return RuntimeHostServiceStatus::invalid_argument;
    }
    const bool completed =
        initialized.status == NativeHostStatus::returned &&
        initialized.boundary.kind == NativeHostBoundaryKind::none;
    const bool committed_transport_pause =
        initialized.status == NativeHostStatus::boundary &&
        (initialized.boundary.kind ==
             NativeHostBoundaryKind::host_transport_provider ||
         initialized.boundary.kind ==
             NativeHostBoundaryKind::brain_port_provider) &&
        initialized.boundary.has_value &&
        ((initialized.boundary.kind ==
              NativeHostBoundaryKind::host_transport_provider &&
          initialized.boundary.value == static_cast<std::uint8_t>(
              NativeHostTransportStatus::unavailable) &&
          initialized.boundary.core_status == m6809::Status::ok) ||
         (initialized.boundary.kind ==
              NativeHostBoundaryKind::brain_port_provider &&
          initialized.boundary.value == static_cast<std::uint8_t>(
              NativeHostReadbackStatus::unavailable) &&
          initialized.boundary.core_status == m6809::Status::paused));
    if (!completed && !committed_transport_pause) {
        return RuntimeHostServiceStatus::activation_not_ready;
    }
    if (image.system_rom.size() != kSystemROMBytes) {
        return RuntimeHostServiceStatus::rom_contract_mismatch;
    }
    RuntimeHostServicePlan candidate{};
    if (!decode_handler(image, initialized, candidate)) {
        return RuntimeHostServiceStatus::handler_contract_mismatch;
    }
    out = candidate;
    return RuntimeHostServiceStatus::ok;
}

RuntimeHostServiceExecution run_runtime_host_service(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &initialized,
    const RuntimeHostServiceRequest &request) {
    RuntimeHostServiceExecution execution;
    execution.host.result = initialized;
    execution.host.trace_begin = native_host_trace_cursor(initialized);
    auto &state = execution.host.result;
    const bool resume_suspended_activation =
        initialized.status == NativeHostStatus::boundary &&
        (initialized.boundary.kind ==
             NativeHostBoundaryKind::host_transport_provider ||
         initialized.boundary.kind ==
             NativeHostBoundaryKind::brain_port_provider);

    if (options.algorithm_id == 0U ||
        options.algorithm_id != initialized.algorithm_id ||
        options.catalog_index != initialized.catalog_index ||
        request.callback_max_instructions == 0U ||
        request.callback_registers.s < 2U) {
        execution.status = RuntimeHostServiceStatus::invalid_argument;
        return execution;
    }
    const auto plan_status = resolve_runtime_host_service_plan(
        image,
        initialized,
        execution.plan);
    if (plan_status != RuntimeHostServiceStatus::ok) {
        execution.status = plan_status;
        return execution;
    }
    if (!request.pelfirq_pending) {
        execution.status = RuntimeHostServiceStatus::no_request;
        return execution;
    }

    const std::uint64_t service_base_e = state.e_cycles;
    state.pelfirq_known = true;
    state.pelfirq_pending = true;

    if (execution.plan.path ==
        RuntimeHostServicePath::interrupt_resident_execution) {
        const std::size_t acknowledgements_before =
            state.pelfirq_acknowledgements.size();
        auto interrupt = run_native_host_firq_handler(
            image,
            options,
            state,
            execution.plan.firq_entry,
            request.callback_max_instructions);
        interrupt.trace_begin = execution.host.trace_begin;
        execution.host = std::move(interrupt);
        execution.interrupt_handler_executed = true;
        auto &final_state = execution.host.result;
        if (final_state.status != NativeHostStatus::returned ||
            final_state.boundary.kind != NativeHostBoundaryKind::none) {
            execution.status =
                RuntimeHostServiceStatus::interrupt_handler_failed;
            return execution;
        }
        if (final_state.pelfirq_acknowledgements.size() !=
                acknowledgements_before + 1U ||
            final_state.pelfirq_acknowledgements.back().address !=
                execution.plan.acknowledge_address ||
            !final_state.pelfirq_known || final_state.pelfirq_pending) {
            execution.status =
                RuntimeHostServiceStatus::acknowledgement_missing;
            return execution;
        }
        execution.acknowledged = true;

        // RTI has already proven the hardware frame balanced by reaching the
        // interrupted PC. Preserve all SRAM/MMIO/FD2E effects and elapsed E
        // cycles, while returning the owning activation's exact resume cursor
        // (or its completed safe-point marker) to the caller.
        final_state.status = initialized.status;
        final_state.boundary = initialized.boundary;
        final_state.instructions = initialized.instructions;
        final_state.final_state = initialized.final_state;
        final_state.final_brain_page = initialized.final_brain_page;
        final_state.entry_pc = initialized.entry_pc;
        execution.status = RuntimeHostServiceStatus::ok;
        return execution;
    }

    if (execution.plan.has_control_envelope) {
        const auto timing_status = advance_service_timing(
            state,
            options,
            service_base_e,
            execution.plan.timing.control_low_commit_e,
            7U,
            static_cast<std::uint16_t>(
                execution.plan.control_low_target + 4U),
            0xB7U,
            execution.plan.control_address,
            m6809::MemoryAccess::write,
            m6809::TimingPoint::data_access,
            5U);
        if (timing_status != RuntimeHostServiceStatus::ok) {
            execution.status = timing_status;
            return execution;
        }
        const auto low_status = append_control_write(
            state,
            options,
            execution.plan.control_low_target,
            execution.plan.control_address,
            execution.plan.control_low_value,
            7U);
        if (low_status != RuntimeHostServiceStatus::ok) {
            execution.status = low_status;
            return execution;
        }
    }

    if (execution.plan.path ==
        RuntimeHostServicePath::direct_acknowledgement) {
        const auto acknowledge_timing = advance_service_timing(
            state,
            options,
            service_base_e,
            execution.plan.timing.acknowledge_commit_e,
            13U,
            !execution.plan.has_control_envelope &&
                    execution.plan.timing.handler_complete_e == 29U
                ? execution.plan.handler_address
                : execution.plan.acknowledge_target,
            0xB7U,
            execution.plan.acknowledge_address,
            m6809::MemoryAccess::write,
            m6809::TimingPoint::data_access,
            5U);
        if (acknowledge_timing != RuntimeHostServiceStatus::ok) {
            execution.status = acknowledge_timing;
            return execution;
        }
        const auto ack_status = append_acknowledgement(
            state,
            options,
            execution.plan,
            request.direct_acknowledge_value,
            13U);
        execution.acknowledged = ack_status == RuntimeHostServiceStatus::ok;
        if (ack_status != RuntimeHostServiceStatus::ok) {
            execution.status = ack_status;
            return execution;
        }
        if (execution.plan.has_control_envelope) {
            const auto timing_status = advance_service_timing(
                state,
                options,
                service_base_e,
                execution.plan.timing.control_high_commit_e,
                18U,
                static_cast<std::uint16_t>(
                    execution.plan.control_high_target + 4U),
                0xB7U,
                execution.plan.control_address,
                m6809::MemoryAccess::write,
                m6809::TimingPoint::data_access,
                5U);
            if (timing_status != RuntimeHostServiceStatus::ok) {
                execution.status = timing_status;
                return execution;
            }
            const auto high_status = append_control_write(
                state,
                options,
                execution.plan.control_high_target,
                execution.plan.control_address,
                execution.plan.control_high_value,
                18U);
            if (high_status != RuntimeHostServiceStatus::ok) {
                execution.status = high_status;
                return execution;
            }
        }
        const auto complete_timing = advance_service_timing(
            state,
            options,
            service_base_e,
            execution.plan.timing.handler_complete_e,
            execution.plan.has_control_envelope ? 19U : 14U,
            static_cast<std::uint16_t>(
                execution.plan.handler_address +
                (execution.plan.has_control_envelope
                     ? 46U
                     : execution.plan.timing.handler_complete_e == 29U
                         ? 3U
                         : 4U)),
            0x3BU,
            0U,
            m6809::MemoryAccess::none,
            m6809::TimingPoint::instruction_complete);
        if (complete_timing != RuntimeHostServiceStatus::ok) {
            execution.status = complete_timing;
            return execution;
        }
        execution.status = RuntimeHostServiceStatus::ok;
        if (execution.plan.has_gate) {
            static_cast<void>(read_sram_word(
                state,
                execution.plan.gate_address,
                execution.final_gate_value));
            static_cast<void>(read_sram_word(
                state,
                execution.plan.callback_slot,
                execution.final_callback_slot_value));
        }
        return execution;
    }

    if (execution.plan.path !=
            RuntimeHostServicePath::deferred_foreground_callback ||
        !execution.plan.has_deferred_callback) {
        execution.status = RuntimeHostServiceStatus::handler_contract_mismatch;
        return execution;
    }
    if (execution.plan.runtime_callback > 0x3FFFU) {
        execution.status = RuntimeHostServiceStatus::callback_out_of_range;
        return execution;
    }
    if (!append_callback_registration(state, execution.plan, request)) {
        execution.status = RuntimeHostServiceStatus::handler_contract_mismatch;
        return execution;
    }
    const auto registration_timing = advance_service_timing(
        state,
        options,
        service_base_e,
        execution.plan.timing.callback_registration_complete_e,
        13U,
        static_cast<std::uint16_t>(execution.plan.handler_address + 16U),
        0xADU,
        0U,
        m6809::MemoryAccess::none,
        m6809::TimingPoint::instruction_complete);
    if (registration_timing != RuntimeHostServiceStatus::ok) {
        execution.status = registration_timing;
        return execution;
    }
    if (execution.plan.has_control_envelope) {
        const auto timing_status = advance_service_timing(
            state,
            options,
            service_base_e,
            execution.plan.timing.control_high_commit_e,
            18U,
            static_cast<std::uint16_t>(
                execution.plan.control_high_target + 4U),
            0xB7U,
            execution.plan.control_address,
            m6809::MemoryAccess::write,
            m6809::TimingPoint::data_access,
            5U);
        if (timing_status != RuntimeHostServiceStatus::ok) {
            execution.status = timing_status;
            return execution;
        }
        const auto high_status = append_control_write(
            state,
            options,
            execution.plan.control_high_target,
            execution.plan.control_address,
            execution.plan.control_high_value,
            18U);
        if (high_status != RuntimeHostServiceStatus::ok) {
            execution.status = high_status;
            return execution;
        }
    }
    const auto complete_timing = advance_service_timing(
        state,
        options,
        service_base_e,
        execution.plan.timing.handler_complete_e,
        19U,
        static_cast<std::uint16_t>(execution.plan.handler_address + 32U),
        0x35U,
        0U,
        m6809::MemoryAccess::none,
        m6809::TimingPoint::instruction_complete);
    if (complete_timing != RuntimeHostServiceStatus::ok) {
        execution.status = complete_timing;
        return execution;
    }

    const std::size_t acknowledgements_before =
        state.pelfirq_acknowledgements.size();
    NativeHostCallbackInvocation invocation{};
    invocation.address = execution.plan.runtime_callback;
    invocation.max_instructions = request.callback_max_instructions;
    invocation.registers = request.callback_registers;
    auto callback = run_native_host_callback(
        image,
        options,
        state,
        invocation);
    callback.trace_begin = execution.host.trace_begin;
    execution.host = std::move(callback);
    execution.callback_invoked = true;

    auto &final_state = execution.host.result;
    if (final_state.status != NativeHostStatus::returned ||
        final_state.boundary.kind != NativeHostBoundaryKind::none) {
        execution.status = RuntimeHostServiceStatus::callback_failed;
        return execution;
    }
    if (final_state.pelfirq_acknowledgements.size() !=
            acknowledgements_before + 1U ||
        final_state.pelfirq_acknowledgements.back().address !=
            execution.plan.acknowledge_address ||
        !final_state.pelfirq_known || final_state.pelfirq_pending) {
        execution.status = RuntimeHostServiceStatus::acknowledgement_missing;
        return execution;
    }
    execution.acknowledged = true;
    if (!read_sram_word(
            final_state,
            execution.plan.gate_address,
            execution.final_gate_value)) {
        execution.status = RuntimeHostServiceStatus::handler_contract_mismatch;
        return execution;
    }
    const bool final_gate_zero = execution.final_gate_value == 0U;
    const bool final_branch_taken = execution.plan.branch_opcode == 0x27U
        ? final_gate_zero
        : !final_gate_zero;
    if (!final_branch_taken) {
        execution.status = RuntimeHostServiceStatus::gate_not_armed;
        return execution;
    }
    if (!read_sram_word(
            final_state,
            execution.plan.callback_slot,
            execution.final_callback_slot_value)) {
        execution.status = RuntimeHostServiceStatus::handler_contract_mismatch;
        return execution;
    }
    if (resume_suspended_activation) {
        // The foreground callback models work selected by the FIRQ handler,
        // but the interrupted activation resumes with its own preserved CPU
        // frame. Its default callback stack descends from $6500 and can
        // overlap the still-live mainline frame above the suspended S. The
        // real foreground dispatch cannot run on top of that interrupted
        // frame; retain non-stack callback effects while transactionally
        // restoring exactly the overlapping live SRAM stack interval.
        const auto suspended_s = initialized.final_state.s;
        const auto callback_s = request.callback_registers.s;
        if (suspended_s >= kProcessorSRAMStart &&
            suspended_s <= kProcessorSRAMEnd &&
            callback_s > suspended_s &&
            callback_s <= static_cast<std::uint16_t>(
                kProcessorSRAMEnd + 1U)) {
            for (std::uint32_t address = suspended_s;
                 address < callback_s;
                 ++address) {
                const auto offset = static_cast<std::size_t>(
                    address - kProcessorSRAMStart);
                final_state.processor_sram[offset] =
                    initialized.processor_sram[offset];
            }
        }
        // Retain every callback event and non-stack side effect while
        // restoring only the suspended mainline execution cursor/marker.
        final_state.status = initialized.status;
        final_state.boundary = initialized.boundary;
        final_state.instructions = initialized.instructions;
        final_state.final_state = initialized.final_state;
        final_state.final_brain_page = initialized.final_brain_page;
        final_state.entry_pc = initialized.entry_pc;
    }
    execution.status = RuntimeHostServiceStatus::ok;
    return execution;
}

const char *runtime_host_service_status_message(
    RuntimeHostServiceStatus status) noexcept {
    switch (status) {
    case RuntimeHostServiceStatus::ok: return "ok";
    case RuntimeHostServiceStatus::no_request: return "no PEL FIRQ request";
    case RuntimeHostServiceStatus::invalid_argument:
        return "invalid runtime host-service argument";
    case RuntimeHostServiceStatus::activation_not_ready:
        return "host activation is not ready";
    case RuntimeHostServiceStatus::rom_contract_mismatch:
        return "system ROM FIRQ/ABI contract mismatch";
    case RuntimeHostServiceStatus::handler_contract_mismatch:
        return "installed PEL FIRQ handler contract mismatch";
    case RuntimeHostServiceStatus::callback_out_of_range:
        return "deferred host callback is outside the linked ROM window";
    case RuntimeHostServiceStatus::callback_failed:
        return "deferred host callback failed";
    case RuntimeHostServiceStatus::interrupt_handler_failed:
        return "interrupt-resident host service failed";
    case RuntimeHostServiceStatus::acknowledgement_missing:
        return "deferred host callback did not acknowledge PEL FIRQ";
    case RuntimeHostServiceStatus::gate_not_armed:
        return "deferred host callback did not arm the direct-acknowledgement gate";
    case RuntimeHostServiceStatus::transport_unavailable:
        return "runtime host transport is unavailable";
    case RuntimeHostServiceStatus::transport_fault:
        return "runtime host transport failed";
    }
    return "unknown runtime host-service status";
}

}  // namespace h3000::activation
