#ifndef H3000_RUNTIME_HOST_SERVICE_HPP
#define H3000_RUNTIME_HOST_SERVICE_HPP

#include "activation/native_host_activation.hpp"
#include "rom/runtime_rom.hpp"

#include <cstdint>

namespace h3000::activation {

// This is a program-selection/UI safe-point service. The underlying callback
// executor copies cumulative trace vectors and may allocate; it must never be
// called from the fixed-time audio render callback.
enum class RuntimeHostServiceStatus : std::uint8_t {
    ok,
    no_request,
    invalid_argument,
    activation_not_ready,
    rom_contract_mismatch,
    handler_contract_mismatch,
    callback_out_of_range,
    callback_failed,
    interrupt_handler_failed,
    acknowledgement_missing,
    gate_not_armed,
    transport_unavailable,
    transport_fault,
};

enum class RuntimeHostServicePath : std::uint8_t {
    none,
    direct_acknowledgement,
    deferred_foreground_callback,
    interrupt_resident_execution,
};

// Cumulative E-cycle landmarks decoded from the installed SRAM handler and
// its ROM vector leaves. Zero means that the selected handler path has no such
// operation, or that its duration is data-dependent and must be obtained from
// exact interrupt execution. Offsets are relative to the accepted FIRQ
// instruction boundary.
struct RuntimeHostServiceTimingPlan {
    std::uint16_t control_low_commit_e = 0;
    std::uint16_t callback_registration_complete_e = 0;
    std::uint16_t acknowledge_commit_e = 0;
    std::uint16_t control_high_commit_e = 0;
    std::uint16_t handler_complete_e = 0;
};

// All addresses below are decoded from the caller-owned ROM/SRAM image. The
// service contains no algorithm-id-to-callback table.
struct RuntimeHostServicePlan {
    RuntimeHostServicePath path = RuntimeHostServicePath::none;
    std::uint16_t firq_vector = 0xFFF6U;
    std::uint16_t firq_entry = 0;
    std::uint16_t handler_address = 0;
    std::uint16_t gate_address = 0;
    std::uint16_t gate_value = 0;
    std::uint16_t callback_slot = 0;
    std::uint16_t foreground_call_pc = 0;
    std::uint16_t linked_callback = 0;
    std::uint16_t relocation = 0;
    std::uint16_t runtime_callback = 0;
    std::uint16_t callback_registration_target = 0;
    std::uint16_t acknowledge_target = 0;
    std::uint16_t acknowledge_address = 0;
    std::uint16_t fixed_port_read_target = 0;
    std::uint16_t delay_target = 0;
    std::uint16_t pel_publication_target = 0;
    std::uint16_t alternate_store_target = 0;
    std::uint16_t fixed_port_result_address = 0;
    std::uint16_t alternate_value_address = 0;
    std::uint16_t publication_destination = 0;
    std::uint16_t publication_value = 0;
    std::uint16_t completion_address = 0;
    std::uint16_t completion_value = 0;
    std::uint16_t delay_count = 0;
    std::uint16_t control_address = 0;
    std::uint16_t control_low_target = 0;
    std::uint16_t control_high_target = 0;
    std::uint8_t branch_opcode = 0;
    std::uint8_t control_low_value = 0;
    std::uint8_t control_high_value = 0;
    bool branch_taken = false;
    bool has_gate = false;
    bool has_deferred_callback = false;
    bool has_interrupt_resident_service = false;
    bool has_control_envelope = false;
    RuntimeHostServiceTimingPlan timing{};
};

struct RuntimeHostServiceRequest {
    bool pelfirq_pending = false;
    std::uint64_t callback_max_instructions = 2'000'000U;
    // The recovered deferred services preserve their caller registers. The
    // default caller starts from the exact ROM1 reset stack ABI; callers with
    // a captured foreground state can still replace the complete register set.
    m6809::State callback_registers{
        0U,
        0U,
        0U,
        0U,
        0U,
        0U,
        kUpgradeOSUserStack,
        kUpgradeOSSystemStack,
        0U};
    // The direct FD76 leaf stores A to $8055; U61 uses the access itself to
    // clear U216, so the byte is electrically irrelevant but trace-visible.
    std::uint8_t direct_acknowledge_value = 0;
};

struct RuntimeHostServiceExecution {
    RuntimeHostServiceStatus status =
        RuntimeHostServiceStatus::invalid_argument;
    RuntimeHostServicePlan plan{};
    // Cumulative host state. trace_begin always points at the caller's input
    // cursor, so the suffix includes the modeled FIRQ prefix and the exact
    // ROM-executed foreground callback.
    NativeHostCallbackExecution host{};
    bool callback_invoked = false;
    bool interrupt_handler_executed = false;
    bool acknowledged = false;
    std::uint16_t final_gate_value = 0;
    std::uint16_t final_callback_slot_value = 0;
};

// Pure, allocation-free decoder for program-selection orchestration. It lets
// the machine advance until U216 is actually pending only when the installed
// handler has an armed deferred path; no algorithm-id timing table is needed.
// `out` is unchanged on failure.
RuntimeHostServiceStatus resolve_runtime_host_service_plan(
    const runtime_rom::Image &image,
    const NativeHostActivationResult &initialized,
    RuntimeHostServicePlan &out) noexcept;

// Decode the exact U216 vector and the installed processor-SRAM handler, then
// service one pending request. A nonzero/zero gate follows the handler's real
// BEQ/BNE branch. Deferred work is invoked only through the ROM-derived
// foreground slot and run_native_host_callback(), so FD2E publications reach
// options.transport_provider at their exact host-instruction boundaries.
//
// The input activation is never mutated. Callers must commit execution.host
// only when status is `ok` (or retain the input on every failure).
RuntimeHostServiceExecution run_runtime_host_service(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &initialized,
    const RuntimeHostServiceRequest &request);

const char *runtime_host_service_status_message(
    RuntimeHostServiceStatus status) noexcept;

}  // namespace h3000::activation

#endif  // H3000_RUNTIME_HOST_SERVICE_HPP
