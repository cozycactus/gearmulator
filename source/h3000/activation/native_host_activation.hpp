#ifndef H3000_NATIVE_HOST_ACTIVATION_HPP
#define H3000_NATIVE_HOST_ACTIVATION_HPP

#include "catalog_state_mapper.hpp"
#include "host_activation_resolver.hpp"
#include "m6809/m6809_core.hpp"
#include "rom/runtime_rom.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace h3000::activation {

inline constexpr std::size_t kProcessorSRAMBytes = 0x2000U;
inline constexpr std::size_t kPresetNVRAMBytes = 0x2000U;
inline constexpr std::size_t kPelCount = 3U;
inline constexpr std::size_t kPelDataWords = 144U;
inline constexpr std::size_t kPelDataKnownBytes =
    (kPelDataWords + 7U) / 8U;

// Upgrade ROM1 reset establishes this stack ABI at $841C-$8422 before any
// program initializer can run. Several exact ROM callbacks pass operands via
// U, so a generic/reset-value stack is observably wrong (IDs 122/123 read
// fixed-ROM bytes after underflow instead of their caller-owned operands).
inline constexpr std::uint16_t kUpgradeOSSystemStack = 0x6500U;
inline constexpr std::uint16_t kUpgradeOSUserStack = 0x6570U;

enum class NativeHostStatus : std::uint8_t {
    returned,
    invalid_argument,
    resolve_error,
    invalid_rom_set,
    catalog_error,
    memory_error,
    stack_error,
    hook_error,
    unsupported_opcode,
    unsupported_indexed_mode,
    unsupported_register,
    register_width_mismatch,
    instruction_budget,
    boundary,
};

enum class NativeHostBoundaryKind : std::uint8_t {
    none,
    invalid_argument,
    resolve,
    rom_image,
    catalog_range,
    catalog_inline_list,
    unknown_mmio_read,
    unknown_mmio_write,
    brain_port_read,
    brain_port_protocol,
    memory_device,
    stack,
    hook,
    opcode,
    indexed_mode,
    transfer_register,
    register_width,
    instruction_budget,
    front_panel_fader_state,
    pel_load,
    pel_publish,
    pel_load_selector,
    pel_load_record,
    pel_publish_transport,
    brain_port_provider,
    host_transport_provider,
};

enum class NativeMMIOWriteKind : std::uint8_t {
    page_latch,
    brain_port_high,
    brain_port_low,
    unknown,
    fader_capture,
    control_latch,
    pelfirq_acknowledge,
    lcd_phase,
};

enum class NativeBusPublicationRole : std::uint8_t {
    unclassified,
    fd2e_cache_redrive,
    fd2e_publication,
};

enum class NativeHostReadbackStatus : std::uint8_t {
    value,
    unavailable,
    fault,
};

enum class NativeHostReadbackSource : std::uint8_t {
    fixed_fixture,
    provider,
};

struct NativeHostPortReadRequest {
    std::uint64_t sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t port = 0;
};

// Cumulative host E/Q timing supplied before each modeled data-bus commit and
// at every completed instruction. The H3000 derives one 6809 E cycle from
// four TMS32010 instruction clocks, so a live provider can advance the three
// PELs without an empirical instruction-ratio fixture.
struct NativeHostCycleEvent {
    std::uint64_t instruction = 0;
    std::uint64_t instruction_start_e = 0;
    std::uint64_t absolute_e = 0;
    std::uint16_t pc = 0;
    std::uint16_t opcode = 0;
    std::uint16_t address = 0;
    std::uint8_t instruction_e_cycles = 0;
    std::uint8_t e_offset = 0;
    std::uint8_t byte_ordinal = 0;
    std::uint8_t byte_count = 0;
    m6809::MemoryAccess access = m6809::MemoryAccess::none;
    m6809::TimingPoint point = m6809::TimingPoint::instruction_complete;
    // True on a real FD2E write into the paged U212/U213 host transport
    // window. A live receiver may hold 6809 MRDY before this byte commits
    // while the independent PEL clock continues to consume the old latch.
    bool fd2e_latch_write = false;
};

class NativeHostReadbackProvider {
public:
    virtual ~NativeHostReadbackProvider() = default;
    virtual NativeHostReadbackStatus read_fixed_port(
        const NativeHostPortReadRequest &request,
        std::uint16_t &value) noexcept = 0;
};

class NativeHostTransportProvider;

// Shared build/apply status. Snapshot construction is transactional: `out`
// is unchanged on every non-ok result. Machine application likewise validates
// the complete snapshot before mutating any PEL or physical-bus state.
enum class NativeSnapshotStatus : std::uint8_t {
    ok,
    invalid_argument,
    activation_not_ready,
    pending_transport,
    pel_not_released,
    invalid_event_order,
    program_plan_mismatch,
    pel_data_transport_mismatch,
    unknown_control_action,
    unsupported_port_write,
    machine_not_loaded,
    machine_already_primed,
    machine_snapshot_already_applied,
    machine_algorithm_mismatch,
    delay_capacity,
    sample_clock_configuration,
    machine_apply_fault,
    out_of_memory,
};

struct NativeHostActivationOptions {
    std::uint32_t algorithm_id = 0;
    std::uint32_t catalog_index = kDefaultAlgorithmCatalog;
    // id118's exact ROM path returns after 861,453 instructions. Keep a
    // finite guard comfortably above every proved Upgrade algorithm.
    std::uint64_t max_instructions = 2'000'000U;
    std::uint16_t return_pc = 0x83FEU;
    std::uint16_t initial_readback_word = 0;
    std::uint8_t quick_status = 0x41U;
    std::uint8_t open_bus = 0xFFU;
    // Isolated module conformance deliberately starts with cleared processor
    // SRAM. Production program selection instead opts into the real ROM1
    // reset baseline: the implementation decodes the FIRQ vector, FD76 leaf,
    // and a matching boot-time SRAM installer from the caller-owned ROM, then
    // applies only the bytes emitted by that installer. No handler payload is
    // compiled into the emulator.
    bool initialize_rom_boot_firq_handler = false;
    std::array<std::uint16_t, 8> fixed_port_read_values{};
    std::uint8_t fixed_port_read_known_mask = 0;
    NativeHostReadbackProvider *readback_provider = nullptr;
    // Optional ordered coexecution bridge. Unlike a final D-RAM snapshot,
    // these callbacks occur at the exact host instruction that performed the
    // transfer, allowing a live three-PEL service to wait for the real ROM
    // receiver boundary before accepting it.
    NativeHostTransportProvider *transport_provider = nullptr;
};

// Exact register contract for one linked host callback. The callback address
// is resolved by the caller from its user-supplied ROM; no callback payload or
// sampler entry address is compiled into the emulator.
struct NativeHostCallbackInvocation {
    std::uint16_t address = 0;
    std::uint16_t return_pc = 0x83FEU;
    std::uint64_t max_instructions = 2'000'000U;
    m6809::State registers{
        0U,
        0U,
        0U,
        0U,
        0U,
        0U,
        kUpgradeOSUserStack,
        kUpgradeOSSystemStack,
        0U};
};

struct NativeHostBoundary {
    NativeHostBoundaryKind kind = NativeHostBoundaryKind::none;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint16_t opcode = 0;
    std::uint16_t abi_vector = 0;
    std::uint16_t abi_target = 0;
    std::uint16_t d = 0;
    std::uint16_t x = 0;
    std::uint16_t y = 0;
    std::uint16_t u = 0;
    std::uint8_t value = 0;
    bool has_address = false;
    bool has_value = false;
    bool has_abi = false;
    m6809::Status core_status = m6809::Status::ok;
    CatalogMapStatus catalog_status = CatalogMapStatus::ok;
    ResolveStatus resolve_status = ResolveStatus::ok;
};

struct NativeHostABIEvent {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t call_pc = 0;
    std::uint16_t vector = 0;
    std::uint16_t target = 0;
    std::uint16_t d = 0;
    std::uint16_t x = 0;
    std::uint16_t y = 0;
    std::uint16_t u = 0;
};

struct NativePageWrite {
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t previous = 0;
    std::uint8_t value = 0;
};

struct NativeMMIOWrite {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t value = 0;
    NativeMMIOWriteKind kind = NativeMMIOWriteKind::unknown;
};

struct NativeBusPublication {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint16_t value = 0;
    NativeBusPublicationRole role = NativeBusPublicationRole::unclassified;
    std::uint64_t fd2e_sequence = 0;
    bool has_fd2e_sequence = false;
};

struct NativePelProgramTransfer {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t call_pc = 0;
    std::uint16_t handle = 0;
    std::uint16_t origin = 0;
    std::uint32_t word_count = 0;
    std::uint32_t image_index = UINT32_MAX;
    std::uint32_t overlay_index = 0;
    std::uint8_t selector = 0;
    std::uint8_t pel = 0;
    bool physical_pel = false;
};

struct NativePelDataPublication {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t call_pc = 0;
    std::uint16_t destination = 0;
    std::uint16_t value = 0;
    std::uint16_t cached_redrive_value = 0;
    std::uint64_t cache_transaction = 0;
    std::uint64_t publication_transaction = 0;
    std::uint8_t pel_mask = 0;
    std::uint8_t data_cell = 0;
};

struct NativeFixedPortWrite {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint8_t port = 0;
    std::uint16_t value = 0;
};

struct NativeFixedPortRead {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint16_t value = 0;
    std::uint8_t port = 0;
    NativeHostReadbackSource source = NativeHostReadbackSource::fixed_fixture;
};

struct NativeFaderCapture {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t value = 0;
    std::uint8_t selector = 0;
    bool left_select_level = false;
    bool right_select_level = false;
    bool safe_park = false;
};

struct NativeControlLatchWrite {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t output = 0;
    bool value = false;
    bool previous_known = false;
    bool previous = false;
};

struct NativePelFIRQAcknowledgement {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t value = 0;
};

struct NativeQuickStatusRead {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t value = 0;
};

struct NativeLCDPhase {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t address = 0;
    std::uint8_t value = 0;
    bool read = false;
    bool data_register = false;
    bool enable_before_known = false;
    bool enable_before = false;
    bool enable_after = false;
    bool completed = false;
    bool busy_clear_fixture = false;
};

struct NativePelDataWrite {
    std::uint64_t sequence = 0;
    // Derived writes share their source publication's global event ordinal.
    std::uint64_t event_sequence = 0;
    std::uint64_t publication_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t pc = 0;
    std::uint16_t selector = 0;
    std::uint8_t pel = 0;
    std::uint8_t address = 0;
    std::uint16_t previous = 0;
    std::uint16_t value = 0;
};

struct NativeRegisteredCallback {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t call_pc = 0;
    std::uint16_t destination = 0;
    std::uint16_t linked_address = 0;
    std::uint16_t runtime_address = 0;
};

struct NativeCatalogSRAMWrite {
    std::uint64_t sequence = 0;
    std::uint64_t event_sequence = 0;
    std::uint64_t instruction = 0;
    std::uint16_t call_pc = 0;
    std::uint16_t abi_vector = 0;
    CatalogWrite write{};
};

enum class NativeHostTransportStatus : std::uint8_t {
    accepted,
    unavailable,
    fault,
};

// Ordered host/PEL bridge used by production activation and callback
// continuations. It also supplies PA0--PA7 reads through the existing base
// interface, so one provider owns the complete held-PA exchange.
class NativeHostTransportProvider : public NativeHostReadbackProvider {
public:
    ~NativeHostTransportProvider() override = default;

    virtual NativeHostTransportStatus on_program_load(
        const NativePelProgramTransfer &) noexcept {
        return NativeHostTransportStatus::accepted;
    }
    virtual NativeHostTransportStatus on_host_cycle(
        const NativeHostCycleEvent &) noexcept {
        return NativeHostTransportStatus::accepted;
    }
    // `unavailable` has committed-pause semantics for this callback only: the
    // publication was accepted, the current 6809 instruction completes once,
    // and activation stops before its next instruction for real U216 service.
    virtual NativeHostTransportStatus on_bus_publication(
        const NativeBusPublication &) noexcept {
        return NativeHostTransportStatus::accepted;
    }
    virtual NativeHostTransportStatus on_fixed_port_write(
        const NativeFixedPortWrite &) noexcept {
        return NativeHostTransportStatus::accepted;
    }
    virtual NativeHostTransportStatus on_control_latch_write(
        const NativeControlLatchWrite &) noexcept {
        return NativeHostTransportStatus::accepted;
    }
    virtual NativeHostTransportStatus on_pelfirq_acknowledgement(
        const NativePelFIRQAcknowledgement &) noexcept {
        return NativeHostTransportStatus::accepted;
    }
};

struct NativeHostActivationResult {
    NativeHostStatus status = NativeHostStatus::invalid_argument;
    ResolveStatus resolve_status = ResolveStatus::ok;
    NativeHostBoundary boundary{};
    std::uint32_t algorithm_id = 0;
    std::uint32_t catalog_index = kDefaultAlgorithmCatalog;
    std::uint16_t entry_pc = 0;
    std::uint64_t instructions = 0;
    std::uint64_t e_cycles = 0;
    m6809::State final_state{};
    std::uint8_t final_brain_page = 0;
    std::array<std::uint8_t, kProcessorSRAMBytes> processor_sram{};
    std::array<std::uint8_t, kPresetNVRAMBytes> preset_nvram{};
    std::array<std::array<std::uint16_t, kPelDataWords>, kPelCount>
        pel_data_ram{};
    std::uint8_t control_output_known_mask = 0;
    std::uint8_t control_output_value_mask = 0;
    bool pelfirq_known = false;
    bool pelfirq_pending = false;
    // True only when a structurally recognized foreground-controller module
    // is deliberately adopted at its first post-transport fixed-port polling
    // read. The provider never sets this implicitly; the owning safe-point
    // runtime records the provenance while normalizing that typed pause.
    bool controller_parked = false;
    std::vector<NativePageWrite> page_writes;
    std::vector<NativeMMIOWrite> mmio_writes;
    std::vector<NativeBusPublication> bus_publications;
    std::vector<NativePelProgramTransfer> pel_program_transfers;
    std::vector<NativePelDataPublication> pel_data_publications;
    std::vector<NativeFixedPortWrite> fixed_port_writes;
    std::vector<NativeFixedPortRead> fixed_port_reads;
    std::vector<NativeFaderCapture> fader_captures;
    std::vector<NativeControlLatchWrite> control_latch_writes;
    std::vector<NativePelFIRQAcknowledgement> pelfirq_acknowledgements;
    std::vector<NativeQuickStatusRead> quick_status_reads;
    std::vector<NativeLCDPhase> lcd_phases;
    std::vector<NativeHostABIEvent> abi_events;
    std::vector<NativePelDataWrite> pel_data_writes;
    std::vector<NativeRegisteredCallback> registered_callbacks;
    std::vector<NativeCatalogSRAMWrite> catalog_sram_writes;
};

// Begin offsets for the cumulative trace stored in a continuation result.
// Stateful host callbacks retain the initialized SRAM, PEL Data RAM, and all
// earlier transport events; consumers use this cursor to apply only the new
// action suffix in exact global-event order.
struct NativeHostTraceCursor {
    std::size_t page_writes = 0;
    std::size_t mmio_writes = 0;
    std::size_t bus_publications = 0;
    std::size_t pel_program_transfers = 0;
    std::size_t pel_data_publications = 0;
    std::size_t fixed_port_writes = 0;
    std::size_t fixed_port_reads = 0;
    std::size_t fader_captures = 0;
    std::size_t control_latch_writes = 0;
    std::size_t pelfirq_acknowledgements = 0;
    std::size_t quick_status_reads = 0;
    std::size_t lcd_phases = 0;
    std::size_t abi_events = 0;
    std::size_t pel_data_writes = 0;
    std::size_t registered_callbacks = 0;
    std::size_t catalog_sram_writes = 0;
};

struct NativeHostCallbackExecution {
    NativeHostActivationResult result{};
    NativeHostTraceCursor trace_begin{};
};

struct NativeHostRuntimeSnapshot {
    NativeHostStatus source_status = NativeHostStatus::invalid_argument;
    NativeHostBoundary source_boundary{};
    bool source_controller_parked = false;
    std::uint32_t algorithm_id = 0;
    std::uint32_t catalog_index = kDefaultAlgorithmCatalog;

    std::array<std::array<std::uint16_t, kPelDataWords>, kPelCount>
        pel_data_ram{};
    std::array<std::array<std::uint8_t, kPelDataKnownBytes>, kPelCount>
        pel_data_known{};

    std::array<std::uint16_t, 8> fixed_port_values{};
    std::uint8_t fixed_port_known_mask = 0;
    std::array<std::uint16_t, 3> mailbox_values{};
    std::uint8_t mailbox_known_mask = 0;
    std::uint8_t flag_value_mask = 0;
    std::uint8_t flag_known_mask = 0;
    std::uint16_t host_address = 0;
    std::uint16_t host_data = 0;
    bool host_address_known = false;
    bool host_data_known = false;
    std::uint8_t control_output_known_mask = 0;
    std::uint8_t control_output_value_mask = 0;
    bool pelfirq_known = false;
    bool pelfirq_pending = false;

    // Board-level host-release-to-BIO phase has not been measured. These stay
    // unknown unless an external fixture supplies them explicitly.
    bool sample_clock_phase_known = false;
    std::uint16_t sample_clock_phase_cycles = 0;
    bool sample_clock_polarity_known = false;
    bool sample_clock_first_half_high = false;

    std::vector<NativePelProgramTransfer> pel_program_transfers;
    std::vector<NativePelDataPublication> pel_data_publications;
    std::vector<NativeFixedPortWrite> ordered_fixed_port_writes;
};

NativeHostActivationResult run_native_host_activation(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options);

// Resume an activation stopped by live U216 service. For an FD2E pause, the
// requesting publication and its 6809 instruction have committed and are
// never replayed. For a PA read pause, the full CPU state was atomically
// restored to the unread instruction, which executes once after service.
// Callers run the ROM-derived U216 host service against the cumulative state,
// then pass that serviced state here. Instruction budgeting stays cumulative.
NativeHostActivationResult continue_native_host_activation(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &paused);

NativeHostTraceCursor native_host_trace_cursor(
    const NativeHostActivationResult &result) noexcept;

// Execute a callback from an exact completed or typed-live-read boundary.
// The input state is never mutated. The returned result contains cumulative
// history plus the new suffix beginning at `trace_begin`, which makes retries
// after an unavailable live provider transactional.
NativeHostCallbackExecution run_native_host_callback(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &initialized,
    const NativeHostCallbackInvocation &invocation);

// Accept and execute one hardware FIRQ at an exact completed-instruction
// boundary. The 6809 fast frame (PC plus E-cleared CC), the documented 10E
// interrupt-entry latency, the ROM vector stub, installed SRAM handler, ROM
// leaves, and RTI are all executed from caller-owned state. This is used for
// handler families whose work must remain interrupt-resident (for example a
// fixed-port read followed by an FD2E publication), rather than being reduced
// to a foreground callback. `firq_entry` must be the independently decoded
// fixed-ROM target of FFF6.
NativeHostCallbackExecution run_native_host_firq_handler(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &initialized,
    std::uint16_t firq_entry,
    std::uint64_t max_instructions);

NativeSnapshotStatus make_native_host_runtime_snapshot(
    const runtime_rom::Image &image,
    const NativeHostActivationResult &activation,
    NativeHostRuntimeSnapshot &out) noexcept;

inline bool native_snapshot_pel_data_known(
    const NativeHostRuntimeSnapshot &snapshot,
    std::size_t pel,
    std::size_t address) noexcept {
    if (pel >= kPelCount || address >= kPelDataWords) {
        return false;
    }
    const std::size_t byte = address / 8U;
    const auto bit = static_cast<std::uint8_t>(1U << (address % 8U));
    return (snapshot.pel_data_known[pel][byte] & bit) != 0U;
}

const char *native_host_status_message(NativeHostStatus status) noexcept;
const char *native_host_boundary_message(
    NativeHostBoundaryKind boundary) noexcept;
const char *native_snapshot_status_message(
    NativeSnapshotStatus status) noexcept;

}  // namespace h3000::activation

#endif  // H3000_NATIVE_HOST_ACTIVATION_HPP
