#include "native_host_activation.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <span>
#include <utility>

namespace h3000::activation {
namespace {

constexpr std::size_t kSystemROMBytes = 0x10000U;
constexpr std::size_t kUpgradeROMBytes = 0x40000U;
constexpr std::uint16_t kLowWindowEnd = 0x3FFFU;
constexpr std::uint16_t kFixedSRAMStart = 0x6000U;
constexpr std::uint16_t kFixedSRAMEnd = 0x7FFFU;
constexpr std::uint16_t kMMIOStart = 0x8000U;
constexpr std::uint16_t kMMIOEnd = 0x83FFU;
constexpr std::uint16_t kFixedSystemROMStart = 0x8400U;
constexpr std::uint16_t kPageLatch = 0x8052U;
constexpr std::uint16_t kPageLatchAlias = 0x8152U;
constexpr std::uint16_t kReadHigh = 0x8050U;
constexpr std::uint16_t kReadHighAlias = 0x8150U;
constexpr std::uint16_t kReadLow = 0x8051U;
constexpr std::uint16_t kReadLowAlias = 0x8151U;
constexpr std::uint16_t kQuickStatus = 0x8053U;
constexpr std::uint16_t kQuickStatusAlias = 0x8153U;
constexpr std::uint16_t kPelFIRQAcknowledge = 0x8055U;
constexpr std::uint16_t kPelFIRQAcknowledgeAlias = 0x8155U;
constexpr std::uint16_t kFIRQVector = 0xFFF6U;
constexpr std::uint16_t kPelFIRQAcknowledgeVector = 0xFD76U;
constexpr std::uint16_t kSelectorMask = 0x0700U;
constexpr std::uint16_t kReservedSelectorMask = 0xF800U;
constexpr std::uint16_t kRelocation = 0xFC60U;
constexpr std::uint16_t kCallbackRegistration = 0xFC62U;
constexpr std::uint16_t kCatalogByteInitialize = 0xFE04U;
constexpr std::uint16_t kCatalogUnsignedByteInitialize = 0xFE06U;
constexpr std::uint16_t kCatalogWordInitialize = 0xFE08U;
constexpr std::uint16_t kCatalogByte = 0xFC7CU;
constexpr std::uint16_t kCatalogWord = 0xFC7EU;
constexpr std::uint16_t kPelPublish = 0xFD2EU;
constexpr std::uint16_t kPelLoad = 0xFD30U;

constexpr std::array<std::uint16_t, 9> kHookVectors{
    kRelocation,
    kCallbackRegistration,
    kCatalogByteInitialize,
    kCatalogUnsignedByteInitialize,
    kCatalogWordInitialize,
    kCatalogByte,
    kCatalogWord,
    kPelPublish,
    kPelLoad,
};

constexpr std::array<std::uint16_t, 4> kBrainPortBases{
    0x8000U,
    0x8010U,
    0x8100U,
    0x8110U,
};

constexpr std::array<std::uint16_t, 2> kFaderBases{
    0x8020U,
    0x8120U,
};

constexpr std::array<std::uint16_t, 2> kControlLatchBases{
    0x80A0U,
    0x81A0U,
};

constexpr std::array<std::uint16_t, 2> kLCDBases{
    0x8060U,
    0x8160U,
};

struct BootFIRQBaseline {
    std::uint16_t handler_address = 0U;
    std::uint16_t acknowledge_address = 0U;
    std::array<std::uint8_t, 4> handler{};
    std::uint32_t installer_count = 0U;
};

bool read_fixed_system_byte(
    const runtime_rom::Image &image,
    std::uint16_t address,
    std::uint8_t &value) noexcept {
    if (image.system_rom.size() != kSystemROMBytes ||
        address < kFixedSystemROMStart) {
        return false;
    }
    value = image.system_rom[static_cast<std::size_t>(address & 0x7FFFU)];
    return true;
}

bool read_fixed_system_word(
    const runtime_rom::Image &image,
    std::uint16_t address,
    std::uint16_t &value) noexcept {
    if (address == 0xFFFFU) {
        return false;
    }
    std::uint8_t high = 0U;
    std::uint8_t low = 0U;
    if (!read_fixed_system_byte(image, address, high) ||
        !read_fixed_system_byte(
            image,
            static_cast<std::uint16_t>(address + 1U),
            low)) {
        return false;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(high) << 8U) | low);
    return true;
}

bool decode_boot_firq_destination(
    const runtime_rom::Image &image,
    std::uint16_t &entry,
    std::uint16_t &destination) noexcept {
    if (!read_fixed_system_word(image, kFIRQVector, entry)) {
        return false;
    }
    std::array<std::uint8_t, 5> instruction{};
    for (std::size_t index = 0; index < instruction.size(); ++index) {
        const auto address = static_cast<std::uint32_t>(entry) + index;
        if (address > 0xFFFFU ||
            !read_fixed_system_byte(
                image,
                static_cast<std::uint16_t>(address),
                instruction[index])) {
            return false;
        }
    }
    // FIRQ enters with F/I masked. The ROM entry keeps F masked, clears I so
    // the normal IRQ may nest, and long-branches to the SRAM handler.
    if (instruction[0] != 0x1CU || instruction[2] != 0x16U ||
        (instruction[1] & m6809::kCCFIRQMask) == 0U ||
        (instruction[1] & m6809::kCCIRQMask) != 0U) {
        return false;
    }
    const std::uint16_t raw = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(instruction[3]) << 8U) |
        instruction[4]);
    const std::int32_t displacement = raw < 0x8000U
        ? static_cast<std::int32_t>(raw)
        : static_cast<std::int32_t>(raw) - 0x10000;
    const std::int32_t candidate =
        static_cast<std::int32_t>(entry) + 5 + displacement;
    if (candidate < static_cast<std::int32_t>(kFixedSRAMStart) ||
        candidate + 3 > static_cast<std::int32_t>(kFixedSRAMEnd)) {
        return false;
    }
    destination = static_cast<std::uint16_t>(candidate);
    return true;
}

bool decode_boot_firq_acknowledgement(
    const runtime_rom::Image &image,
    std::uint16_t &target,
    std::uint16_t &address,
    std::uint8_t &store_opcode) noexcept {
    if (!read_fixed_system_word(
            image,
            kPelFIRQAcknowledgeVector,
            target)) {
        return false;
    }
    std::array<std::uint8_t, 4> instruction{};
    for (std::size_t index = 0; index < instruction.size(); ++index) {
        const auto candidate = static_cast<std::uint32_t>(target) + index;
        if (candidate > 0xFFFFU ||
            !read_fixed_system_byte(
                image,
                static_cast<std::uint16_t>(candidate),
                instruction[index])) {
            return false;
        }
    }
    // Extended STA followed by RTS is the FD76 leaf. The selected U61 address
    // is decoded from the ROM operand, never supplied as the handler payload.
    if (instruction[0] != 0xB7U || instruction[3] != 0x39U) {
        return false;
    }
    address = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(instruction[1]) << 8U) |
        instruction[2]);
    if (address != kPelFIRQAcknowledge &&
        address != kPelFIRQAcknowledgeAlias) {
        return false;
    }
    store_opcode = instruction[0];
    return true;
}

bool decode_boot_firq_baseline(
    const runtime_rom::Image &image,
    BootFIRQBaseline &out) noexcept {
    BootFIRQBaseline candidate{};
    std::uint16_t firq_entry = 0U;
    std::uint16_t acknowledge_target = 0U;
    std::uint8_t store_opcode = 0U;
    if (!decode_boot_firq_destination(
            image,
            firq_entry,
            candidate.handler_address) ||
        !decode_boot_firq_acknowledgement(
            image,
            acknowledge_target,
            candidate.acknowledge_address,
            store_opcode)) {
        return false;
    }
    static_cast<void>(firq_entry);
    static_cast<void>(acknowledge_target);

    constexpr std::size_t kInstallerBytes = 16U;
    for (std::uint32_t address = kFixedSystemROMStart;
         address + kInstallerBytes <= 0x10000U;
         ++address) {
        std::array<std::uint8_t, kInstallerBytes> bytes{};
        if (!read_fixed_system_byte(
                image,
                static_cast<std::uint16_t>(address),
                bytes[0]) ||
            bytes[0] != 0x8EU) {
            continue;
        }
        bool readable = true;
        for (std::size_t index = 1U; index < bytes.size(); ++index) {
            readable = readable && read_fixed_system_byte(
                image,
                static_cast<std::uint16_t>(address + index),
                bytes[index]);
        }
        if (!readable) {
            continue;
        }

        const std::uint16_t installed_destination =
            static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(bytes[1]) << 8U) | bytes[2]);
        const std::uint16_t installed_acknowledgement =
            static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(bytes[8]) << 8U) | bytes[9]);
        // Decode the installer instruction by instruction: LDX #handler;
        // LDA #STA-ext; STA ,X+; LDD #ack; STD ,X++; LDA #RTI; STA ,X+.
        if (installed_destination != candidate.handler_address ||
            bytes[3] != 0x86U || bytes[4] != store_opcode ||
            bytes[5] != 0xA7U || bytes[6] != 0x80U ||
            bytes[7] != 0xCCU ||
            installed_acknowledgement != candidate.acknowledge_address ||
            bytes[10] != 0xEDU || bytes[11] != 0x81U ||
            bytes[12] != 0x86U || bytes[13] != 0x3BU ||
            bytes[14] != 0xA7U || bytes[15] != 0x80U) {
            continue;
        }

        std::array<std::uint8_t, 4> emitted{};
        emitted[0] = bytes[4];
        emitted[1] = bytes[8];
        emitted[2] = bytes[9];
        emitted[3] = bytes[13];
        if (candidate.installer_count != 0U && emitted != candidate.handler) {
            return false;
        }
        candidate.handler = emitted;
        ++candidate.installer_count;
    }
    if (candidate.installer_count == 0U) {
        return false;
    }
    out = candidate;
    return true;
}

constexpr std::uint16_t decrement16(
    std::uint16_t value,
    std::uint16_t amount) noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint32_t>(value) - amount) & 0xFFFFU);
}

bool is_brain_port_address(std::uint16_t address) noexcept {
    for (const std::uint16_t base : kBrainPortBases) {
        if (address >= base && address < static_cast<std::uint16_t>(base + 0x10U)) {
            return true;
        }
    }
    return false;
}

bool is_window_address(
    std::uint16_t address,
    const std::array<std::uint16_t, 2> &bases) noexcept {
    for (const std::uint16_t base : bases) {
        if (address >= base && static_cast<std::uint32_t>(address) <
            static_cast<std::uint32_t>(base) + 0x20U) {
            return true;
        }
    }
    return false;
}

class NativeHostMemory final : public m6809::MemoryDevice {
public:
    NativeHostMemory(
        const runtime_rom::Image &image,
        const NativeHostActivationOptions &options,
        NativeHostActivationResult &result,
        std::uint8_t initial_page,
        std::uint64_t initial_event_sequence = 0U,
        bool continuation = false) noexcept
        : image_(image),
          options_(options),
          result_(result),
          brain_page_(initial_page),
          readback_word_(options.initial_readback_word),
          event_sequence_(initial_event_sequence),
          cycle_base_(result.e_cycles) {
        if (!continuation) {
            return;
        }
        control_output_known_ = result_.control_output_known_mask;
        control_output_values_ = result_.control_output_value_mask;
        if (!result_.bus_publications.empty()) {
            const auto &last = result_.bus_publications.back();
            interface_address_ = last.address;
            interface_high_ = static_cast<std::uint8_t>(last.value >> 8U);
        }
        if (!result_.mmio_writes.empty()) {
            for (auto it = result_.mmio_writes.rbegin();
                 it != result_.mmio_writes.rend();
                 ++it) {
                if (it->kind != NativeMMIOWriteKind::brain_port_high) {
                    continue;
                }
                port_high_ = it->value;
                port_latch_ = static_cast<std::uint8_t>(
                    (it->address & 0x0FU) >> 1U);
                has_port_high_ = true;
                break;
            }
        }
        if (!result_.fader_captures.empty()) {
            const auto &last = result_.fader_captures.back();
            last_fader_address_ = last.address;
            last_fader_value_ = last.value;
            has_fader_capture_ = true;
        }
        constexpr auto fader_strobe = static_cast<std::uint8_t>(1U << 6U);
        observed_fader_strobe_high_ =
            (control_output_known_ & fader_strobe) != 0U &&
            (control_output_values_ & fader_strobe) != 0U;
        if (!result_.lcd_phases.empty()) {
            lcd_enable_known_ = true;
            lcd_enable_ = result_.lcd_phases.back().enable_after;
        }
    }

    void set_core(m6809::Core *core) noexcept { core_ = core; }

    [[nodiscard]] std::uint8_t brain_page() const noexcept {
        return brain_page_;
    }

    [[nodiscard]] std::uint64_t cycle_base() const noexcept {
        return cycle_base_;
    }

    void set_control_output(std::uint8_t output, bool value) noexcept {
        if (output >= 8U) {
            return;
        }
        const auto mask = static_cast<std::uint8_t>(1U << output);
        control_output_known_ = static_cast<std::uint8_t>(
            control_output_known_ | mask);
        if (value) {
            control_output_values_ = static_cast<std::uint8_t>(
                control_output_values_ | mask);
        } else {
            control_output_values_ = static_cast<std::uint8_t>(
                control_output_values_ & static_cast<std::uint8_t>(~mask));
        }
        result_.control_output_known_mask = control_output_known_;
        result_.control_output_value_mask = control_output_values_;
    }

    bool begin_fd2e(
        const m6809::Core &core,
        std::uint16_t target) noexcept {
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        if (pending_fd2e_.active) {
            set_boundary(NativeHostBoundaryKind::pel_publish_transport);
            result_.boundary.pc = call_pc;
            result_.boundary.abi_vector = kPelPublish;
            result_.boundary.abi_target = target;
            result_.boundary.d = core.d();
            result_.boundary.x = core.state().x;
            result_.boundary.y = core.state().y;
            result_.boundary.u = core.state().u;
            result_.boundary.has_abi = true;
            return false;
        }
        const std::uint64_t event_sequence = next_event_sequence();
        const std::uint64_t sequence = result_.pel_data_publications.size();
        result_.abi_events.push_back(NativeHostABIEvent{
            result_.abi_events.size(),
            event_sequence,
            core.instructions(),
            call_pc,
            kPelPublish,
            target,
            core.d(),
            core.state().x,
            core.state().y,
            core.state().u,
        });
        pending_fd2e_ = {
            true,
            0U,
            sequence,
            event_sequence,
            core.instructions(),
            call_pc,
            target,
            core.state().y,
            core.d(),
            0U,
            0U,
        };
        return true;
    }

    [[nodiscard]] bool fd2e_pending() const noexcept {
        return pending_fd2e_.active;
    }

    std::uint64_t next_event_sequence() noexcept {
        return event_sequence_++;
    }

    bool notify_program_load(
        const NativePelProgramTransfer &event) noexcept {
        return accept_transport(
            options_.transport_provider == nullptr
                ? NativeHostTransportStatus::accepted
                : options_.transport_provider->on_program_load(event));
    }

    bool notify_bus_publication(
        const NativeBusPublication &event) noexcept {
        const auto status = options_.transport_provider == nullptr
            ? NativeHostTransportStatus::accepted
            : options_.transport_provider->on_bus_publication(event);
        if (status == NativeHostTransportStatus::unavailable) {
            // The live receiver accepted this exact event but raised U216
            // before completing the tuple. Let the current memory instruction
            // commit once, then pause before the next 6809 instruction.
            transport_pause_requested_ = true;
            transport_pause_address_ = event.address;
            transport_pause_has_address_ = true;
            transport_pause_status_ = status;
            return true;
        }
        return accept_transport(status, event.address, true);
    }

    bool notify_fixed_port_write(
        const NativeFixedPortWrite &event) noexcept {
        return accept_transport(
            options_.transport_provider == nullptr
                ? NativeHostTransportStatus::accepted
                : options_.transport_provider->on_fixed_port_write(event),
            static_cast<std::uint16_t>(0x8000U + event.port * 2U),
            true);
    }

    bool notify_control_latch_write(
        const NativeControlLatchWrite &event) noexcept {
        return accept_transport(
            options_.transport_provider == nullptr
                ? NativeHostTransportStatus::accepted
                : options_.transport_provider->on_control_latch_write(event),
            event.address,
            true);
    }

    bool notify_pelfirq_acknowledgement(
        const NativePelFIRQAcknowledgement &event) noexcept {
        return accept_transport(
            options_.transport_provider == nullptr
                ? NativeHostTransportStatus::accepted
                : options_.transport_provider->on_pelfirq_acknowledgement(event),
            event.address,
            true);
    }

    m6809::DeviceAccess read(
        std::uint16_t address,
        std::uint8_t &value) noexcept override {
        if (address <= kLowWindowEnd) {
            value = read_low(address);
            return m6809::DeviceAccess::handled;
        }
        if (address >= kFixedSRAMStart && address <= kFixedSRAMEnd) {
            value = result_.processor_sram[static_cast<std::size_t>(
                address - kFixedSRAMStart)];
            return m6809::DeviceAccess::handled;
        }
        if (address >= kMMIOStart && address <= kMMIOEnd) {
            return read_mmio(address, value);
        }
        if (address >= kFixedSystemROMStart) {
            value = read_rom(image_.system_rom, address & 0x7FFFU);
            return m6809::DeviceAccess::handled;
        }
        return m6809::DeviceAccess::unhandled;
    }

    m6809::DeviceAccess write(
        std::uint16_t address,
        std::uint8_t value) noexcept override {
        if (address <= kLowWindowEnd) {
            return write_low(address, value);
        }
        if (address >= kFixedSRAMStart && address <= kFixedSRAMEnd) {
            result_.processor_sram[static_cast<std::size_t>(
                address - kFixedSRAMStart)] = value;
            return m6809::DeviceAccess::handled;
        }
        if (address >= kMMIOStart && address <= kMMIOEnd) {
            return write_mmio(address, value);
        }
        if (address >= kFixedSystemROMStart) {
            return m6809::DeviceAccess::handled;
        }
        return m6809::DeviceAccess::unhandled;
    }

    m6809::DeviceAccess synchronize(
        const m6809::MemoryAccessTiming &timing) noexcept override {
        if (options_.transport_provider == nullptr) {
            return m6809::DeviceAccess::unhandled;
        }
        if (timing.instruction_start_e >
                std::numeric_limits<std::uint64_t>::max() - cycle_base_ ||
            timing.absolute_e >
                std::numeric_limits<std::uint64_t>::max() - cycle_base_) {
            set_boundary(NativeHostBoundaryKind::host_transport_provider);
            return m6809::DeviceAccess::fault;
        }
        const NativeHostCycleEvent event{
            timing.instruction,
            cycle_base_ + timing.instruction_start_e,
            cycle_base_ + timing.absolute_e,
            timing.pc,
            timing.opcode,
            timing.address,
            timing.instruction_e_cycles,
            timing.e_offset,
            timing.byte_ordinal,
            timing.byte_count,
            timing.access,
            timing.point,
            pending_fd2e_.active &&
                timing.point == m6809::TimingPoint::data_access &&
                timing.access == m6809::MemoryAccess::write &&
                timing.address <= kLowWindowEnd && brain_page_ >= 0x80U &&
                brain_page_ < 0xA0U,
        };
        const auto status = options_.transport_provider->on_host_cycle(event);
        if (status == NativeHostTransportStatus::accepted) {
            return m6809::DeviceAccess::handled;
        }
        if (status == NativeHostTransportStatus::unavailable) {
            // FIRQ is sampled between completed 6809 instructions. If it rose
            // during this instruction, retain the elapsed PEL time, commit
            // the current byte exactly once, and stop before the next fetch.
            transport_pause_requested_ = true;
            transport_pause_address_ = timing.address;
            transport_pause_has_address_ =
                timing.point == m6809::TimingPoint::data_access;
            transport_pause_status_ = status;
            return m6809::DeviceAccess::handled;
        }
        set_boundary(
            NativeHostBoundaryKind::host_transport_provider,
            timing.address,
            timing.point == m6809::TimingPoint::data_access,
            static_cast<std::uint8_t>(status),
            true);
        return m6809::DeviceAccess::fault;
    }

    void set_boundary(
        NativeHostBoundaryKind kind,
        std::uint16_t address = 0,
        bool has_address = false,
        std::uint8_t value = 0,
        bool has_value = false) noexcept {
        if (result_.boundary.kind != NativeHostBoundaryKind::none) {
            return;
        }
        result_.boundary.kind = kind;
        result_.boundary.pc = current_pc();
        result_.boundary.address = address;
        result_.boundary.has_address = has_address;
        result_.boundary.value = value;
        result_.boundary.has_value = has_value;
    }

    [[nodiscard]] const bool *transport_pause_flag() const noexcept {
        return &transport_pause_requested_;
    }

    [[nodiscard]] bool transport_pause_requested() const noexcept {
        return transport_pause_requested_;
    }

    void set_transport_pause_boundary() noexcept {
        if (!transport_pause_requested_) {
            return;
        }
        set_boundary(
            NativeHostBoundaryKind::host_transport_provider,
            transport_pause_address_,
            transport_pause_has_address_,
            static_cast<std::uint8_t>(transport_pause_status_),
            true);
    }

private:
    const runtime_rom::Image &image_;
    const NativeHostActivationOptions &options_;
    NativeHostActivationResult &result_;
    m6809::Core *core_ = nullptr;
    std::uint8_t brain_page_ = 0;
    std::uint16_t interface_address_ = 0;
    std::uint8_t interface_high_ = 0;
    std::uint16_t readback_word_ = 0;
    std::uint16_t fixed_port_read_latch_ = 0;
    std::uint16_t fixed_port_read_low_address_ = 0;
    bool fixed_port_read_latch_known_ = false;
    std::uint8_t port_high_ = 0;
    std::uint8_t port_latch_ = 0;
    bool has_port_high_ = false;
    std::uint16_t last_fader_address_ = 0;
    std::uint8_t last_fader_value_ = 0;
    std::uint8_t control_output_values_ = 0;
    std::uint8_t control_output_known_ = 0;
    bool has_fader_capture_ = false;
    bool observed_fader_strobe_high_ = false;
    bool lcd_enable_known_ = false;
    bool lcd_enable_ = false;
    std::uint64_t event_sequence_ = 0;
    std::uint64_t cycle_base_ = 0;
    bool transport_pause_requested_ = false;
    std::uint16_t transport_pause_address_ = 0;
    bool transport_pause_has_address_ = false;
    NativeHostTransportStatus transport_pause_status_ =
        NativeHostTransportStatus::accepted;

    bool accept_transport(
        NativeHostTransportStatus status,
        std::uint16_t address = 0U,
        bool has_address = false) noexcept {
        if (status == NativeHostTransportStatus::accepted) {
            return true;
        }
        set_boundary(
            NativeHostBoundaryKind::host_transport_provider,
            address,
            has_address,
            static_cast<std::uint8_t>(status),
            true);
        return false;
    }

    struct PendingFD2E {
        bool active = false;
        std::uint8_t phase = 0;
        std::uint64_t sequence = 0;
        std::uint64_t event_sequence = 0;
        std::uint64_t instruction = 0;
        std::uint16_t call_pc = 0;
        std::uint16_t target = 0;
        std::uint16_t destination = 0;
        std::uint16_t value = 0;
        std::uint16_t cached_redrive_value = 0;
        std::uint64_t cache_transaction = 0;
    } pending_fd2e_{};

    [[nodiscard]] std::uint64_t current_instruction() const noexcept {
        return core_ == nullptr ? 0U : core_->instructions();
    }

    [[nodiscard]] std::uint16_t current_pc() const noexcept {
        return core_ == nullptr ? 0U : core_->state().pc;
    }

    std::uint8_t read_rom(
        const std::vector<std::uint8_t> &image,
        std::size_t offset) const noexcept {
        if (image.empty()) {
            return options_.open_bus;
        }
        return image[offset & (image.size() - 1U)];
    }

    std::uint8_t read_low(std::uint16_t address) const noexcept {
        if (brain_page_ < 0x40U) {
            const std::size_t socket = static_cast<std::size_t>(brain_page_ >> 4U);
            const std::size_t offset =
                (static_cast<std::size_t>(brain_page_ & 0x0FU) << 14U) |
                address;
            return read_rom(image_.upgrade_roms[socket], offset);
        }
        if (brain_page_ < 0x80U) {
            return options_.open_bus;
        }
        if (brain_page_ < 0xA0U) {
            return options_.open_bus;
        }
        if (brain_page_ < 0xC0U) {
            return result_.preset_nvram[static_cast<std::size_t>(address & 0x1FFFU)];
        }
        if (brain_page_ < 0xE0U) {
            if ((address & 0x2000U) == 0U) {
                return options_.open_bus;
            }
            return result_.processor_sram[static_cast<std::size_t>(
                address & 0x1FFFU)];
        }
        const std::size_t offset =
            (static_cast<std::size_t>(brain_page_ & 0x0FU) << 14U) |
            address;
        return read_rom(image_.system_rom, offset);
    }

    m6809::DeviceAccess write_low(
        std::uint16_t address,
        std::uint8_t value) noexcept {
        if (brain_page_ < 0x80U) {
            return m6809::DeviceAccess::handled;
        }
        if (brain_page_ < 0xA0U) {
            if ((address & 1U) == 0U) {
                interface_address_ = static_cast<std::uint16_t>(
                    (static_cast<std::uint32_t>(brain_page_ & 0x0FU) << 12U) |
                    ((address & 0x1FFFU) >> 1U));
                interface_high_ = value;
                return m6809::DeviceAccess::handled;
            }
            return publish(interface_address_, static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(interface_high_) << 8U) | value))
                ? m6809::DeviceAccess::handled
                : m6809::DeviceAccess::fault;
        }
        if (brain_page_ < 0xC0U) {
            result_.preset_nvram[static_cast<std::size_t>(address & 0x1FFFU)] = value;
            return m6809::DeviceAccess::handled;
        }
        if (brain_page_ < 0xE0U && (address & 0x2000U) != 0U) {
            result_.processor_sram[static_cast<std::size_t>(address & 0x1FFFU)] = value;
        }
        return m6809::DeviceAccess::handled;
    }

    bool publish(std::uint16_t address, std::uint16_t value) noexcept {
        const std::uint64_t publication_sequence = result_.bus_publications.size();
        const std::uint64_t event_sequence = next_event_sequence();
        NativeBusPublicationRole role = NativeBusPublicationRole::unclassified;
        bool has_fd2e_sequence = false;
        std::uint64_t fd2e_sequence = 0;
        if (pending_fd2e_.active) {
            role = pending_fd2e_.phase == 0U
                ? NativeBusPublicationRole::fd2e_cache_redrive
                : NativeBusPublicationRole::fd2e_publication;
            has_fd2e_sequence = true;
            fd2e_sequence = pending_fd2e_.sequence;
        }
        result_.bus_publications.push_back(NativeBusPublication{
            publication_sequence,
            event_sequence,
            current_instruction(),
            current_pc(),
            address,
            value,
            role,
            fd2e_sequence,
            has_fd2e_sequence,
        });
        if (pending_fd2e_.active && pending_fd2e_.phase == 0U) {
            if (address != 0U) {
                set_boundary(NativeHostBoundaryKind::pel_publish_transport);
                result_.boundary.pc = pending_fd2e_.call_pc;
                result_.boundary.abi_vector = kPelPublish;
                result_.boundary.abi_target = pending_fd2e_.target;
                result_.boundary.d = pending_fd2e_.value;
                result_.boundary.y = pending_fd2e_.destination;
                result_.boundary.has_abi = true;
                return false;
            }
            pending_fd2e_.cached_redrive_value = value;
            pending_fd2e_.cache_transaction = publication_sequence;
            pending_fd2e_.phase = 1U;
        } else if (pending_fd2e_.active) {
            if (address != pending_fd2e_.destination ||
                value != pending_fd2e_.value) {
                set_boundary(NativeHostBoundaryKind::pel_publish_transport);
                result_.boundary.pc = pending_fd2e_.call_pc;
                result_.boundary.abi_vector = kPelPublish;
                result_.boundary.abi_target = pending_fd2e_.target;
                result_.boundary.d = pending_fd2e_.value;
                result_.boundary.y = pending_fd2e_.destination;
                result_.boundary.has_abi = true;
                return false;
            }
            result_.pel_data_publications.push_back(NativePelDataPublication{
                pending_fd2e_.sequence,
                event_sequence,
                pending_fd2e_.instruction,
                pending_fd2e_.call_pc,
                address,
                value,
                pending_fd2e_.cached_redrive_value,
                pending_fd2e_.cache_transaction,
                publication_sequence,
                static_cast<std::uint8_t>((address >> 8U) & 0x07U),
                static_cast<std::uint8_t>(address & 0x00FFU),
            });
            pending_fd2e_ = {};
        }
        if (!notify_bus_publication(result_.bus_publications.back())) {
            return false;
        }
        if ((address & kReservedSelectorMask) != 0U ||
            (address & kSelectorMask) == 0U ||
            (address & 0x00FFU) >= kPelDataWords) {
            return true;
        }
        const auto data_address = static_cast<std::uint8_t>(address & 0x00FFU);
        for (std::size_t pel = 0; pel < kPelCount; ++pel) {
            const auto selector_bit = static_cast<std::uint16_t>(0x0100U << pel);
            if ((address & selector_bit) == 0U) {
                continue;
            }
            const std::uint16_t previous =
                result_.pel_data_ram[pel][data_address];
            result_.pel_data_ram[pel][data_address] = value;
            result_.pel_data_writes.push_back(NativePelDataWrite{
                result_.pel_data_writes.size(),
                event_sequence,
                publication_sequence,
                current_instruction(),
                current_pc(),
                address,
                static_cast<std::uint8_t>(pel),
                data_address,
                previous,
                value,
            });
        }
        return true;
    }

    std::uint64_t record_mmio(
        std::uint16_t address,
        std::uint8_t value,
        NativeMMIOWriteKind kind) {
        const std::uint64_t event_sequence = next_event_sequence();
        result_.mmio_writes.push_back(NativeMMIOWrite{
            result_.mmio_writes.size(),
            event_sequence,
            current_instruction(),
            current_pc(),
            address,
            value,
            kind,
        });
        return event_sequence;
    }

    m6809::DeviceAccess read_mmio(
        std::uint16_t address,
        std::uint8_t &value) noexcept {
        if (address == kPageLatch || address == kPageLatchAlias) {
            value = options_.open_bus;
            return m6809::DeviceAccess::handled;
        }
        if (address == kReadHigh || address == kReadHighAlias) {
            value = static_cast<std::uint8_t>(readback_word_ >> 8U);
            return m6809::DeviceAccess::handled;
        }
        if (address == kReadLow || address == kReadLowAlias) {
            value = static_cast<std::uint8_t>(readback_word_ & 0x00FFU);
            return m6809::DeviceAccess::handled;
        }
        if (address == kQuickStatus || address == kQuickStatusAlias) {
            value = options_.quick_status;
            result_.quick_status_reads.push_back(NativeQuickStatusRead{
                result_.quick_status_reads.size(),
                next_event_sequence(),
                current_instruction(),
                current_pc(),
                address,
                value,
            });
            return m6809::DeviceAccess::handled;
        }
        if (is_window_address(address, kLCDBases)) {
            value = 0U;
            const bool enable_after = (address & 1U) == 0U;
            const bool completed =
                lcd_enable_known_ && lcd_enable_ && !enable_after;
            result_.lcd_phases.push_back(NativeLCDPhase{
                result_.lcd_phases.size(),
                next_event_sequence(),
                current_instruction(),
                current_pc(),
                address,
                value,
                true,
                (address & 0x02U) != 0U,
                lcd_enable_known_,
                lcd_enable_,
                enable_after,
                completed,
                true,
            });
            lcd_enable_known_ = true;
            lcd_enable_ = enable_after;
            return m6809::DeviceAccess::handled;
        }
        if (is_brain_port_address(address)) {
            if ((address & 1U) != 0U) {
                if (fixed_port_read_latch_known_ &&
                    address == fixed_port_read_low_address_) {
                    value = static_cast<std::uint8_t>(
                        fixed_port_read_latch_ & 0x00FFU);
                    fixed_port_read_latch_known_ = false;
                } else {
                    value = options_.open_bus;
                }
                return m6809::DeviceAccess::handled;
            }
            const auto port = static_cast<std::uint8_t>(
                (address & 0x0FU) >> 1U);
            const NativeHostPortReadRequest request{
                result_.fixed_port_reads.size(),
                current_instruction(),
                current_pc(),
                address,
                port,
            };
            std::uint16_t word = 0;
            NativeHostReadbackSource source =
                NativeHostReadbackSource::fixed_fixture;
            bool available = false;
            NativeHostReadbackProvider *readback = options_.readback_provider;
            if (readback == nullptr && options_.transport_provider != nullptr) {
                readback = options_.transport_provider;
            }
            if (readback != nullptr) {
                const auto provider_status =
                    readback->read_fixed_port(request, word);
                if (provider_status == NativeHostReadbackStatus::fault) {
                    set_boundary(
                        NativeHostBoundaryKind::brain_port_provider,
                        address,
                        true);
                    return m6809::DeviceAccess::fault;
                }
                if (provider_status == NativeHostReadbackStatus::unavailable) {
                    set_boundary(
                        NativeHostBoundaryKind::brain_port_provider,
                        address,
                        true,
                        static_cast<std::uint8_t>(provider_status),
                        true);
                    return m6809::DeviceAccess::pause;
                }
                if (provider_status == NativeHostReadbackStatus::value) {
                    source = NativeHostReadbackSource::provider;
                    available = true;
                }
            }
            if (!available &&
                (options_.fixed_port_read_known_mask & (1U << port)) != 0U) {
                word = options_.fixed_port_read_values[port];
                source = NativeHostReadbackSource::fixed_fixture;
                available = true;
            }
            if (!available) {
                set_boundary(
                    NativeHostBoundaryKind::brain_port_read,
                    address,
                    true);
                return m6809::DeviceAccess::fault;
            }
            const std::uint64_t event_sequence = next_event_sequence();
            result_.fixed_port_reads.push_back(NativeFixedPortRead{
                result_.fixed_port_reads.size(),
                event_sequence,
                current_instruction(),
                current_pc(),
                address,
                word,
                port,
                source,
            });
            fixed_port_read_latch_ = word;
            fixed_port_read_low_address_ = static_cast<std::uint16_t>(
                address + 1U);
            fixed_port_read_latch_known_ = true;
            value = static_cast<std::uint8_t>(word >> 8U);
            return m6809::DeviceAccess::handled;
        }
        set_boundary(
            NativeHostBoundaryKind::unknown_mmio_read,
            address,
            true);
        return m6809::DeviceAccess::fault;
    }

    m6809::DeviceAccess write_mmio(
        std::uint16_t address,
        std::uint8_t value) noexcept {
        if (address == kPageLatch || address == kPageLatchAlias) {
            const std::uint64_t event_sequence =
                record_mmio(address, value, NativeMMIOWriteKind::page_latch);
            result_.page_writes.push_back(NativePageWrite{
                event_sequence,
                current_instruction(),
                current_pc(),
                address,
                brain_page_,
                value,
            });
            brain_page_ = value;
            return m6809::DeviceAccess::handled;
        }
        if (is_brain_port_address(address)) {
            if ((address & 1U) == 0U) {
                record_mmio(address, value, NativeMMIOWriteKind::brain_port_high);
                port_high_ = value;
                port_latch_ = static_cast<std::uint8_t>((address & 0x0FU) >> 1U);
                has_port_high_ = true;
                return m6809::DeviceAccess::handled;
            }
            record_mmio(address, value, NativeMMIOWriteKind::brain_port_low);
            if (!has_port_high_) {
                set_boundary(
                    NativeHostBoundaryKind::brain_port_protocol,
                    address,
                    true,
                    value,
                    true);
                return m6809::DeviceAccess::fault;
            }
            result_.fixed_port_writes.push_back(NativeFixedPortWrite{
                result_.fixed_port_writes.size(),
                next_event_sequence(),
                current_instruction(),
                current_pc(),
                port_latch_,
                static_cast<std::uint16_t>(
                    (static_cast<std::uint16_t>(port_high_) << 8U) | value),
            });
            if (!notify_fixed_port_write(result_.fixed_port_writes.back())) {
                return m6809::DeviceAccess::fault;
            }
            return m6809::DeviceAccess::handled;
        }
        if (is_window_address(address, kFaderBases)) {
            const std::uint64_t event_sequence =
                record_mmio(address, value, NativeMMIOWriteKind::fader_capture);
            const auto address_bits = static_cast<std::uint8_t>(address & 0x1FU);
            const auto selector = static_cast<std::uint8_t>(address_bits & 0x07U);
            last_fader_address_ = address;
            last_fader_value_ = value;
            has_fader_capture_ = true;
            result_.fader_captures.push_back(NativeFaderCapture{
                result_.fader_captures.size(),
                event_sequence,
                current_instruction(),
                current_pc(),
                address,
                value,
                selector,
                (address_bits & 0x10U) != 0U,
                (address_bits & 0x08U) != 0U,
                selector == 0U || selector == 1U,
            });
            return m6809::DeviceAccess::handled;
        }
        if (is_window_address(address, kControlLatchBases)) {
            const std::uint64_t event_sequence =
                record_mmio(address, value, NativeMMIOWriteKind::control_latch);
            const auto output = static_cast<std::uint8_t>(address & 0x07U);
            const auto mask = static_cast<std::uint8_t>(1U << output);
            const bool previous_known = (control_output_known_ & mask) != 0U;
            const bool previous = (control_output_values_ & mask) != 0U;
            const bool current = (value & 0x01U) != 0U;
            set_control_output(output, current);
            result_.control_latch_writes.push_back(NativeControlLatchWrite{
                result_.control_latch_writes.size(),
                event_sequence,
                current_instruction(),
                current_pc(),
                address,
                output,
                current,
                previous_known,
                previous,
            });
            if (!notify_control_latch_write(
                    result_.control_latch_writes.back())) {
                return m6809::DeviceAccess::fault;
            }
            if (output != 6U) {
                return m6809::DeviceAccess::handled;
            }
            if (current) {
                observed_fader_strobe_high_ = true;
                return m6809::DeviceAccess::handled;
            }
            if (!observed_fader_strobe_high_) {
                return m6809::DeviceAccess::handled;
            }
            observed_fader_strobe_high_ = false;
            if (!has_fader_capture_) {
                set_boundary(
                    NativeHostBoundaryKind::front_panel_fader_state,
                    address,
                    true,
                    value,
                    true);
                return m6809::DeviceAccess::fault;
            }
            // The proved U63/U64 MDAC path consumes the retained Y1 capture.
            // Its analogue settling is intentionally outside this runner.
            static_cast<void>(last_fader_address_);
            static_cast<void>(last_fader_value_);
            return m6809::DeviceAccess::handled;
        }
        if (address == kPelFIRQAcknowledge ||
            address == kPelFIRQAcknowledgeAlias) {
            const std::uint64_t event_sequence = record_mmio(
                address,
                value,
                NativeMMIOWriteKind::pelfirq_acknowledge);
            result_.pelfirq_acknowledgements.push_back(
                NativePelFIRQAcknowledgement{
                    result_.pelfirq_acknowledgements.size(),
                    event_sequence,
                    current_instruction(),
                    current_pc(),
                    address,
                    value,
                });
            result_.pelfirq_known = true;
            result_.pelfirq_pending = false;
            if (!notify_pelfirq_acknowledgement(
                    result_.pelfirq_acknowledgements.back())) {
                return m6809::DeviceAccess::fault;
            }
            return m6809::DeviceAccess::handled;
        }
        if (is_window_address(address, kLCDBases)) {
            const std::uint64_t event_sequence =
                record_mmio(address, value, NativeMMIOWriteKind::lcd_phase);
            const bool enable_after = (address & 1U) == 0U;
            const bool completed =
                lcd_enable_known_ && lcd_enable_ && !enable_after;
            result_.lcd_phases.push_back(NativeLCDPhase{
                result_.lcd_phases.size(),
                event_sequence,
                current_instruction(),
                current_pc(),
                address,
                value,
                false,
                (address & 0x02U) != 0U,
                lcd_enable_known_,
                lcd_enable_,
                enable_after,
                completed,
                false,
            });
            lcd_enable_known_ = true;
            lcd_enable_ = enable_after;
            return m6809::DeviceAccess::handled;
        }
        record_mmio(address, value, NativeMMIOWriteKind::unknown);
        set_boundary(
            NativeHostBoundaryKind::unknown_mmio_write,
            address,
            true,
            value,
            true);
        return m6809::DeviceAccess::fault;
    }
};

class CatalogHooks final : public m6809::SubroutineHookBoundary {
public:
    CatalogHooks(
        const runtime_rom::Image &image,
        std::span<const std::uint8_t> catalog_body,
        m6809::Memory &memory,
        NativeHostMemory &device,
        NativeHostActivationResult &result) noexcept
        : image_(image),
          catalog_body_(catalog_body),
          memory_(memory),
          device_(device),
          result_(result) {
        for (std::size_t index = 0; index < kHookVectors.size(); ++index) {
            std::uint16_t target = 0;
            if (memory_.read16(kHookVectors[index], target) ==
                m6809::MemoryStatus::ok) {
                targets_[index] = target;
            }
        }
    }

    m6809::HookResult invoke(
        std::uint16_t target,
        m6809::Core &core) noexcept override {
        for (std::size_t index = 0; index < kHookVectors.size(); ++index) {
            const std::uint16_t vector = kHookVectors[index];
            if (targets_[index] != target) {
                continue;
            }
            bool vector_call = false;
            if (!is_vector_call(core, vector, vector_call)) {
                return m6809::HookResult::fault;
            }
            if (!vector_call) {
                continue;
            }
            if (vector == kPelPublish) {
                return device_.begin_fd2e(core, targets_[index])
                    ? m6809::HookResult::unhandled
                    : m6809::HookResult::fault;
            }
            if (vector == kRelocation) {
                return relocate_module(core, targets_[index])
                    ? m6809::HookResult::handled
                    : m6809::HookResult::fault;
            }
            if (vector == kCallbackRegistration) {
                return register_callback(core, targets_[index])
                    ? m6809::HookResult::handled
                    : m6809::HookResult::fault;
            }
            return invoke_vector(core, vector, targets_[index])
                ? m6809::HookResult::handled
                : m6809::HookResult::fault;
        }
        return m6809::HookResult::unhandled;
    }

private:
    const runtime_rom::Image &image_;
    std::span<const std::uint8_t> catalog_body_;
    m6809::Memory &memory_;
    NativeHostMemory &device_;
    NativeHostActivationResult &result_;
    std::array<std::uint16_t, kHookVectors.size()> targets_{};

    bool is_vector_call(
        const m6809::Core &core,
        std::uint16_t vector,
        bool &matches) noexcept {
        matches = false;
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        if (core.last_step().pc != call_pc || core.last_step().opcode != 0xADU) {
            return true;
        }
        std::array<std::uint8_t, 4> bytes{};
        for (std::size_t index = 0; index < bytes.size(); ++index) {
            const auto address = static_cast<std::uint16_t>(
                (static_cast<std::uint32_t>(call_pc) + index) & 0xFFFFU);
            if (memory_.read8(address, bytes[index]) != m6809::MemoryStatus::ok) {
                device_.set_boundary(
                    NativeHostBoundaryKind::memory_device,
                    address,
                    true);
                return false;
            }
        }
        matches = bytes[0] == 0xADU && bytes[1] == 0x9FU &&
            bytes[2] == static_cast<std::uint8_t>(vector >> 8U) &&
            bytes[3] == static_cast<std::uint8_t>(vector & 0x00FFU);
        return true;
    }

    bool invoke_vector(
        m6809::Core &core,
        std::uint16_t vector,
        std::uint16_t target) noexcept {
        if (vector == kPelLoad) {
            return load_pel(core, target);
        }
        if (vector == kCatalogByte || vector == kCatalogWord) {
            return read_catalog(core, vector);
        }
        return initialize_catalog(core, vector);
    }

    bool relocate_module(
        m6809::Core &core,
        std::uint16_t target) noexcept {
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        const std::uint16_t inline_address = core.state().pc;
        std::uint16_t linked_return = 0;
        if (memory_.read16(inline_address, linked_return) !=
            m6809::MemoryStatus::ok) {
            device_.set_boundary(
                NativeHostBoundaryKind::memory_device,
                memory_.fault_address(),
                true);
            return false;
        }
        const std::uint16_t relocation = static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(inline_address) - linked_return);
        if (memory_.write16(0x600DU, relocation) != m6809::MemoryStatus::ok) {
            device_.set_boundary(
                NativeHostBoundaryKind::memory_device,
                memory_.fault_address(),
                true);
            return false;
        }
        core.state().pc = static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(inline_address) + 2U);
        result_.abi_events.push_back(NativeHostABIEvent{
            result_.abi_events.size(),
            device_.next_event_sequence(),
            core.instructions(),
            call_pc,
            kRelocation,
            target,
            core.d(),
            core.state().x,
            core.state().y,
            core.state().u,
        });
        return true;
    }

    bool register_callback(
        m6809::Core &core,
        std::uint16_t target) noexcept {
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        const std::uint16_t inline_address = core.state().pc;
        std::uint16_t destination = 0;
        std::uint16_t relocation = 0;
        if (memory_.read16(inline_address, destination) !=
                m6809::MemoryStatus::ok ||
            memory_.read16(0x600DU, relocation) != m6809::MemoryStatus::ok) {
            device_.set_boundary(
                NativeHostBoundaryKind::memory_device,
                memory_.fault_address(),
                true);
            return false;
        }
        const std::uint16_t linked_address = core.d();
        const std::uint16_t runtime_address = static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(linked_address) + relocation);
        if (memory_.write16(destination, runtime_address) !=
            m6809::MemoryStatus::ok) {
            device_.set_boundary(
                NativeHostBoundaryKind::memory_device,
                memory_.fault_address(),
                true);
            return false;
        }
        core.state().pc = static_cast<std::uint16_t>(
            static_cast<std::uint32_t>(inline_address) + 2U);
        const std::uint64_t event_sequence = device_.next_event_sequence();
        result_.abi_events.push_back(NativeHostABIEvent{
            result_.abi_events.size(),
            event_sequence,
            core.instructions(),
            call_pc,
            kCallbackRegistration,
            target,
            linked_address,
            core.state().x,
            core.state().y,
            core.state().u,
        });
        result_.registered_callbacks.push_back(NativeRegisteredCallback{
            result_.registered_callbacks.size(),
            event_sequence,
            core.instructions(),
            call_pc,
            destination,
            linked_address,
            runtime_address,
        });
        return true;
    }

    void set_pel_load_boundary(
        const m6809::Core &core,
        std::uint16_t target,
        NativeHostBoundaryKind kind) noexcept {
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        device_.set_boundary(kind);
        result_.boundary.pc = call_pc;
        result_.boundary.abi_vector = kPelLoad;
        result_.boundary.abi_target = target;
        result_.boundary.d = core.d();
        result_.boundary.x = core.state().x;
        result_.boundary.y = core.state().y;
        result_.boundary.u = core.state().u;
        result_.boundary.has_abi = true;
    }

    [[nodiscard]] std::uint32_t find_microcode_image(
        const runtime_rom::RuntimeRecord &record) const noexcept {
        if (!record.pel_microcode || record.body.size() < 4U ||
            (record.body.size() - 2U) % 2U != 0U) {
            return UINT32_MAX;
        }
        const std::uint16_t origin = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(record.body[0]) << 8U) |
            record.body[1]);
        const std::size_t word_count = (record.body.size() - 2U) / 2U;
        for (std::size_t image_index = 0;
             image_index < image_.microcode_images.size();
             ++image_index) {
            const auto &candidate = image_.microcode_images[image_index];
            if (candidate.origin != origin ||
                candidate.words.size() != word_count ||
                candidate.word_count != word_count) {
                continue;
            }
            bool equal = true;
            for (std::size_t word = 0; word < word_count; ++word) {
                const std::size_t offset = 2U + word * 2U;
                const auto decoded = static_cast<std::uint16_t>(
                    (static_cast<std::uint16_t>(record.body[offset]) << 8U) |
                    record.body[offset + 1U]);
                if (candidate.words[word] != decoded) {
                    equal = false;
                    break;
                }
            }
            if (equal) {
                return static_cast<std::uint32_t>(image_index);
            }
        }
        return UINT32_MAX;
    }

    bool load_pel(m6809::Core &core, std::uint16_t target) noexcept {
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        const std::uint8_t selector = core.state().b;
        const std::uint16_t handle = core.state().x;
        const std::uint64_t event_sequence = device_.next_event_sequence();
        result_.abi_events.push_back(NativeHostABIEvent{
            result_.abi_events.size(),
            event_sequence,
            core.instructions(),
            call_pc,
            kPelLoad,
            target,
            core.d(),
            core.state().x,
            core.state().y,
            core.state().u,
        });
        if (selector < 1U || selector > 6U) {
            set_pel_load_boundary(
                core,
                target,
                NativeHostBoundaryKind::pel_load_selector);
            return false;
        }

        const runtime_rom::RuntimeRecord *source = nullptr;
        for (const auto &record : image_.records) {
            if (!record.pel_microcode ||
                record.record_id != static_cast<std::uint32_t>(handle >> 8U) ||
                record.subtype != static_cast<std::uint32_t>(handle & 0x00FFU)) {
                continue;
            }
            if (source == nullptr) {
                source = &record;
                continue;
            }
            if (source->body != record.body) {
                set_pel_load_boundary(
                    core,
                    target,
                    NativeHostBoundaryKind::pel_load_record);
                return false;
            }
        }
        if (source == nullptr) {
            set_pel_load_boundary(
                core,
                target,
                NativeHostBoundaryKind::pel_load_record);
            return false;
        }
        const std::uint32_t image_index = find_microcode_image(*source);
        if (image_index == UINT32_MAX) {
            set_pel_load_boundary(
                core,
                target,
                NativeHostBoundaryKind::pel_load_record);
            return false;
        }

        std::uint32_t overlay_index = 0;
        for (const auto &transfer : result_.pel_program_transfers) {
            if (transfer.selector == selector) {
                ++overlay_index;
            }
        }
        const std::uint16_t origin = static_cast<std::uint16_t>(
            (static_cast<std::uint16_t>(source->body[0]) << 8U) |
            source->body[1]);
        const std::uint32_t word_count = static_cast<std::uint32_t>(
            (source->body.size() - 2U) / 2U);
        result_.pel_program_transfers.push_back(NativePelProgramTransfer{
            result_.pel_program_transfers.size(),
            event_sequence,
            core.instructions(),
            call_pc,
            handle,
            origin,
            word_count,
            image_index,
            overlay_index,
            selector,
            static_cast<std::uint8_t>(selector - 1U),
            selector <= 3U,
        });
        if (!device_.notify_program_load(
                result_.pel_program_transfers.back())) {
            return false;
        }

        // Exact successful OS 2.17 end state. FD30 preserves all general
        // registers and unrelated condition-code bits.
        device_.set_control_output(3U, true);
        device_.set_control_output(2U, true);
        core.state().cc = static_cast<std::uint8_t>(
            core.state().cc | m6809::kCCZero);
        return true;
    }

    bool read_catalog(m6809::Core &core, std::uint16_t vector) noexcept {
        const CatalogWidth width = vector == kCatalogByte
            ? CatalogWidth::unsigned_byte
            : CatalogWidth::big_endian_word;
        std::uint16_t value = 0;
        const auto status = read_catalog_value(
            catalog_body_,
            core.state().x,
            width,
            value);
        if (status != CatalogMapStatus::ok) {
            set_catalog_boundary(core, status, NativeHostBoundaryKind::catalog_range);
            return false;
        }
        if (vector == kCatalogByte) {
            core.state().b = static_cast<std::uint8_t>(value & 0x00FFU);
        } else {
            core.set_d(value);
        }
        return true;
    }

    bool initialize_catalog(m6809::Core &core, std::uint16_t vector) noexcept {
        const CatalogWidth width = vector == kCatalogByteInitialize
            ? CatalogWidth::signed_byte
            : vector == kCatalogUnsignedByteInitialize
            ? CatalogWidth::unsigned_byte
            : CatalogWidth::big_endian_word;
        const std::uint16_t call_pc = decrement16(core.state().pc, 4U);
        std::uint16_t cursor = core.state().pc;
        const std::uint8_t saved_a = core.state().a;
        const std::uint8_t saved_b = core.state().b;
        const std::uint16_t saved_x = core.state().x;
        const std::uint16_t saved_y = core.state().y;
        const std::uint16_t saved_u = core.state().u;
        std::size_t bytes_examined = 0;

        while (bytes_examined < m6809::kMemoryBytes) {
            std::uint8_t selector = 0;
            if (memory_.read8(cursor, selector) != m6809::MemoryStatus::ok) {
                device_.set_boundary(
                    NativeHostBoundaryKind::memory_device,
                    cursor,
                    true);
                return false;
            }
            cursor = static_cast<std::uint16_t>(
                (static_cast<std::uint32_t>(cursor) + 1U) & 0xFFFFU);
            ++bytes_examined;
            if (selector == 0U) {
                core.state().pc = cursor;
                core.state().a = saved_a;
                core.state().b = saved_b;
                core.state().x = saved_x;
                core.state().y = saved_y;
                core.state().u = saved_u;
                set_nz16(core.state(), cursor);
                return true;
            }
            if (bytes_examined >= m6809::kMemoryBytes) {
                break;
            }
            std::uint8_t destination_low = 0;
            if (memory_.read8(cursor, destination_low) !=
                m6809::MemoryStatus::ok) {
                device_.set_boundary(
                    NativeHostBoundaryKind::memory_device,
                    cursor,
                    true);
                return false;
            }
            cursor = static_cast<std::uint16_t>(
                (static_cast<std::uint32_t>(cursor) + 1U) & 0xFFFFU);
            ++bytes_examined;

            std::uint16_t value = 0;
            const auto status = read_catalog_value(
                catalog_body_,
                selector,
                width,
                value);
            if (status != CatalogMapStatus::ok) {
                set_catalog_boundary(
                    core,
                    status,
                    NativeHostBoundaryKind::catalog_range);
                return false;
            }
            // FE08 reads catalog bytes in raw big-endian order, but every
            // recovered ULTRA-TAP (and factory) publisher applies those host
            // words after an explicit byte swap before FCEE/FCF2 arithmetic.
            // The 70-/86-byte publisher bodies have no EXG; apply the recovered
            // conversion here so $70xx matches the swapped source domain
            // (FDFF→FFFD, 6400→0064) that yields factory D3C/D1E.
            if (vector == kCatalogWordInitialize) {
                value = static_cast<std::uint16_t>(
                    (value << 8U) | (value >> 8U));
            }
            const std::uint16_t destination = static_cast<std::uint16_t>(
                0x7000U | destination_low);
            if (memory_.write16(destination, value) !=
                m6809::MemoryStatus::ok) {
                device_.set_boundary(
                    NativeHostBoundaryKind::memory_device,
                    destination,
                    true);
                return false;
            }
            result_.catalog_sram_writes.push_back(NativeCatalogSRAMWrite{
                result_.catalog_sram_writes.size(),
                device_.next_event_sequence(),
                core.instructions(),
                call_pc,
                vector,
                CatalogWrite{
                    selector,
                    static_cast<std::size_t>(selector - 0x10U),
                    destination,
                    value,
                    width,
                },
            });
        }

        set_catalog_boundary(
            core,
            CatalogMapStatus::unterminated_inline_list,
            NativeHostBoundaryKind::catalog_inline_list);
        return false;
    }

    void set_catalog_boundary(
        const m6809::Core &core,
        CatalogMapStatus status,
        NativeHostBoundaryKind kind) noexcept {
        device_.set_boundary(kind);
        result_.boundary.pc = decrement16(core.state().pc, 4U);
        result_.boundary.catalog_status = status;
    }

    static void set_nz16(m6809::State &state, std::uint16_t value) noexcept {
        constexpr std::uint8_t clear =
            m6809::kCCNegative | m6809::kCCZero | m6809::kCCOverflow;
        state.cc = static_cast<std::uint8_t>(
            state.cc & static_cast<std::uint8_t>(~clear));
        if ((value & 0x8000U) != 0U) {
            state.cc = static_cast<std::uint8_t>(state.cc | m6809::kCCNegative);
        }
        if (value == 0U) {
            state.cc = static_cast<std::uint8_t>(state.cc | m6809::kCCZero);
        }
    }
};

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

std::uint64_t continuation_event_sequence(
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
    include_last_event_sequence(result.pelfirq_acknowledgements, known, maximum);
    include_last_event_sequence(result.quick_status_reads, known, maximum);
    include_last_event_sequence(result.lcd_phases, known, maximum);
    include_last_event_sequence(result.abi_events, known, maximum);
    include_last_event_sequence(result.pel_data_writes, known, maximum);
    include_last_event_sequence(result.registered_callbacks, known, maximum);
    include_last_event_sequence(result.catalog_sram_writes, known, maximum);
    return known ? maximum + 1U : 0U;
}

bool valid_rom_set(const runtime_rom::Image &image) noexcept {
    if (image.system_rom.size() != kSystemROMBytes) {
        return false;
    }
    for (const auto &rom : image.upgrade_roms) {
        if (rom.size() != kUpgradeROMBytes) {
            return false;
        }
    }
    return true;
}

bool valid_host_module(
    const runtime_rom::Image &image,
    const runtime_rom::RuntimeRecord &module) noexcept {
    if (module.rom_slot < 2U || module.rom_slot > 5U ||
        module.physical_bank >= 16U || module.body.empty() ||
        module.body_cpu_address > kLowWindowEnd ||
        module.body.size() >
            0x4000U - static_cast<std::size_t>(module.body_cpu_address)) {
        return false;
    }
    const std::size_t slot = module.rom_slot - 2U;
    const std::size_t offset =
        static_cast<std::size_t>(module.physical_bank) * 0x4000U +
        module.body_cpu_address;
    const auto &rom = image.upgrade_roms[slot];
    return offset <= rom.size() && module.body.size() <= rom.size() - offset &&
        std::equal(module.body.begin(), module.body.end(), rom.data() + offset);
}

NativeHostStatus status_from_core(
    m6809::Status status,
    const NativeHostBoundary &boundary) noexcept {
    if (boundary.kind == NativeHostBoundaryKind::catalog_range ||
        boundary.kind == NativeHostBoundaryKind::catalog_inline_list) {
        return NativeHostStatus::catalog_error;
    }
    if (boundary.kind != NativeHostBoundaryKind::none) {
        return NativeHostStatus::boundary;
    }
    switch (status) {
    case m6809::Status::ok: return NativeHostStatus::returned;
    case m6809::Status::invalid_argument: return NativeHostStatus::invalid_argument;
    case m6809::Status::unsupported_opcode:
        return NativeHostStatus::unsupported_opcode;
    case m6809::Status::unsupported_indexed_mode:
        return NativeHostStatus::unsupported_indexed_mode;
    case m6809::Status::unsupported_register:
        return NativeHostStatus::unsupported_register;
    case m6809::Status::register_width_mismatch:
        return NativeHostStatus::register_width_mismatch;
    case m6809::Status::memory_fault: return NativeHostStatus::memory_error;
    case m6809::Status::stack_fault: return NativeHostStatus::stack_error;
    case m6809::Status::hook_fault: return NativeHostStatus::hook_error;
    case m6809::Status::budget_exhausted:
        return NativeHostStatus::instruction_budget;
    case m6809::Status::paused: return NativeHostStatus::boundary;
    }
    return NativeHostStatus::memory_error;
}

NativeHostBoundaryKind boundary_from_core(m6809::Status status) noexcept {
    switch (status) {
    case m6809::Status::ok: return NativeHostBoundaryKind::none;
    case m6809::Status::invalid_argument:
        return NativeHostBoundaryKind::invalid_argument;
    case m6809::Status::unsupported_opcode:
        return NativeHostBoundaryKind::opcode;
    case m6809::Status::unsupported_indexed_mode:
        return NativeHostBoundaryKind::indexed_mode;
    case m6809::Status::unsupported_register:
        return NativeHostBoundaryKind::transfer_register;
    case m6809::Status::register_width_mismatch:
        return NativeHostBoundaryKind::register_width;
    case m6809::Status::memory_fault:
        return NativeHostBoundaryKind::memory_device;
    case m6809::Status::stack_fault: return NativeHostBoundaryKind::stack;
    case m6809::Status::hook_fault: return NativeHostBoundaryKind::hook;
    case m6809::Status::budget_exhausted:
        return NativeHostBoundaryKind::instruction_budget;
    case m6809::Status::paused:
        return NativeHostBoundaryKind::brain_port_provider;
    }
    return NativeHostBoundaryKind::memory_device;
}

}  // namespace

NativeHostActivationResult run_native_host_activation(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options) {
    NativeHostActivationResult result;
    result.algorithm_id = options.algorithm_id;
    result.catalog_index = options.catalog_index;
    if (options.max_instructions == 0U || (options.quick_status & 0x20U) != 0U) {
        result.status = NativeHostStatus::invalid_argument;
        result.boundary.kind = NativeHostBoundaryKind::invalid_argument;
        return result;
    }
    if (!valid_rom_set(image)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return result;
    }
    BootFIRQBaseline boot_firq{};
    if (options.initialize_rom_boot_firq_handler &&
        !decode_boot_firq_baseline(image, boot_firq)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return result;
    }

    ResolvedInputs inputs;
    const auto resolve_status = resolve_activation_inputs(
        image,
        options.algorithm_id,
        options.catalog_index,
        inputs);
    result.resolve_status = resolve_status;
    if (resolve_status != ResolveStatus::ok || inputs.host_module == nullptr ||
        inputs.catalog_body() == nullptr) {
        result.status = NativeHostStatus::resolve_error;
        result.boundary.kind = NativeHostBoundaryKind::resolve;
        result.boundary.resolve_status = resolve_status;
        return result;
    }

    const auto &module = *inputs.host_module;
    if (!valid_host_module(image, module)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return result;
    }
    result.entry_pc = module.body_cpu_address;
    const auto initial_page = static_cast<std::uint8_t>(
        ((module.rom_slot - 2U) << 4U) | module.physical_bank);

    // U51 is write-only. OS 2.17 restores it from the authoritative shadow at
    // $600B (not from a hardware readback), so isolated module entry must seed
    // both sides with the selected module page.
    if (options.initialize_rom_boot_firq_handler) {
        const auto offset = static_cast<std::size_t>(
            boot_firq.handler_address - kFixedSRAMStart);
        for (std::size_t index = 0; index < boot_firq.handler.size(); ++index) {
            result.processor_sram[offset + index] = boot_firq.handler[index];
        }
    }
    result.processor_sram[0x000BU] = initial_page;

    m6809::Memory memory;
    NativeHostMemory device(image, options, result, initial_page);
    memory.set_device(&device);
    const auto &catalog = *inputs.catalog_body();
    CatalogHooks hooks(
        image,
        std::span<const std::uint8_t>(catalog.data(), catalog.size()),
        memory,
        device,
        result);
    m6809::State initial_state{};
    initial_state.u = kUpgradeOSUserStack;
    initial_state.s = kUpgradeOSSystemStack;
    m6809::Core core(memory, initial_state, &hooks);
    device.set_core(&core);

    const auto run = core.call(
        module.body_cpu_address,
        options.return_pc,
        options.max_instructions,
        device.transport_pause_flag());
    result.instructions = core.instructions();
    result.e_cycles = device.cycle_base() + core.e_cycles();
    result.final_state = core.state();
    result.final_brain_page = device.brain_page();
    if (run.paused) {
        device.set_transport_pause_boundary();
        result.boundary.pc = core.state().pc;
    }
    if (device.fd2e_pending() &&
        result.boundary.kind == NativeHostBoundaryKind::none) {
        device.set_boundary(NativeHostBoundaryKind::pel_publish_transport);
    }
    result.status = status_from_core(run.status, result.boundary);
    result.boundary.core_status = run.status;
    if (result.boundary.kind == NativeHostBoundaryKind::none &&
        run.status != m6809::Status::ok) {
        result.boundary.kind = boundary_from_core(run.status);
        result.boundary.pc = core.state().pc;
        result.boundary.opcode = core.fault_opcode();
    }
    return result;
}

NativeHostActivationResult continue_native_host_activation(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &paused) {
    NativeHostActivationResult result = paused;
    const bool committed_transport_pause =
        paused.status == NativeHostStatus::boundary &&
        paused.boundary.kind ==
            NativeHostBoundaryKind::host_transport_provider &&
        paused.boundary.has_value &&
        paused.boundary.value == static_cast<std::uint8_t>(
            NativeHostTransportStatus::unavailable) &&
        paused.boundary.core_status == m6809::Status::ok;
    const bool retryable_read_pause =
        paused.status == NativeHostStatus::boundary &&
        paused.boundary.kind == NativeHostBoundaryKind::brain_port_provider &&
        paused.boundary.has_value &&
        paused.boundary.value == static_cast<std::uint8_t>(
            NativeHostReadbackStatus::unavailable) &&
        paused.boundary.core_status == m6809::Status::paused;
    if ((!committed_transport_pause && !retryable_read_pause) ||
        options.algorithm_id == 0U ||
        options.algorithm_id != paused.algorithm_id ||
        options.catalog_index != paused.catalog_index ||
        options.max_instructions == 0U ||
        paused.instructions >= options.max_instructions ||
        paused.final_state.s < 2U ||
        (options.quick_status & 0x20U) != 0U) {
        result.status = NativeHostStatus::invalid_argument;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::invalid_argument;
        return result;
    }
    if (!valid_rom_set(image)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return result;
    }

    ResolvedInputs inputs;
    const auto resolve_status = resolve_activation_inputs(
        image,
        options.algorithm_id,
        options.catalog_index,
        inputs);
    result.resolve_status = resolve_status;
    if (resolve_status != ResolveStatus::ok || inputs.host_module == nullptr ||
        inputs.catalog_body() == nullptr) {
        result.status = NativeHostStatus::resolve_error;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::resolve;
        result.boundary.resolve_status = resolve_status;
        return result;
    }
    if (!valid_host_module(image, *inputs.host_module)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return result;
    }

    result.status = NativeHostStatus::invalid_argument;
    result.boundary = {};
    m6809::Memory memory;
    NativeHostMemory device(
        image,
        options,
        result,
        paused.final_brain_page,
        continuation_event_sequence(paused),
        true);
    memory.set_device(&device);
    const auto &catalog = *inputs.catalog_body();
    CatalogHooks hooks(
        image,
        std::span<const std::uint8_t>(catalog.data(), catalog.size()),
        memory,
        device,
        result);
    m6809::Core core(memory, paused.final_state, &hooks);
    device.set_core(&core);

    const auto remaining = options.max_instructions - paused.instructions;
    const auto run = core.run(
        options.return_pc,
        remaining,
        device.transport_pause_flag());
    result.instructions = paused.instructions + core.instructions();
    result.e_cycles = device.cycle_base() + core.e_cycles();
    result.final_state = core.state();
    result.final_brain_page = device.brain_page();
    if (run.paused) {
        device.set_transport_pause_boundary();
        result.boundary.pc = core.state().pc;
    }
    if (device.fd2e_pending() &&
        result.boundary.kind == NativeHostBoundaryKind::none) {
        device.set_boundary(NativeHostBoundaryKind::pel_publish_transport);
    }
    result.status = status_from_core(run.status, result.boundary);
    result.boundary.core_status = run.status;
    if (result.boundary.kind == NativeHostBoundaryKind::none &&
        run.status != m6809::Status::ok) {
        result.boundary.kind = boundary_from_core(run.status);
        result.boundary.pc = core.state().pc;
        result.boundary.opcode = core.fault_opcode();
    }
    return result;
}

NativeHostTraceCursor native_host_trace_cursor(
    const NativeHostActivationResult &result) noexcept {
    return NativeHostTraceCursor{
        result.page_writes.size(),
        result.mmio_writes.size(),
        result.bus_publications.size(),
        result.pel_program_transfers.size(),
        result.pel_data_publications.size(),
        result.fixed_port_writes.size(),
        result.fixed_port_reads.size(),
        result.fader_captures.size(),
        result.control_latch_writes.size(),
        result.pelfirq_acknowledgements.size(),
        result.quick_status_reads.size(),
        result.lcd_phases.size(),
        result.abi_events.size(),
        result.pel_data_writes.size(),
        result.registered_callbacks.size(),
        result.catalog_sram_writes.size(),
    };
}

NativeHostCallbackExecution run_native_host_callback(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &initialized,
    const NativeHostCallbackInvocation &invocation) {
    NativeHostCallbackExecution execution;
    execution.result = initialized;
    execution.trace_begin = native_host_trace_cursor(initialized);
    auto &result = execution.result;

    const auto fail_invalid = [&result]() -> NativeHostCallbackExecution * {
        result.status = NativeHostStatus::invalid_argument;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::invalid_argument;
        return nullptr;
    };
    const bool typed_live_boundary =
        initialized.status == NativeHostStatus::boundary &&
        (initialized.boundary.kind == NativeHostBoundaryKind::brain_port_read ||
         initialized.boundary.kind ==
             NativeHostBoundaryKind::brain_port_provider ||
         initialized.boundary.kind ==
             NativeHostBoundaryKind::host_transport_provider);
    if (options.algorithm_id == 0U ||
        options.algorithm_id != initialized.algorithm_id ||
        options.catalog_index != initialized.catalog_index ||
        invocation.max_instructions == 0U || invocation.address > kLowWindowEnd ||
        invocation.return_pc == invocation.address ||
        invocation.registers.s < 2U || (options.quick_status & 0x20U) != 0U ||
        (initialized.status != NativeHostStatus::returned &&
         !typed_live_boundary)) {
        static_cast<void>(fail_invalid());
        return execution;
    }
    if (!valid_rom_set(image)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return execution;
    }

    ResolvedInputs inputs;
    const auto resolve_status = resolve_activation_inputs(
        image,
        options.algorithm_id,
        options.catalog_index,
        inputs);
    result.resolve_status = resolve_status;
    if (resolve_status != ResolveStatus::ok || inputs.host_module == nullptr ||
        inputs.catalog_body() == nullptr) {
        result.status = NativeHostStatus::resolve_error;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::resolve;
        result.boundary.resolve_status = resolve_status;
        return execution;
    }

    const auto &module = *inputs.host_module;
    if (!valid_host_module(image, module)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return execution;
    }
    result.status = NativeHostStatus::invalid_argument;
    result.boundary = {};
    result.entry_pc = invocation.address;
    result.instructions = 0U;
    const auto module_page = static_cast<std::uint8_t>(
        ((module.rom_slot - 2U) << 4U) | module.physical_bank);
    // The front-panel dispatcher selects the callback's owning ROM page and
    // keeps the OS shadow coherent before entering the linked address. This is
    // dispatcher setup, so it is deliberately not appended as a CPU write.
    result.processor_sram[0x000BU] = module_page;

    m6809::Memory memory;
    NativeHostMemory device(
        image,
        options,
        result,
        module_page,
        continuation_event_sequence(initialized),
        true);
    memory.set_device(&device);
    const auto &catalog = *inputs.catalog_body();
    CatalogHooks hooks(
        image,
        std::span<const std::uint8_t>(catalog.data(), catalog.size()),
        memory,
        device,
        result);
    auto initial_state = invocation.registers;
    initial_state.pc = 0U;
    m6809::Core core(memory, initial_state, &hooks);
    device.set_core(&core);

    const auto run = core.call(
        invocation.address,
        invocation.return_pc,
        invocation.max_instructions,
        device.transport_pause_flag());
    result.instructions = core.instructions();
    result.e_cycles = device.cycle_base() + core.e_cycles();
    result.final_state = core.state();
    result.final_brain_page = device.brain_page();
    if (run.paused) {
        device.set_transport_pause_boundary();
        result.boundary.pc = core.state().pc;
    }
    if (device.fd2e_pending() &&
        result.boundary.kind == NativeHostBoundaryKind::none) {
        device.set_boundary(NativeHostBoundaryKind::pel_publish_transport);
    }
    result.status = status_from_core(run.status, result.boundary);
    result.boundary.core_status = run.status;
    if (result.boundary.kind == NativeHostBoundaryKind::none &&
        run.status != m6809::Status::ok) {
        result.boundary.kind = boundary_from_core(run.status);
        result.boundary.pc = core.state().pc;
        result.boundary.opcode = core.fault_opcode();
    }
    return execution;
}

NativeHostCallbackExecution run_native_host_firq_handler(
    const runtime_rom::Image &image,
    const NativeHostActivationOptions &options,
    const NativeHostActivationResult &initialized,
    std::uint16_t firq_entry,
    std::uint64_t max_instructions) {
    NativeHostCallbackExecution execution;
    execution.result = initialized;
    execution.trace_begin = native_host_trace_cursor(initialized);
    auto &result = execution.result;

    const bool typed_live_boundary =
        initialized.status == NativeHostStatus::boundary &&
        (initialized.boundary.kind == NativeHostBoundaryKind::brain_port_read ||
         initialized.boundary.kind ==
             NativeHostBoundaryKind::brain_port_provider ||
         initialized.boundary.kind ==
             NativeHostBoundaryKind::host_transport_provider);
    const auto interrupted_s = initialized.final_state.s;
    if (options.algorithm_id == 0U ||
        options.algorithm_id != initialized.algorithm_id ||
        options.catalog_index != initialized.catalog_index ||
        max_instructions == 0U || firq_entry < kFixedSystemROMStart ||
        firq_entry == initialized.final_state.pc ||
        interrupted_s < static_cast<std::uint16_t>(kFixedSRAMStart + 3U) ||
        interrupted_s > static_cast<std::uint16_t>(kFixedSRAMEnd + 1U) ||
        initialized.e_cycles >
            std::numeric_limits<std::uint64_t>::max() - 10U ||
        (options.quick_status & 0x20U) != 0U ||
        (initialized.status != NativeHostStatus::returned &&
         !typed_live_boundary)) {
        result.status = NativeHostStatus::invalid_argument;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::invalid_argument;
        return execution;
    }
    if (!valid_rom_set(image)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return execution;
    }

    ResolvedInputs inputs;
    const auto resolve_status = resolve_activation_inputs(
        image,
        options.algorithm_id,
        options.catalog_index,
        inputs);
    result.resolve_status = resolve_status;
    if (resolve_status != ResolveStatus::ok || inputs.host_module == nullptr ||
        inputs.catalog_body() == nullptr) {
        result.status = NativeHostStatus::resolve_error;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::resolve;
        result.boundary.resolve_status = resolve_status;
        return execution;
    }
    if (!valid_host_module(image, *inputs.host_module)) {
        result.status = NativeHostStatus::invalid_rom_set;
        result.boundary = {};
        result.boundary.kind = NativeHostBoundaryKind::rom_image;
        return execution;
    }

    result.status = NativeHostStatus::invalid_argument;
    result.boundary = {};

    // A hardware FIRQ takes ten E cycles and stacks only PC and CC, with E
    // clear in the saved frame. The live CC presented to the vector has both
    // interrupt masks set; the ROM entry may subsequently alter them.
    const auto interrupted_pc = initialized.final_state.pc;
    const auto stacked_cc = static_cast<std::uint8_t>(
        initialized.final_state.cc &
        static_cast<std::uint8_t>(~m6809::kCCEntire));
    const auto stacked_cc_address = static_cast<std::uint16_t>(
        interrupted_s - 3U);
    const auto stacked_pc_high_address = static_cast<std::uint16_t>(
        interrupted_s - 2U);
    const auto stacked_pc_low_address = static_cast<std::uint16_t>(
        interrupted_s - 1U);
    result.processor_sram[static_cast<std::size_t>(
        stacked_cc_address - kFixedSRAMStart)] = stacked_cc;
    result.processor_sram[static_cast<std::size_t>(
        stacked_pc_high_address - kFixedSRAMStart)] =
        static_cast<std::uint8_t>(interrupted_pc >> 8U);
    result.processor_sram[static_cast<std::size_t>(
        stacked_pc_low_address - kFixedSRAMStart)] =
        static_cast<std::uint8_t>(interrupted_pc);
    result.e_cycles = initialized.e_cycles + 10U;

    m6809::Memory memory;
    NativeHostMemory device(
        image,
        options,
        result,
        initialized.final_brain_page,
        continuation_event_sequence(initialized),
        true);
    memory.set_device(&device);
    const auto &catalog = *inputs.catalog_body();
    CatalogHooks hooks(
        image,
        std::span<const std::uint8_t>(catalog.data(), catalog.size()),
        memory,
        device,
        result);
    auto firq_state = initialized.final_state;
    firq_state.s = stacked_cc_address;
    firq_state.pc = firq_entry;
    firq_state.cc = static_cast<std::uint8_t>(
        stacked_cc | m6809::kCCFIRQMask | m6809::kCCIRQMask);
    m6809::Core core(memory, firq_state, &hooks);
    device.set_core(&core);

    const auto run = core.run(
        interrupted_pc,
        max_instructions,
        device.transport_pause_flag());
    result.instructions = initialized.instructions + core.instructions();
    result.e_cycles = device.cycle_base() + core.e_cycles();
    result.final_state = core.state();
    result.final_brain_page = device.brain_page();
    if (run.paused) {
        device.set_transport_pause_boundary();
        result.boundary.pc = core.state().pc;
    }
    if (device.fd2e_pending() &&
        result.boundary.kind == NativeHostBoundaryKind::none) {
        device.set_boundary(NativeHostBoundaryKind::pel_publish_transport);
    }
    result.status = status_from_core(run.status, result.boundary);
    result.boundary.core_status = run.status;
    if (result.boundary.kind == NativeHostBoundaryKind::none &&
        run.status != m6809::Status::ok) {
        result.boundary.kind = boundary_from_core(run.status);
        result.boundary.pc = core.state().pc;
        result.boundary.opcode = core.fault_opcode();
    }
    return execution;
}

NativeSnapshotStatus make_native_host_runtime_snapshot(
    const runtime_rom::Image &image,
    const NativeHostActivationResult &activation,
    NativeHostRuntimeSnapshot &out) noexcept {
    try {
        if (activation.algorithm_id == 0U) {
            return NativeSnapshotStatus::invalid_argument;
        }
        if (activation.status != NativeHostStatus::returned ||
            activation.boundary.kind != NativeHostBoundaryKind::none) {
            return NativeSnapshotStatus::activation_not_ready;
        }

        const auto algorithm = std::lower_bound(
            image.algorithms.begin(),
            image.algorithms.end(),
            activation.algorithm_id,
            [](const runtime_rom::AlgorithmInfo &candidate, std::uint32_t id) {
                return candidate.id < id;
            });
        if (algorithm == image.algorithms.end() ||
            algorithm->id != activation.algorithm_id) {
            return NativeSnapshotStatus::program_plan_mismatch;
        }
        if (activation.catalog_index != kDefaultAlgorithmCatalog &&
            (activation.catalog_index >= image.catalog_programs.size() ||
             image.catalog_programs[activation.catalog_index].algorithm_id !=
                 algorithm->family_id)) {
            return NativeSnapshotStatus::invalid_argument;
        }

        constexpr std::uint8_t q2 = static_cast<std::uint8_t>(1U << 2U);
        constexpr std::uint8_t q3 = static_cast<std::uint8_t>(1U << 3U);
        if ((activation.control_output_known_mask & (q2 | q3)) != (q2 | q3) ||
            (activation.control_output_value_mask & q2) == 0U ||
            (activation.control_output_value_mask & q3) != 0U) {
            return NativeSnapshotStatus::pel_not_released;
        }
        if (activation.pelfirq_known && activation.pelfirq_pending) {
            return NativeSnapshotStatus::pel_not_released;
        }

        NativeHostRuntimeSnapshot candidate;
        candidate.source_status = activation.status;
        candidate.source_boundary = activation.boundary;
        candidate.source_controller_parked = activation.controller_parked;
        candidate.algorithm_id = activation.algorithm_id;
        candidate.catalog_index = activation.catalog_index;
        candidate.control_output_known_mask =
            activation.control_output_known_mask;
        candidate.control_output_value_mask =
            activation.control_output_value_mask;
        candidate.pelfirq_known = activation.pelfirq_known;
        candidate.pelfirq_pending = activation.pelfirq_pending;

        std::array<std::uint32_t, 6> overlay_counts{};
        std::size_t physical_index = 0;
        std::uint64_t last_transfer_event = 0;
        bool has_transfer_event = false;
        for (std::size_t index = 0;
             index < activation.pel_program_transfers.size();
             ++index) {
            const auto &transfer = activation.pel_program_transfers[index];
            if (transfer.sequence != index || transfer.selector < 1U ||
                transfer.selector > 6U ||
                (has_transfer_event &&
                 transfer.event_sequence <= last_transfer_event)) {
                return NativeSnapshotStatus::invalid_event_order;
            }
            has_transfer_event = true;
            last_transfer_event = transfer.event_sequence;
            const auto selector_index = static_cast<std::size_t>(
                transfer.selector - 1U);
            if (transfer.overlay_index != overlay_counts[selector_index]++) {
                return NativeSnapshotStatus::program_plan_mismatch;
            }
            const auto *microcode = image.microcode_image(transfer.image_index);
            if (microcode == nullptr || microcode->origin != transfer.origin ||
                microcode->word_count != transfer.word_count ||
                microcode->words.size() != transfer.word_count ||
                transfer.handle != static_cast<std::uint16_t>(
                    ((microcode->record_id & 0x00FFU) << 8U) |
                    (microcode->subtype & 0x00FFU))) {
                return NativeSnapshotStatus::program_plan_mismatch;
            }
            if (transfer.physical_pel) {
                if (transfer.pel >= kPelCount ||
                    transfer.selector != transfer.pel + 1U ||
                    physical_index >= algorithm->microcode_loads.size()) {
                    return NativeSnapshotStatus::program_plan_mismatch;
                }
                const auto &expected =
                    algorithm->microcode_loads[physical_index++];
                if (expected.pel != transfer.pel ||
                    expected.record_id != microcode->record_id ||
                    expected.subtype != microcode->subtype ||
                    expected.image_index != transfer.image_index) {
                    return NativeSnapshotStatus::program_plan_mismatch;
                }
            }
        }
        if (physical_index != algorithm->microcode_loads.size()) {
            return NativeSnapshotStatus::program_plan_mismatch;
        }
        candidate.pel_program_transfers =
            activation.pel_program_transfers;

        std::uint64_t last_publication_event = 0;
        bool has_publication_event = false;
        for (std::size_t index = 0;
             index < activation.pel_data_publications.size();
             ++index) {
            const auto &publication = activation.pel_data_publications[index];
            if (publication.sequence != index ||
                (has_publication_event &&
                 publication.event_sequence <= last_publication_event) ||
                publication.cache_transaction >=
                    activation.bus_publications.size() ||
                publication.publication_transaction >=
                    activation.bus_publications.size()) {
                return NativeSnapshotStatus::invalid_event_order;
            }
            has_publication_event = true;
            last_publication_event = publication.event_sequence;
            const auto &cache =
                activation.bus_publications[publication.cache_transaction];
            const auto &transport =
                activation.bus_publications[publication.publication_transaction];
            if (cache.role != NativeBusPublicationRole::fd2e_cache_redrive ||
                transport.role != NativeBusPublicationRole::fd2e_publication ||
                !cache.has_fd2e_sequence || !transport.has_fd2e_sequence ||
                cache.fd2e_sequence != index ||
                transport.fd2e_sequence != index || cache.address != 0U ||
                cache.value != publication.cached_redrive_value ||
                transport.address != publication.destination ||
                transport.value != publication.value ||
                publication.pel_mask !=
                    ((publication.destination >> 8U) & 0x07U) ||
                publication.data_cell !=
                    (publication.destination & 0x00FFU)) {
                return NativeSnapshotStatus::pel_data_transport_mismatch;
            }
        }
        candidate.pel_data_publications =
            activation.pel_data_publications;

        for (std::size_t index = 0;
             index < activation.pel_data_writes.size();
             ++index) {
            const auto &write = activation.pel_data_writes[index];
            if (write.sequence != index || write.pel >= kPelCount ||
                write.address >= kPelDataWords ||
                write.publication_sequence >=
                    activation.bus_publications.size()) {
                return NativeSnapshotStatus::pel_data_transport_mismatch;
            }
            const auto &publication =
                activation.bus_publications[write.publication_sequence];
            const auto selector_bit = static_cast<std::uint16_t>(
                0x0100U << write.pel);
            if (publication.event_sequence != write.event_sequence ||
                publication.address != write.selector ||
                publication.value != write.value ||
                (write.selector & selector_bit) == 0U ||
                (write.selector & 0x00FFU) != write.address) {
                return NativeSnapshotStatus::pel_data_transport_mismatch;
            }
            candidate.pel_data_ram[write.pel][write.address] = write.value;
            const std::size_t mask_byte = write.address / 8U;
            const auto mask_bit = static_cast<std::uint8_t>(
                1U << (write.address % 8U));
            candidate.pel_data_known[write.pel][mask_byte] =
                static_cast<std::uint8_t>(
                    candidate.pel_data_known[write.pel][mask_byte] | mask_bit);
        }
        for (std::size_t pel = 0; pel < kPelCount; ++pel) {
            for (std::size_t address = 0; address < kPelDataWords; ++address) {
                if (native_snapshot_pel_data_known(candidate, pel, address) &&
                    candidate.pel_data_ram[pel][address] !=
                        activation.pel_data_ram[pel][address]) {
                    return NativeSnapshotStatus::pel_data_transport_mismatch;
                }
            }
        }

        std::uint64_t last_port_event = 0;
        bool has_port_event = false;
        for (std::size_t index = 0;
             index < activation.fixed_port_writes.size();
             ++index) {
            const auto &write = activation.fixed_port_writes[index];
            if (write.sequence != index || write.port >= 8U ||
                (has_port_event && write.event_sequence <= last_port_event)) {
                return NativeSnapshotStatus::invalid_event_order;
            }
            has_port_event = true;
            last_port_event = write.event_sequence;
            if (write.port == 0U) {
                const auto action = static_cast<std::uint8_t>(
                    (write.value >> 13U) & 0x07U);
                if (action == 2U || action == 3U || action == 7U) {
                    return NativeSnapshotStatus::unknown_control_action;
                }
                if (action == 4U) {
                    const auto flag = static_cast<std::uint8_t>(
                        (write.value >> 10U) & 0x07U);
                    const auto flag_mask = static_cast<std::uint8_t>(1U << flag);
                    candidate.flag_known_mask = static_cast<std::uint8_t>(
                        candidate.flag_known_mask | flag_mask);
                    if ((write.value & 1U) != 0U) {
                        candidate.flag_value_mask = static_cast<std::uint8_t>(
                            candidate.flag_value_mask | flag_mask);
                    } else {
                        candidate.flag_value_mask = static_cast<std::uint8_t>(
                            candidate.flag_value_mask &
                            static_cast<std::uint8_t>(~flag_mask));
                    }
                }
            } else if (write.port == 5U || write.port == 6U) {
                return NativeSnapshotStatus::unsupported_port_write;
            }
            const auto port_mask = static_cast<std::uint8_t>(1U << write.port);
            candidate.fixed_port_known_mask = static_cast<std::uint8_t>(
                candidate.fixed_port_known_mask | port_mask);
            candidate.fixed_port_values[write.port] = write.value;
            if (write.port >= 1U && write.port <= 3U) {
                const auto mailbox = static_cast<std::size_t>(write.port - 1U);
                candidate.mailbox_values[mailbox] = write.value;
                candidate.mailbox_known_mask = static_cast<std::uint8_t>(
                    candidate.mailbox_known_mask | (1U << mailbox));
            }
        }
        candidate.ordered_fixed_port_writes = activation.fixed_port_writes;

        if (!activation.bus_publications.empty()) {
            const auto &last = activation.bus_publications.back();
            candidate.host_address = last.address;
            candidate.host_data = last.value;
            candidate.host_address_known = true;
            candidate.host_data_known = true;
        }
        out = std::move(candidate);
        return NativeSnapshotStatus::ok;
    } catch (const std::bad_alloc &) {
        return NativeSnapshotStatus::out_of_memory;
    } catch (...) {
        return NativeSnapshotStatus::invalid_argument;
    }
}

const char *native_host_status_message(NativeHostStatus status) noexcept {
    switch (status) {
    case NativeHostStatus::returned: return "returned";
    case NativeHostStatus::invalid_argument: return "invalid argument";
    case NativeHostStatus::resolve_error: return "activation input resolution failed";
    case NativeHostStatus::invalid_rom_set: return "invalid runtime ROM set";
    case NativeHostStatus::catalog_error: return "catalog mapping error";
    case NativeHostStatus::memory_error: return "host memory error";
    case NativeHostStatus::stack_error: return "host stack error";
    case NativeHostStatus::hook_error: return "catalog hook error";
    case NativeHostStatus::unsupported_opcode: return "unsupported M6809 opcode";
    case NativeHostStatus::unsupported_indexed_mode:
        return "unsupported M6809 indexed mode";
    case NativeHostStatus::unsupported_register:
        return "unsupported M6809 transfer register";
    case NativeHostStatus::register_width_mismatch:
        return "M6809 register width mismatch";
    case NativeHostStatus::instruction_budget: return "instruction budget exhausted";
    case NativeHostStatus::boundary: return "typed host boundary";
    }
    return "unknown native host status";
}

const char *native_host_boundary_message(
    NativeHostBoundaryKind boundary) noexcept {
    switch (boundary) {
    case NativeHostBoundaryKind::none: return "none";
    case NativeHostBoundaryKind::invalid_argument: return "invalid argument";
    case NativeHostBoundaryKind::resolve: return "activation resolution";
    case NativeHostBoundaryKind::rom_image: return "runtime ROM image";
    case NativeHostBoundaryKind::catalog_range: return "catalog range";
    case NativeHostBoundaryKind::catalog_inline_list:
        return "catalog inline list";
    case NativeHostBoundaryKind::unknown_mmio_read: return "unknown MMIO read";
    case NativeHostBoundaryKind::unknown_mmio_write: return "unknown MMIO write";
    case NativeHostBoundaryKind::brain_port_read: return "unresolved Brain port read";
    case NativeHostBoundaryKind::brain_port_protocol: return "Brain port protocol";
    case NativeHostBoundaryKind::front_panel_fader_state:
        return "front-panel fader state";
    case NativeHostBoundaryKind::memory_device: return "memory device";
    case NativeHostBoundaryKind::stack: return "stack";
    case NativeHostBoundaryKind::hook: return "catalog hook";
    case NativeHostBoundaryKind::opcode: return "M6809 opcode";
    case NativeHostBoundaryKind::indexed_mode: return "M6809 indexed mode";
    case NativeHostBoundaryKind::transfer_register: return "M6809 transfer register";
    case NativeHostBoundaryKind::register_width: return "M6809 register width";
    case NativeHostBoundaryKind::instruction_budget: return "instruction budget";
    case NativeHostBoundaryKind::pel_load: return "PEL load ABI";
    case NativeHostBoundaryKind::pel_publish: return "PEL publish ABI";
    case NativeHostBoundaryKind::pel_load_selector:
        return "PEL load selector";
    case NativeHostBoundaryKind::pel_load_record: return "PEL load record";
    case NativeHostBoundaryKind::pel_publish_transport:
        return "PEL publish transport";
    case NativeHostBoundaryKind::brain_port_provider:
        return "Brain port readback provider";
    case NativeHostBoundaryKind::host_transport_provider:
        return "ordered host transport provider";
    }
    return "unknown native host boundary";
}

const char *native_snapshot_status_message(
    NativeSnapshotStatus status) noexcept {
    switch (status) {
    case NativeSnapshotStatus::ok: return "ok";
    case NativeSnapshotStatus::invalid_argument:
        return "invalid snapshot argument";
    case NativeSnapshotStatus::activation_not_ready:
        return "host activation has not returned";
    case NativeSnapshotStatus::pending_transport:
        return "host transport is incomplete";
    case NativeSnapshotStatus::pel_not_released:
        return "PEL reset/clock/FIRQ release state is incomplete";
    case NativeSnapshotStatus::invalid_event_order:
        return "host event order is invalid";
    case NativeSnapshotStatus::program_plan_mismatch:
        return "host PEL program plan does not match the algorithm";
    case NativeSnapshotStatus::pel_data_transport_mismatch:
        return "PEL data publication transport is inconsistent";
    case NativeSnapshotStatus::unknown_control_action:
        return "unknown PA0 control action";
    case NativeSnapshotStatus::unsupported_port_write:
        return "unsupported host-side PEL port write";
    case NativeSnapshotStatus::machine_not_loaded:
        return "realtime machine is not loaded";
    case NativeSnapshotStatus::machine_already_primed:
        return "realtime machine has already started";
    case NativeSnapshotStatus::machine_snapshot_already_applied:
        return "a host snapshot was already applied after this load";
    case NativeSnapshotStatus::machine_algorithm_mismatch:
        return "snapshot algorithm does not match the loaded machine";
    case NativeSnapshotStatus::delay_capacity:
        return "snapshot requires more resident delay pages";
    case NativeSnapshotStatus::sample_clock_configuration:
        return "sample clock phase/polarity is invalid or unavailable";
    case NativeSnapshotStatus::machine_apply_fault:
        return "snapshot application failed";
    case NativeSnapshotStatus::out_of_memory:
        return "snapshot allocation failed";
    }
    return "unknown native snapshot status";
}

}  // namespace h3000::activation
