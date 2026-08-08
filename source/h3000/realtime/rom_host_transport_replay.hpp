#ifndef H3000_ROM_HOST_TRANSPORT_REPLAY_HPP
#define H3000_ROM_HOST_TRANSPORT_REPLAY_HPP

#include "activation/native_host_activation.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace h3000::scheduler {
struct BoundaryResult;
}

namespace h3000::realtime {

class ROMRealtimeMachine;

enum class ROMHostTransportReplayStatus : std::uint8_t {
    ok,
    invalid_argument,
    invalid_event_order,
    program_plan_mismatch,
    transport_mismatch,
    machine_not_ready,
    host_service_required,
    boundary_budget_exhausted,
    machine_fault,
    unsupported_readback,
    unknown_mailbox,
};

// Read-only selection-safe-point diagnostics for the exact FD2E receiver.
// This intentionally exposes protocol progress rather than implementation
// storage, so a failed live activation can identify the tuple and PEL masks
// present at the first physical boundary without mutating or replaying it.
struct ROMHostTransportProgress {
    bool pending_fd2e = false;
    bool active_publication = false;
    bool host_service_active = false;
    bool host_service_acknowledged = false;
    std::uint64_t sequence = 0;
    std::uint16_t destination = 0;
    std::uint16_t value = 0;
    std::uint8_t target_mask = 0;
    std::uint8_t data_cell = 0;
    std::uint8_t address_read_mask = 0;
    std::uint8_t data_read_mask = 0;
    bool pel_release_observed = false;
    bool host_timing_armed = false;
    std::uint64_t last_host_e_cycle = 0;
    std::uint64_t pel_timing_target_cycle = 0;
    bool post_transport_readback_pause_armed = false;
    bool parked_on_post_transport_readback = false;
};

// Program-selection safe-point bridge between the exact 6809 host trace and
// the live three-PEL machine.  It never copies final PEL Data RAM.  A final
// FD2E publication is accepted only after every selected PEL receiver has
// sampled the shared Host Address latch through PA5 and then sampled Host Data
// through PA6 into the addressed local Data RAM cell. A non-selected PEL that
// is performing algorithm work is not an acknowledgement source.
class ROMHostTransportReplay final
    : public activation::NativeHostTransportProvider {
public:
    explicit ROMHostTransportReplay(
        ROMRealtimeMachine &machine,
        std::uint64_t max_boundaries = 4'000'000U) noexcept;
    // Pair an exact provider-state copy with a deep-copied machine. Counters,
    // in-flight FD2E state, and host-service state are preserved; only the
    // borrowed machine owner changes.
    ROMHostTransportReplay(
        const ROMHostTransportReplay &source,
        ROMRealtimeMachine &machine) noexcept;
    ROMHostTransportReplay &operator=(
        const ROMHostTransportReplay &) = delete;

    activation::NativeHostTransportStatus on_program_load(
        const activation::NativePelProgramTransfer &event) noexcept override;
    activation::NativeHostTransportStatus on_host_cycle(
        const activation::NativeHostCycleEvent &event) noexcept override;
    activation::NativeHostTransportStatus on_bus_publication(
        const activation::NativeBusPublication &event) noexcept override;
    activation::NativeHostTransportStatus on_fixed_port_write(
        const activation::NativeFixedPortWrite &event) noexcept override;
    activation::NativeHostTransportStatus on_control_latch_write(
        const activation::NativeControlLatchWrite &event) noexcept override;
    activation::NativeHostTransportStatus on_pelfirq_acknowledgement(
        const activation::NativePelFIRQAcknowledgement &event) noexcept override;
    activation::NativeHostReadbackStatus read_fixed_port(
        const activation::NativeHostPortReadRequest &request,
        std::uint16_t &value) noexcept override;

    // Opt-in controller handoff for ROM modules whose foreground action table
    // has already been structurally resolved by the caller. Once all admitted
    // transport tuples are physically consumed and the PELs are released, the
    // next real PA1..PA3 read returns one transactional `unavailable` pause.
    // The read is not consumed, no mailbox value is invented, provider status
    // remains `ok`, and the arm clears automatically so later callbacks can
    // perform normal retained-latch reads.
    bool configure_pause_on_readback_after_transport(bool enabled) noexcept;
    [[nodiscard]] bool parked_on_post_transport_readback() const noexcept {
        return parked_on_post_transport_readback_;
    }

    // Resume an FD2E receiver that stopped on a real U216 request after the
    // caller has run the ROM-derived host service and its acknowledgement
    // callback.  No U216 acknowledgement is synthesized here.
    ROMHostTransportReplayStatus resume() noexcept;

    // Open the exact ROM host-service interval while a physical U216 request
    // is high. If an FD2E tuple is already in flight, drain that tuple first:
    // the one physical Host Address/Data latch pair cannot retain an outer
    // tuple while callback publications overwrite it. The callback can then
    // publish its own tuples and perform the real acknowledgement.
    ROMHostTransportReplayStatus begin_host_service() noexcept;

    // Selection/UI safe point: with no FD2E tuple in flight, advance the real
    // PEL scheduler until U216 is asserted. Used only when the ROM-derived
    // service plan says a deferred foreground callback is armed.
    ROMHostTransportReplayStatus advance_until_host_service() noexcept;

    [[nodiscard]] ROMHostTransportReplayStatus status() const noexcept {
        return status_;
    }
    [[nodiscard]] std::uint64_t last_event_sequence() const noexcept {
        return last_event_sequence_;
    }
    [[nodiscard]] std::size_t consumed_publications() const noexcept {
        return consumed_publications_;
    }
    [[nodiscard]] std::size_t automatic_firq_acknowledgements() const noexcept {
        return 0U;
    }
    [[nodiscard]] bool program_plan_complete() const noexcept;
    [[nodiscard]] bool transport_complete() const noexcept {
        return status_ == ROMHostTransportReplayStatus::ok &&
            !pending_fd2e_.active && !active_publication_.active &&
            !host_service_active_ &&
            admitted_publications_ == consumed_publications_;
    }
    [[nodiscard]] ROMHostTransportProgress progress() const noexcept {
        return {
            pending_fd2e_.active,
            active_publication_.active,
            host_service_active_,
            host_service_acknowledged_,
            active_publication_.active
                ? active_publication_.sequence
                : pending_fd2e_.sequence,
            active_publication_.destination,
            active_publication_.value,
            active_publication_.target_mask,
            active_publication_.data_cell,
            active_publication_.address_read_mask,
            active_publication_.data_read_mask,
            pel_release_observed_,
            host_timing_armed_,
            last_host_e_cycle_,
            pel_timing_target_cycle_,
            pause_on_readback_after_transport_,
            parked_on_post_transport_readback_,
        };
    }

private:
    struct PendingFD2E {
        bool active = false;
        std::uint64_t sequence = 0;
        std::uint16_t cached_value = 0;
    };

    struct ActivePublication {
        bool active = false;
        std::uint64_t sequence = 0;
        std::uint16_t destination = 0;
        std::uint16_t value = 0;
        std::uint8_t target_mask = 0;
        std::uint8_t data_cell = 0;
        std::uint8_t address_read_mask = 0;
        std::uint8_t data_read_mask = 0;
    };

    struct BusPublication {
        activation::NativeBusPublicationRole role =
            activation::NativeBusPublicationRole::unclassified;
        std::uint64_t fd2e_sequence = 0;
        std::uint16_t address = 0;
        std::uint16_t value = 0;
        bool has_fd2e_sequence = false;
    };

    ROMRealtimeMachine *machine_ = nullptr;
    std::uint64_t max_boundaries_ = 0;
    std::uint64_t last_event_sequence_ = 0;
    bool has_event_sequence_ = false;
    std::array<std::uint32_t, 6> overlay_counts_{};
    std::size_t program_loads_ = 0;
    std::size_t physical_program_loads_ = 0;
    std::size_t bus_publications_ = 0;
    std::size_t fixed_port_writes_ = 0;
    std::size_t control_latch_writes_ = 0;
    std::size_t pelfirq_acknowledgements_ = 0;
    std::size_t fixed_port_reads_ = 0;
    std::size_t admitted_publications_ = 0;
    std::size_t consumed_publications_ = 0;
    std::uint8_t control_known_mask_ = 0;
    std::uint8_t control_value_mask_ = 0;
    PendingFD2E pending_fd2e_{};
    ActivePublication active_publication_{};
    bool host_service_active_ = false;
    bool host_service_acknowledged_ = false;
    bool pel_release_observed_ = false;
    bool host_timing_armed_ = false;
    bool timing_pause_pending_ = false;
    bool pause_on_readback_after_transport_ = false;
    bool parked_on_post_transport_readback_ = false;
    std::uint64_t last_host_e_cycle_ = 0;
    std::uint64_t pel_timing_target_cycle_ = 0;
    ROMHostTransportReplayStatus status_ =
        ROMHostTransportReplayStatus::machine_not_ready;

    bool accept_event(std::uint64_t event_sequence) noexcept;
    activation::NativeHostTransportStatus transport_result() const noexcept;
    ROMHostTransportReplayStatus apply_bus_publication(
        const BusPublication &event) noexcept;
    ROMHostTransportReplayStatus consume_active_publication(
        bool host_latch_wait = false) noexcept;
    ROMHostTransportReplayStatus observe_active_publication(
        const scheduler::BoundaryResult &boundary) noexcept;
    ROMHostTransportReplayStatus advance_host_timing(
        std::uint64_t absolute_host_e) noexcept;
    ROMHostTransportReplayStatus fail(
        ROMHostTransportReplayStatus status) noexcept;
};

const char *rom_host_transport_replay_status_message(
    ROMHostTransportReplayStatus status) noexcept;

}  // namespace h3000::realtime

#endif  // H3000_ROM_HOST_TRANSPORT_REPLAY_HPP
