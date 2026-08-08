#ifndef H3000_ROM_REALTIME_MACHINE_HPP
#define H3000_ROM_REALTIME_MACHINE_HPP

#include "bus/h3000_physical_bus.hpp"
#include "signals/h3000_sample_signals.hpp"
#include "activation/native_host_activation.hpp"
#include "rom/rom_algorithm_loader.hpp"
#include "rom/runtime_rom.hpp"
#include "scheduler/three_pel_scheduler.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace h3000::realtime {

class ROMHostTransportReplay;

enum class MachineStatus : std::uint8_t {
    ok,
    invalid_argument,
    not_loaded,
    load_fault,
    scheduler_fault,
    boundary_budget_exhausted,
    sample_clock_not_configured,
};

struct RawStereoFrame {
    std::uint16_t left = 0;
    std::uint16_t right = 0;
};

// Allocation-free processing shell around the recovered three-PEL machine.
// Construction and load/prime are safe-point operations. process_frame()
// performs no allocation and advances until each DAC latch has received one
// new word; callers can then resample/hold those raw converter codes.
class ROMRealtimeMachine final : public hardware::ExternalIO {
public:
    explicit ROMRealtimeMachine(
        std::size_t resident_delay_pages = 256U,
        hardware::DelayPagePolicy delay_page_policy =
            hardware::DelayPagePolicy::strict_sparse);
    // Safe-point deep copy used for transactional host actions. All borrowed
    // bus/core/scheduler links are rebound to the new object; delay storage
    // and the complete live PEL timeline are copied, never shared.
    ROMRealtimeMachine(const ROMRealtimeMachine &source);
    ROMRealtimeMachine &operator=(const ROMRealtimeMachine &) = delete;

    MachineStatus load(
        const runtime_rom::Image &image,
        std::uint32_t algorithm_id,
        algorithm::WritableProgramInit writable_program_init =
            algorithm::WritableProgramInit::trap_uninitialized) noexcept;

    activation::NativeSnapshotStatus apply_host_snapshot(
        const activation::NativeHostRuntimeSnapshot &snapshot) noexcept;

    // Explicit fixture/measurement input. The absolute host-release-to-BIO
    // phase is not present in the ROM snapshot and must never be inferred from
    // a zero-initialized field. Call after load() and before
    // prime()/start_realtime(); each load resets it to unknown.
    bool configure_sample_clock(
        signals::SampleClockPolarity polarity,
        std::uint16_t phase_cycles,
        signals::SampleSignals::PelBIOSampleOffsets bio_sample_offsets = {},
        signals::SampleSignals::PelCLK5PhaseOffsets clk5_phase_offsets = {})
        noexcept;

    // Explicit safe-point bus arbitration policy. Strict remains the default;
    // the realtime app selects the recovered-device coexecution model after
    // load() and before host replay/prime/start_realtime().
    bool configure_collision_policy(
        scheduler::CollisionPolicy policy,
        scheduler::CollisionObserver *observer = nullptr) noexcept;

    // Compatibility spelling retained for diagnostic callers. It has exactly
    // the same safe-point contract as configure_collision_policy().
    bool configure_diagnostic_collision_policy(
        scheduler::CollisionPolicy policy,
        scheduler::CollisionObserver *observer = nullptr) noexcept;

    // Host activation can apply exact FD2E publications between load() and
    // prime(). The loader's byte-decoded boot residue remains in every other
    // cell. Runtime mailbox/status state can likewise be installed explicitly.
    bool write_pel_data(
        std::size_t pel,
        std::uint16_t address,
        std::uint16_t value) noexcept;
    void initialize_mailboxes(
        const std::array<std::uint16_t, 3> &values) noexcept;
    void initialize_flags(
        std::uint8_t known_mask,
        std::uint8_t value_mask) noexcept;
    void initialize_pel_firq(bool pending) noexcept;
    void publish_host_transport(
        std::uint16_t address,
        std::uint16_t data) noexcept;

    MachineStatus prime(std::uint64_t max_boundaries = 2'000'000U) noexcept;
    // Enter the fixed-time renderer without waiting for a DAC publication.
    // This is required for sampler programs, whose normal idle state has no
    // output write until a host trigger arrives.
    MachineStatus start_realtime() noexcept;

    // Advance one host audio period in physical time. Unlike process_frame(),
    // this does not wait for a DAC event: converter latches are sample-and-held
    // while the three PELs advance exactly one nominal 44.1-kHz period. This
    // preserves the variable FSYN rate used by the pitch algorithms.
    MachineStatus process_sample_period(
        const RawStereoFrame &input,
        RawStereoFrame &output,
        std::uint64_t sample_cycles = signals::kPelCyclesPerSample,
        std::uint64_t max_boundaries = 4'096U) noexcept;

    // Diagnostic event-domain path. It advances until both DAC latches have
    // changed and is intentionally not the host-rate audio renderer.
    MachineStatus process_frame(
        const RawStereoFrame &input,
        RawStereoFrame &output,
        std::uint64_t max_boundaries = 16'384U) noexcept;

    [[nodiscard]] bool loaded() const noexcept { return loaded_; }
    [[nodiscard]] bool primed() const noexcept { return primed_; }
    [[nodiscard]] std::uint32_t algorithm_id() const noexcept {
        return algorithm_id_;
    }
    [[nodiscard]] MachineStatus last_status() const noexcept {
        return last_status_;
    }
    [[nodiscard]] scheduler::Status scheduler_status() const noexcept {
        return scheduler_status_;
    }
    [[nodiscard]] int scheduler_fault_pel() const noexcept {
        return scheduler_.has_value() ? scheduler_->fault_pel() : -1;
    }
    [[nodiscard]] tms32010::Status scheduler_core_status() const noexcept {
        return scheduler_.has_value()
            ? scheduler_->core_status()
            : tms32010::Status::invalid_argument;
    }
    [[nodiscard]] const scheduler::BoundaryResult &last_boundary() const noexcept {
        static const scheduler::BoundaryResult empty{};
        return scheduler_.has_value() ? scheduler_->last_boundary() : empty;
    }
    [[nodiscard]] std::uint64_t rendered_frames() const noexcept {
        return rendered_frames_;
    }
    [[nodiscard]] std::uint64_t boundaries() const noexcept {
        return boundaries_;
    }
    [[nodiscard]] bool sample_clock_configured() const noexcept {
        return sample_clock_configured_;
    }
    [[nodiscard]] bool host_transport_replayed() const noexcept {
        return host_transport_replayed_;
    }
    [[nodiscard]] std::size_t replayed_host_publications() const noexcept {
        return replayed_host_publications_;
    }
    [[nodiscard]] std::size_t pending_host_publications() const noexcept {
        return pending_host_publications_.size() -
            replayed_host_publications_;
    }
    [[nodiscard]] std::size_t legacy_firq_acknowledgements() const noexcept {
        return legacy_firq_acknowledgements_;
    }
    [[nodiscard]] hardware::PhysicalBus &bus() noexcept { return bus_; }
    [[nodiscard]] const hardware::PhysicalBus &bus() const noexcept {
        return bus_;
    }
    [[nodiscard]] std::array<tms32010::Core, 3> &cores() noexcept {
        return loader_.cores();
    }
    [[nodiscard]] const std::array<tms32010::Core, 3> &cores() const noexcept {
        return loader_.cores();
    }

private:
    friend class ROMHostTransportReplay;
    hardware::PhysicalBus bus_;
    hardware::FrequencySynthStatusLatches fsyn_status_{};
    algorithm::ROMAlgorithmLoader loader_{};
    signals::SampleSignals sample_signals_{
        signals::SampleClockPolarity::low_then_high,
        0U};
    std::optional<scheduler::ThreePELScheduler> scheduler_{};
    const runtime_rom::Image *loaded_image_ = nullptr;
    RawStereoFrame input_{};
    RawStereoFrame output_{};
    std::uint32_t algorithm_id_ = 0;
    std::uint64_t rendered_frames_ = 0;
    std::uint64_t boundaries_ = 0;
    std::uint64_t sample_deadline_cycle_ = 0;
    bool sample_timeline_known_ = false;
    bool loaded_ = false;
    bool primed_ = false;
    bool host_snapshot_applied_ = false;
    bool host_transport_replayed_ = false;
    bool sample_clock_configured_ = false;
    std::size_t replayed_host_publications_ = 0;
    std::size_t legacy_firq_acknowledgements_ = 0;
    std::vector<activation::NativePelDataPublication>
        pending_host_publications_{};
    MachineStatus last_status_ = MachineStatus::not_loaded;
    scheduler::Status scheduler_status_ = scheduler::Status::invalid_argument;

    MachineStatus run_to_next_stereo_dac(
        std::uint64_t max_boundaries) noexcept;
    MachineStatus replay_host_transport(
        std::uint64_t max_boundaries) noexcept;
    MachineStatus fail(MachineStatus status) noexcept;

    bool read_status(
        std::uint64_t cycle,
        int pel,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept override;
    bool read_adc(
        std::uint64_t cycle,
        int pel,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept override;
    bool write_fsyn(const hardware::ControlWrite &event) noexcept override;
    void write_dac(const hardware::DACWrite &event) noexcept override;
};

const char *machine_status_message(MachineStatus status) noexcept;

}  // namespace h3000::realtime

#endif  // H3000_ROM_REALTIME_MACHINE_HPP
