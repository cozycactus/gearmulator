#ifndef H3000_UNIVERSAL_PROGRAM_RUNTIME_HPP
#define H3000_UNIVERSAL_PROGRAM_RUNTIME_HPP

#include "activation/native_host_activation.hpp"
#include "realtime/rom_host_transport_replay.hpp"
#include "realtime/rom_realtime_machine.hpp"
#include "activation/runtime_host_service.hpp"
#include "rom/runtime_rom.hpp"
#include "activation/sampler_host_actions.hpp"

#include <array>
#include <cstdint>
#include <memory>

namespace h3000::universal {

enum class ProgramKind : std::uint8_t {
    none,
    algorithm_default,
    factory_catalog,
};

struct ProgramTarget {
    ProgramKind kind = ProgramKind::none;
    std::uint32_t value = 0;

    friend constexpr bool operator==(
        const ProgramTarget &,
        const ProgramTarget &) noexcept = default;
};

enum class RuntimeStatus : std::uint8_t {
    ok,
    invalid_argument,
    system_rom_unavailable,
    boot_prom_unavailable,
    algorithm_not_found,
    catalog_out_of_range,
    activation_failed,
    transport_failed,
    host_service_failed,
    snapshot_failed,
    machine_failed,
    out_of_memory,
};

// Safe-point owner for the complete ROM1-ROM5 execution path. A program change
// is built in a fresh machine and published only after host activation,
// snapshot validation, sample-clock policy, and PEL startup have all succeeded.
// The render-facing process_sample_period() call is allocation-free.
class ProgramRuntime final {
public:
    explicit ProgramRuntime(const runtime_rom::Image &image) noexcept;

    RuntimeStatus select_algorithm_default(std::uint32_t algorithm_id) noexcept;
    RuntimeStatus select_catalog_program(std::uint32_t catalog_index) noexcept;
    RuntimeStatus reset() noexcept;
#if defined(H3000_ENABLE_TEST_DIAGNOSTIC_COLLISION_POLICY)
    // Test-only override for comparing the explicit arbitration policies.
    // Normal/public selection uses the recovered independent-device model.
    RuntimeStatus select_algorithm_default_diagnostic(
        std::uint32_t algorithm_id,
        scheduler::CollisionPolicy policy,
        scheduler::CollisionObserver *observer = nullptr) noexcept;
    RuntimeStatus select_catalog_program_diagnostic(
        std::uint32_t catalog_index,
        scheduler::CollisionPolicy policy,
        scheduler::CollisionObserver *observer = nullptr) noexcept;
#endif

    [[nodiscard]] bool sampler_available() const noexcept;
    [[nodiscard]] sampler::HostMode sampler_mode() const noexcept;
    sampler::HostActionStatus dispatch_sampler_action(
        sampler::HostAction action) noexcept;

    realtime::MachineStatus process_sample_period(
        const realtime::RawStereoFrame &input,
        realtime::RawStereoFrame &output) noexcept;

    [[nodiscard]] bool ready() const noexcept { return machine_ != nullptr; }
    [[nodiscard]] ProgramTarget current_target() const noexcept {
        return current_target_;
    }
    [[nodiscard]] RuntimeStatus last_status() const noexcept {
        return last_status_;
    }
    [[nodiscard]] activation::NativeHostStatus activation_status() const noexcept {
        return activation_status_;
    }
    [[nodiscard]] activation::NativeHostBoundaryKind activation_boundary() const noexcept {
        return activation_boundary_;
    }
    [[nodiscard]] activation::NativeSnapshotStatus snapshot_status() const noexcept {
        return snapshot_status_;
    }
    [[nodiscard]] realtime::ROMHostTransportReplayStatus
    transport_status() const noexcept {
        return transport_status_;
    }
    [[nodiscard]] activation::RuntimeHostServiceStatus
    host_service_status() const noexcept {
        return host_service_status_;
    }
    [[nodiscard]] realtime::MachineStatus machine_status() const noexcept {
        return machine_status_;
    }
    [[nodiscard]] scheduler::Status scheduler_status() const noexcept {
        return scheduler_status_;
    }
    [[nodiscard]] int scheduler_fault_pel() const noexcept {
        return scheduler_fault_pel_;
    }
    [[nodiscard]] tms32010::Status scheduler_core_status() const noexcept {
        return scheduler_core_status_;
    }
    [[nodiscard]] const std::array<std::uint16_t, 3> &pel_pc() const noexcept {
        return pel_pc_;
    }
    [[nodiscard]] const std::array<std::uint16_t, 3> &pel_program_word()
        const noexcept {
        return pel_program_word_;
    }
    [[nodiscard]] const std::array<tms32010::Status, 3> &pel_status()
        const noexcept {
        return pel_status_;
    }
    [[nodiscard]] const scheduler::BoundaryResult &failure_boundary() const noexcept {
        return failure_boundary_;
    }
    [[nodiscard]] hardware::BusFault bus_fault() const noexcept {
        return bus_fault_;
    }
    [[nodiscard]] realtime::ROMRealtimeMachine *machine() noexcept {
        return machine_.get();
    }
    [[nodiscard]] const realtime::ROMRealtimeMachine *machine() const noexcept {
        return machine_.get();
    }
    [[nodiscard]] const activation::NativeHostActivationResult *
    activation_state() const noexcept {
        return current_target_.kind == ProgramKind::none
            ? nullptr
            : &current_activation_;
    }
    [[nodiscard]] realtime::ROMHostTransportReplay *
    transport_provider() noexcept {
        return transport_.get();
    }

private:
    static constexpr std::uint16_t kDefaultPreviewSampleClockPhase = 0U;
    // Service docs mention up to 16M expansion words, but ULTRA-TAP only ever
    // seeks with a 16-bit PA7 address in the current page. A multi-page
    // circular window still advances the page register when a tap read hits
    // $FFFF, which orphans the active 64K buffer (catalog 596 HUMP-VERB
    // lands D14 on $01D7 and wraps at frame 472, before onset). Until the
    // expansion-card wiring is recovered, production keeps one onboard page
    // plus one 64K expansion page so page-register carry aliases in place.
    static constexpr std::size_t kResidentDelayPages = 2U;
    static constexpr scheduler::CollisionPolicy kProductionCollisionPolicy =
        scheduler::CollisionPolicy::coexecute_pel_order;

    const runtime_rom::Image *image_ = nullptr;
    std::unique_ptr<realtime::ROMRealtimeMachine> machine_;
    std::unique_ptr<realtime::ROMHostTransportReplay> transport_;
    std::unique_ptr<sampler::HostActionMachine> sampler_;
    activation::NativeHostActivationResult current_activation_{};
    activation::NativeHostRuntimeSnapshot current_snapshot_{};
    ProgramTarget current_target_{};
    RuntimeStatus last_status_ = RuntimeStatus::system_rom_unavailable;
    activation::NativeHostStatus activation_status_ =
        activation::NativeHostStatus::invalid_argument;
    activation::NativeHostBoundaryKind activation_boundary_ =
        activation::NativeHostBoundaryKind::none;
    activation::NativeSnapshotStatus snapshot_status_ =
        activation::NativeSnapshotStatus::invalid_argument;
    realtime::ROMHostTransportReplayStatus transport_status_ =
        realtime::ROMHostTransportReplayStatus::machine_not_ready;
    activation::RuntimeHostServiceStatus host_service_status_ =
        activation::RuntimeHostServiceStatus::no_request;
    realtime::MachineStatus machine_status_ = realtime::MachineStatus::not_loaded;
    scheduler::Status scheduler_status_ = scheduler::Status::invalid_argument;
    int scheduler_fault_pel_ = -1;
    tms32010::Status scheduler_core_status_ =
        tms32010::Status::invalid_argument;
    std::array<std::uint16_t, 3> pel_pc_{};
    std::array<std::uint16_t, 3> pel_program_word_{};
    std::array<tms32010::Status, 3> pel_status_{};
    scheduler::BoundaryResult failure_boundary_{};
    hardware::BusFault bus_fault_ = hardware::BusFault::ok;
    bool boot_prom_fault_ = false;
    scheduler::CollisionPolicy selection_collision_policy_ =
        kProductionCollisionPolicy;
    scheduler::CollisionObserver *selection_collision_observer_ = nullptr;

    RuntimeStatus select(ProgramTarget target) noexcept;
    RuntimeStatus select_impl(
        ProgramTarget target,
        bool force,
        scheduler::CollisionPolicy collision_policy =
            kProductionCollisionPolicy,
        scheduler::CollisionObserver *collision_observer = nullptr) noexcept;
    void capture_machine_diagnostics(
        const realtime::ROMRealtimeMachine &machine) noexcept;
    RuntimeStatus fail(RuntimeStatus status) noexcept;
};

const char *runtime_status_message(RuntimeStatus status) noexcept;

}  // namespace h3000::universal

#endif  // H3000_UNIVERSAL_PROGRAM_RUNTIME_HPP
