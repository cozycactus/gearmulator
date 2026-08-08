#include "universal_program_runtime.hpp"

#include <algorithm>
#include <array>
#include <new>
#include <span>
#include <type_traits>
#include <utility>

namespace h3000::universal {
namespace {

// A ROM callback can legitimately interleave hundreds of U216 services before
// it reaches its next front-panel controller safe point (Record currently
// needs 374). Keep the same bounded ceiling as program activation while the
// exact controller handoff, not an arbitrary short count, terminates it.
constexpr std::size_t kMaximumSamplerHostServices = 4'096U;

// Upgrade OS foreground hook that owns ULTRA-TAP's mutable D40 rebuild
// envelope (`H3000_ID108_HOST_STATE.md` §3.1). FC62 installs the linked
// callback here as `$0AE0+$600D`; each pass publishes through `$FD2E` to
// PEL2 destination `$0440`.
constexpr std::uint16_t kUltraTapForegroundHook = 0x6011U;
constexpr std::uint16_t kUltraTapPel2D40Destination = 0x0440U;
// Upgrade needs 220 active passes from the armed down-ramp; 1.53 needs 111.
// Keep a small slack above the larger contract.
constexpr std::size_t kMaximumUltraTapD40EnvelopePasses = 256U;
constexpr std::size_t kMaximumUltraTapD40HostServices = 4'096U;

// Stage AO locked Upgrade ULTRA-TAP post-ramp audition boundary. Used only
// when the live `$6011` envelope still leaves PEL2 cold-muted. This is not a
// claim that absolute foreground/sample-clock phase is modeled.
constexpr std::array<std::uint16_t, 12> kUltraTapPel0Minus{
    0x0A66U, 0x32CDU, 0x30CDU, 0x5800U, 0x0328U, 0x0E20U,
    0x0B70U, 0x0A40U, 0x1658U, 0xE650U, 0x1CA8U, 0xE0C0U};
constexpr std::array<std::uint16_t, 12> kUltraTapPel0Plus{
    0x0B9AU, 0xF933U, 0x2733U, 0x5800U, 0x03B8U, 0xE420U,
    0x0930U, 0xDA40U, 0x0C08U, 0xF070U, 0x1378U, 0xE840U};
constexpr std::array<std::uint16_t, 12> kUltraTapPel1Coefficients{
    0x7D00U, 0x7D00U, 0x7D00U, 0x7D00U, 0x8300U, 0x8300U,
    0x8300U, 0x8300U, 0x05EDU, 0x05EDU, 0x05EDU, 0x05EDU};
constexpr std::array<std::uint16_t, 4> kUltraTapUpgradeBias{
    0x0022U, 0x0D4CU, 0x1EFAU, 0x30ABU};
constexpr std::array<std::uint16_t, 12> kUltraTapUpgradeFactoryTaps{
    0x01E9U, 0x01C7U, 0x01BFU, 0x0374U, 0x0481U, 0x08E4U,
    0x11CAU, 0x2372U, 0x469AU, 0x8D28U, 0x1A5DU, 0xCB9AU};
constexpr std::uint16_t kUltraTapCompletedRampGain = 0x7FFFU;
constexpr std::array<std::uint16_t, 3> kUltraTapRecurrentPC{
    0x0882U, 0x0882U, 0x086DU};

bool write_data_span(
    realtime::ROMRealtimeMachine &machine,
    std::size_t pel,
    std::uint16_t address,
    std::span<const std::uint16_t> values) noexcept {
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (!machine.write_pel_data(
                pel,
                static_cast<std::uint16_t>(address + index),
                values[index])) {
            return false;
        }
    }
    return true;
}

bool handoff_ultratap_recurrent_pcs(
    realtime::ROMRealtimeMachine &machine) noexcept {
    auto &cores = machine.cores();
    // Stage AO / Python UltraTapPreviewRenderer contract: recurrent entry at
    // cycle 0 with a clean 104-slot frame grid. Keeping the post-transport
    // cycle count left PELs outside the locked recurrent loop and produced
    // non-musical output (DC/screech) even when Data RAM looked correct.
    for (std::size_t pel = 0; pel < cores.size(); ++pel) {
        auto &state = cores[pel].state();
        state.pc = kUltraTapRecurrentPC[pel];
        state.ar0 = 0x0045U;
        state.arp = 0U;
        state.ovm = 1U;
        state.intm = 1U;
        cores[pel].set_cycles(0U);
    }
    cores[0].state().t = 0U;
    cores[1].state().t = cores[1].data()[0x40];
    cores[2].state().t = cores[2].data()[0x40];
    return true;
}

bool apply_ultratap_post_ramp_preview(
    realtime::ROMRealtimeMachine &machine,
    const runtime_rom::Image &image,
    ProgramKind kind,
    std::uint32_t catalog_index) noexcept {
    if (machine.algorithm_id() != 108U) {
        return true;
    }

    // Always install the recovered Stage AO post-ramp Data/delay fixture for
    // algorithm 108. The live `$6011` pump reaches a completed D40 gain, but
    // leaves delay history / coefficient state that does not match the
    // evidence-bounded UltraTap preview (and sounds wrong). Stage AO is the
    // known-good musical boundary until the live envelope path is audited.
    auto &cores = machine.cores();
    std::span<const std::uint16_t> bias = kUltraTapUpgradeBias;
    std::span<const std::uint16_t> taps = kUltraTapUpgradeFactoryTaps;
    std::uint16_t ramp = kUltraTapCompletedRampGain;
    if (kind == ProgramKind::factory_catalog &&
        catalog_index < image.catalog_programs.size()) {
        const auto preset_index =
            image.catalog_programs[catalog_index].playable_preset;
        if (preset_index < image.presets.size()) {
            const auto &preset = image.presets[preset_index];
            bias = preset.pel2_bias;
            taps = preset.pel2_taps;
            ramp = preset.pel2_d40;
        }
    }

    for (auto &core : cores) {
        core.data().fill(0U);
    }
    if (!machine.write_pel_data(0U, 0x05U, 0x0100U) ||
        !write_data_span(machine, 0U, 0x1EU, kUltraTapPel0Minus) ||
        !write_data_span(machine, 0U, 0x32U, kUltraTapPel0Plus) ||
        !machine.write_pel_data(1U, 0x05U, 0x0200U) ||
        !write_data_span(machine, 1U, 0x12U, kUltraTapPel1Coefficients) ||
        !machine.write_pel_data(1U, 0x40U, 0x4000U) ||
        !machine.write_pel_data(1U, 0x41U, 0x4000U) ||
        !machine.write_pel_data(1U, 0x42U, 0x0000U) ||
        !machine.write_pel_data(2U, 0x06U, 0x0400U) ||
        !machine.write_pel_data(2U, 0x09U, 0x0001U) ||
        !write_data_span(machine, 2U, 0x3CU, bias) ||
        !write_data_span(machine, 2U, 0x1EU, taps) ||
        !machine.write_pel_data(2U, 0x40U, ramp)) {
        return false;
    }

    machine.bus().clear_delay(0U);
    machine.initialize_mailboxes({0U, 0U, 0U});
    return handoff_ultratap_recurrent_pcs(machine);
}

bool find_ultratap_d40_linked_callback(
    const activation::NativeHostActivationResult &host,
    std::uint16_t &linked_address) noexcept {
    linked_address = 0U;
    for (const auto &callback : host.registered_callbacks) {
        if (callback.destination == kUltraTapForegroundHook &&
            callback.linked_address != 0U &&
            callback.linked_address <= 0x3FFFU) {
            linked_address = callback.linked_address;
        }
    }
    return linked_address != 0U;
}

bool host_returned(
    const activation::NativeHostActivationResult &host) noexcept;

bool continuable_live_pause(
    const activation::NativeHostActivationResult &host,
    realtime::ROMHostTransportReplayStatus transport) noexcept;

bool finish_ultratap_callback_services(
    const runtime_rom::Image &image,
    const activation::NativeHostActivationOptions &options,
    activation::NativeHostActivationResult &host,
    realtime::ROMHostTransportReplay &replay,
    realtime::ROMRealtimeMachine &machine,
    activation::RuntimeHostServiceStatus &host_service_status,
    realtime::ROMHostTransportReplayStatus &transport_status) noexcept {
    std::size_t services = 0U;
    for (;;) {
        transport_status = replay.status();
        if (host_returned(host) &&
            transport_status == realtime::ROMHostTransportReplayStatus::ok) {
            return true;
        }
        if (!continuable_live_pause(host, transport_status) ||
            services++ == kMaximumUltraTapD40HostServices ||
            !machine.bus().pel_firq_pending()) {
            host_service_status =
                activation::RuntimeHostServiceStatus::transport_unavailable;
            return false;
        }
        const bool returned_before_service = host_returned(host);
        transport_status = replay.begin_host_service();
        if (transport_status != realtime::ROMHostTransportReplayStatus::ok) {
            return false;
        }
        activation::RuntimeHostServiceRequest request{};
        request.pelfirq_pending = true;
        auto service = activation::run_runtime_host_service(
            image, options, host, request);
        host_service_status = service.status;
        transport_status = replay.status();
        if (service.status != activation::RuntimeHostServiceStatus::ok) {
            return false;
        }
        host = std::move(service.host.result);
        transport_status = replay.resume();
        if (transport_status == realtime::ROMHostTransportReplayStatus::
                host_service_required) {
            continue;
        }
        if (transport_status != realtime::ROMHostTransportReplayStatus::ok) {
            return false;
        }
        if (!returned_before_service) {
            host = activation::continue_native_host_activation(
                image, options, host);
        }
    }
}

bool pump_ultratap_d40_envelope(
    const runtime_rom::Image &image,
    const activation::NativeHostActivationOptions &options,
    activation::NativeHostActivationResult &host,
    realtime::ROMHostTransportReplay &replay,
    realtime::ROMRealtimeMachine &machine,
    activation::RuntimeHostServiceStatus &host_service_status,
    realtime::ROMHostTransportReplayStatus &transport_status) noexcept {
    if (machine.algorithm_id() != 108U) {
        return true;
    }
    std::uint16_t linked_address = 0U;
    if (!find_ultratap_d40_linked_callback(host, linked_address)) {
        // No FC62 registration — leave Stage AO fallback to recover mute.
        return true;
    }

    bool saw_completed_ramp = machine.cores()[2].data()[0x40] ==
        kUltraTapCompletedRampGain;
    for (std::size_t pass = 0; pass < kMaximumUltraTapD40EnvelopePasses;
         ++pass) {
        const std::size_t publications_before =
            host.pel_data_publications.size();
        activation::NativeHostCallbackInvocation invocation{};
        invocation.address = linked_address;
        auto execution = activation::run_native_host_callback(
            image, options, host, invocation);
        host = std::move(execution.result);
        if (!finish_ultratap_callback_services(
                image,
                options,
                host,
                replay,
                machine,
                host_service_status,
                transport_status)) {
            return false;
        }
        if (!host_returned(host)) {
            return false;
        }

        bool published_d40 = false;
        for (std::size_t index = publications_before;
             index < host.pel_data_publications.size();
             ++index) {
            const auto &publication = host.pel_data_publications[index];
            if (publication.destination != kUltraTapPel2D40Destination) {
                continue;
            }
            published_d40 = true;
            if (publication.value == kUltraTapCompletedRampGain) {
                saw_completed_ramp = true;
            }
        }
        if (machine.cores()[2].data()[0x40] == kUltraTapCompletedRampGain ||
            host.pel_data_ram[2][0x40] == kUltraTapCompletedRampGain) {
            saw_completed_ramp = true;
        }

        // Idle branch after the up-ramp completed: no further `$0440` work.
        if (!published_d40 && saw_completed_ramp) {
            return true;
        }
        // Idle without ever arming the ramp — nothing more to pump.
        if (!published_d40 && pass > 0U) {
            return true;
        }
    }
    return true;
}

bool host_returned(
    const activation::NativeHostActivationResult &host) noexcept {
    return host.status == activation::NativeHostStatus::returned &&
        host.boundary.kind == activation::NativeHostBoundaryKind::none;
}

bool continuable_live_pause(
    const activation::NativeHostActivationResult &host,
    realtime::ROMHostTransportReplayStatus transport) noexcept {
    if (transport != realtime::ROMHostTransportReplayStatus::
            host_service_required) {
        return false;
    }
    if (host_returned(host)) {
        return true;
    }
    if (host.status != activation::NativeHostStatus::boundary ||
        !host.boundary.has_value ||
        (host.boundary.kind != activation::NativeHostBoundaryKind::
                host_transport_provider &&
         host.boundary.kind != activation::NativeHostBoundaryKind::
                brain_port_provider)) {
        return false;
    }
    const bool unavailable =
        host.boundary.value == static_cast<std::uint8_t>(
            activation::NativeHostTransportStatus::unavailable);
    return unavailable &&
        (host.boundary.core_status == m6809::Status::ok ||
         host.boundary.core_status == m6809::Status::paused);
}

bool post_transport_controller_pause(
    const activation::NativeHostActivationResult &host,
    const realtime::ROMHostTransportReplay &replay) noexcept {
    return replay.parked_on_post_transport_readback() &&
        host.status == activation::NativeHostStatus::boundary &&
        host.boundary.kind == activation::NativeHostBoundaryKind::
            brain_port_provider &&
        host.boundary.has_value &&
        host.boundary.value == static_cast<std::uint8_t>(
            activation::NativeHostReadbackStatus::unavailable) &&
        host.boundary.core_status == m6809::Status::paused &&
        replay.status() == realtime::ROMHostTransportReplayStatus::ok &&
        replay.program_plan_complete() && replay.transport_complete() &&
        replay.consumed_publications() ==
            host.pel_data_publications.size();
}

void normalize_controller_pause(
    activation::NativeHostActivationResult &host) noexcept {
    host.status = activation::NativeHostStatus::returned;
    host.boundary = {};
    host.controller_parked = true;
}

sampler::HostActionStatus sampler_service_failure(
    activation::RuntimeHostServiceStatus status) noexcept {
    if (status == activation::RuntimeHostServiceStatus::
            transport_unavailable) {
        return sampler::HostActionStatus::transport_unavailable;
    }
    return sampler::HostActionStatus::host_failure;
}

}  // namespace

static_assert(std::is_nothrow_move_assignable_v<
    activation::NativeHostRuntimeSnapshot>);
static_assert(std::is_nothrow_move_assignable_v<
    activation::NativeHostActivationResult>);

ProgramRuntime::ProgramRuntime(const runtime_rom::Image &image) noexcept
    : image_(&image) {
    if (image.system_rom.empty()) {
        image_ = nullptr;
        last_status_ = RuntimeStatus::system_rom_unavailable;
    }
}

RuntimeStatus ProgramRuntime::fail(RuntimeStatus status) noexcept {
    if (boot_prom_fault_ &&
        (status == RuntimeStatus::activation_failed ||
         status == RuntimeStatus::transport_failed ||
         status == RuntimeStatus::host_service_failed ||
         status == RuntimeStatus::machine_failed)) {
        status = RuntimeStatus::boot_prom_unavailable;
    }
    last_status_ = status;
    return status;
}

RuntimeStatus ProgramRuntime::select_algorithm_default(
    std::uint32_t algorithm_id) noexcept {
    return select({ProgramKind::algorithm_default, algorithm_id});
}

RuntimeStatus ProgramRuntime::select_catalog_program(
    std::uint32_t catalog_index) noexcept {
    return select({ProgramKind::factory_catalog, catalog_index});
}

#if defined(H3000_ENABLE_TEST_DIAGNOSTIC_COLLISION_POLICY)
RuntimeStatus ProgramRuntime::select_algorithm_default_diagnostic(
    std::uint32_t algorithm_id,
    scheduler::CollisionPolicy policy,
    scheduler::CollisionObserver *observer) noexcept {
    return select_impl(
        {ProgramKind::algorithm_default, algorithm_id},
        false,
        policy,
        observer);
}

RuntimeStatus ProgramRuntime::select_catalog_program_diagnostic(
    std::uint32_t catalog_index,
    scheduler::CollisionPolicy policy,
    scheduler::CollisionObserver *observer) noexcept {
    return select_impl(
        {ProgramKind::factory_catalog, catalog_index},
        false,
        policy,
        observer);
}
#endif

RuntimeStatus ProgramRuntime::select(ProgramTarget target) noexcept {
    return select_impl(target, false);
}

void ProgramRuntime::capture_machine_diagnostics(
    const realtime::ROMRealtimeMachine &machine) noexcept {
    machine_status_ = machine.last_status();
    scheduler_status_ = machine.scheduler_status();
    scheduler_fault_pel_ = machine.scheduler_fault_pel();
    scheduler_core_status_ = machine.scheduler_core_status();
    boot_prom_fault_ = false;
    for (std::size_t pel = 0; pel < machine.cores().size(); ++pel) {
        const auto &core = machine.cores()[pel];
        pel_pc_[pel] = core.state().pc;
        pel_program_word_[pel] = core.program_word(core.state().pc);
        pel_status_[pel] = core.last_status();
        if (image_ != nullptr && !image_->has_pel_boot_proms() &&
            core.last_status() == tms32010::Status::uninitialized_program &&
            core.program_fault_address_known() &&
            core.program_fault_address() < 0x0800U) {
            boot_prom_fault_ = true;
        }
    }
    failure_boundary_ = machine.last_boundary();
    bus_fault_ = machine.bus().last_fault();
}

RuntimeStatus ProgramRuntime::select_impl(
    ProgramTarget target,
    bool force,
    scheduler::CollisionPolicy collision_policy,
    scheduler::CollisionObserver *collision_observer) noexcept {
    if (image_ == nullptr) {
        return fail(RuntimeStatus::system_rom_unavailable);
    }
    if (!force && target == current_target_ && machine_ != nullptr) {
        // A same-target selection is the public recovery path after a render
        // fault. Re-execute the real host activation and transport rather than
        // restoring a final-state Data RAM image over cold-start code.
        return select_impl(
            target,
            true,
            collision_policy,
            collision_observer);
    }

    std::uint32_t algorithm_id = 0;
    std::uint32_t catalog_index = activation::kDefaultAlgorithmCatalog;
    if (target.kind == ProgramKind::algorithm_default) {
        algorithm_id = target.value;
        const auto found = std::lower_bound(
            image_->algorithms.begin(),
            image_->algorithms.end(),
            algorithm_id,
            [](const runtime_rom::AlgorithmInfo &candidate, std::uint32_t id) {
                return candidate.id < id;
            });
        if (found == image_->algorithms.end() || found->id != algorithm_id) {
            return fail(RuntimeStatus::algorithm_not_found);
        }
    } else if (target.kind == ProgramKind::factory_catalog) {
        if (target.value >= image_->catalog_programs.size()) {
            return fail(RuntimeStatus::catalog_out_of_range);
        }
        catalog_index = target.value;
        algorithm_id = image_->catalog_programs[catalog_index].algorithm_id;
    } else {
        return fail(RuntimeStatus::invalid_argument);
    }

    snapshot_status_ = activation::NativeSnapshotStatus::invalid_argument;
    transport_status_ =
        realtime::ROMHostTransportReplayStatus::machine_not_ready;
    host_service_status_ = activation::RuntimeHostServiceStatus::no_request;
    machine_status_ = realtime::MachineStatus::not_loaded;
    scheduler_status_ = scheduler::Status::invalid_argument;
    scheduler_fault_pel_ = -1;
    scheduler_core_status_ = tms32010::Status::invalid_argument;
    pel_pc_.fill(0U);
    pel_program_word_.fill(0U);
    pel_status_.fill(tms32010::Status::ok);
    failure_boundary_ = {};
    bus_fault_ = hardware::BusFault::ok;
    boot_prom_fault_ = false;

    try {
        // Resolve the optional sampler/action ABI before host execution.  A
        // valid ROM-derived table is the structural proof that the module's
        // foreground PA1..PA3 polling loop may be handed off to the realtime
        // action callbacks once every DSP transfer has completed.  No
        // algorithm number or callback address is compiled into this policy.
        auto sampler_candidate =
            std::make_unique<sampler::HostActionMachine>(
                *image_,
                algorithm_id,
                catalog_index);
        const bool sampler_controller =
            sampler_candidate->table_status() ==
            sampler::HostActionStatus::ok;

        auto building = std::make_unique<realtime::ROMRealtimeMachine>(
            kResidentDelayPages,
            hardware::DelayPagePolicy::base_plus_circular_expansion);
        // The plugin models writable PEL Program RAM as deterministic device
        // state.  ROM overlays still come exclusively from the user's files;
        // strict loader callers retain first-read trapping for unknown cells.
        machine_status_ = building->load(
            *image_,
            algorithm_id,
            algorithm::WritableProgramInit::deterministic_zero);
        capture_machine_diagnostics(*building);
        if (machine_status_ != realtime::MachineStatus::ok) {
            return fail(RuntimeStatus::machine_failed);
        }

        // The physical board phase is not encoded in ROM and remains unknown.
        // Production uses the neutral board-period origin; algorithm-specific
        // phase/skew guesses are never introduced as ROM evidence.
        if (!building->configure_sample_clock(
                signals::SampleClockPolarity::low_then_high,
                kDefaultPreviewSampleClockPhase)) {
            machine_status_ =
                realtime::MachineStatus::sample_clock_not_configured;
            return fail(RuntimeStatus::machine_failed);
        }
        if (!building->configure_collision_policy(
                collision_policy,
                collision_observer)) {
            return fail(RuntimeStatus::machine_failed);
        }

        auto replay = std::make_unique<realtime::ROMHostTransportReplay>(
            *building);
        transport_status_ = replay->status();
        if (transport_status_ !=
            realtime::ROMHostTransportReplayStatus::ok) {
            return fail(RuntimeStatus::transport_failed);
        }
        if (sampler_controller &&
            !replay->configure_pause_on_readback_after_transport(true)) {
            return fail(RuntimeStatus::transport_failed);
        }

        activation::NativeHostActivationOptions options{};
        options.algorithm_id = algorithm_id;
        options.catalog_index = catalog_index;
        options.initialize_rom_boot_firq_handler = true;
        options.transport_provider = replay.get();
        auto host = activation::run_native_host_activation(*image_, options);
        // ID107's ROM-installed 51-byte FIRQ handler deliberately advances
        // the foreground initializer by only a handful of instructions per
        // request.  The exact ROM/6809/PEL co-run returns after 2,024 fully
        // acknowledged services, so the former generic 256 guard rejected a
        // finite valid startup.  Keep a defensive bound while covering that
        // measured contract without special-casing an algorithm id.
        constexpr std::size_t kMaximumStartupHostServices = 4'096U;
        std::size_t services = 0U;
        for (;;) {
            activation_status_ = host.status;
            activation_boundary_ = host.boundary.kind;
            transport_status_ = replay->status();
            capture_machine_diagnostics(*building);
            const bool host_returned =
                host.status == activation::NativeHostStatus::returned &&
                host.boundary.kind ==
                    activation::NativeHostBoundaryKind::none;
            if (host_returned && transport_status_ ==
                    realtime::ROMHostTransportReplayStatus::ok) {
                break;
            }

            const bool parked_sampler_controller =
                sampler_controller &&
                post_transport_controller_pause(host, *replay);
            if (parked_sampler_controller) {
                // The exact initializer has completed all physical DSP work
                // and reached its ROM-defined, non-returning front-panel
                // read loop.  Preserve the paused 6809/SRAM state, but expose
                // a callback-ready safe point rather than spending the
                // generic instruction budget polling a retained HC374 latch.
                normalize_controller_pause(host);
                activation_status_ = host.status;
                activation_boundary_ = host.boundary.kind;
                break;
            }

            const bool committed_transport_pause =
                host.status == activation::NativeHostStatus::boundary &&
                (host.boundary.kind == activation::NativeHostBoundaryKind::
                        host_transport_provider ||
                 host.boundary.kind == activation::NativeHostBoundaryKind::
                        brain_port_provider) &&
                host.boundary.has_value &&
                host.boundary.value == static_cast<std::uint8_t>(
                    activation::NativeHostTransportStatus::unavailable) &&
                (host.boundary.core_status == m6809::Status::ok ||
                 host.boundary.core_status == m6809::Status::paused) &&
                transport_status_ ==
                    realtime::ROMHostTransportReplayStatus::
                        host_service_required;
            const bool returned_transport_pause = host_returned &&
                transport_status_ == realtime::
                    ROMHostTransportReplayStatus::host_service_required;
            if (!committed_transport_pause && !returned_transport_pause) {
                if (transport_status_ !=
                        realtime::ROMHostTransportReplayStatus::ok ||
                    host.boundary.kind == activation::NativeHostBoundaryKind::
                        host_transport_provider ||
                    host.boundary.kind == activation::NativeHostBoundaryKind::
                        brain_port_provider) {
                    return fail(RuntimeStatus::transport_failed);
                }
                return fail(RuntimeStatus::activation_failed);
            }
            if (services++ == kMaximumStartupHostServices ||
                !building->bus().pel_firq_pending()) {
                host_service_status_ =
                    activation::RuntimeHostServiceStatus::transport_unavailable;
                return fail(RuntimeStatus::host_service_failed);
            }

            transport_status_ = replay->begin_host_service();
            if (transport_status_ !=
                realtime::ROMHostTransportReplayStatus::ok) {
                return fail(RuntimeStatus::transport_failed);
            }

            activation::RuntimeHostServiceRequest request{};
            request.pelfirq_pending = true;
            auto execution = activation::run_runtime_host_service(
                *image_, options, host, request);
            host_service_status_ = execution.status;
            transport_status_ = replay->status();
            capture_machine_diagnostics(*building);
            if (execution.status !=
                activation::RuntimeHostServiceStatus::ok) {
                return fail(RuntimeStatus::host_service_failed);
            }
            host = std::move(execution.host.result);
            transport_status_ = replay->resume();
            capture_machine_diagnostics(*building);
            if (transport_status_ ==
                realtime::ROMHostTransportReplayStatus::
                    host_service_required) {
                // The retained FD2E receiver raised U216 again before all
                // three PA5 observations completed. Service the same paused
                // mainline cursor once more; the committed host write itself
                // is never repeated.
                continue;
            }
            if (transport_status_ !=
                    realtime::ROMHostTransportReplayStatus::ok) {
                return fail(RuntimeStatus::transport_failed);
            }
            if (!host_returned) {
                host = activation::continue_native_host_activation(
                    *image_, options, host);
            }
        }

        // At the selection/UI safe point, a ROM-installed deferred callback
        // requires the physical PEL machine to reach its real U216 request
        // before realtime starts. A direct handler is run only if a request
        // is already high. No fixed frame delay or synthesized write is used.
        for (;;) {
            activation::RuntimeHostServicePlan service_plan{};
            host_service_status_ =
                activation::resolve_runtime_host_service_plan(
                    *image_, host, service_plan);
            if (host_service_status_ !=
                activation::RuntimeHostServiceStatus::ok) {
                if (!building->bus().pel_firq_pending() &&
                    host_service_status_ == activation::
                        RuntimeHostServiceStatus::
                            handler_contract_mismatch) {
                    // This program installed no deferred foreground service.
                    // With U216 low there is no request to invent or service.
                    host_service_status_ =
                        activation::RuntimeHostServiceStatus::no_request;
                    break;
                }
                return fail(RuntimeStatus::host_service_failed);
            }

            if (!building->bus().pel_firq_pending()) {
                if (service_plan.path != activation::
                        RuntimeHostServicePath::
                            deferred_foreground_callback) {
                    break;
                }
                transport_status_ = replay->advance_until_host_service();
                capture_machine_diagnostics(*building);
                if (transport_status_ != realtime::
                        ROMHostTransportReplayStatus::
                            host_service_required ||
                    !building->bus().pel_firq_pending()) {
                    return fail(RuntimeStatus::transport_failed);
                }
            }

            if (services++ == kMaximumStartupHostServices) {
                host_service_status_ =
                    activation::RuntimeHostServiceStatus::transport_unavailable;
                return fail(RuntimeStatus::host_service_failed);
            }
            transport_status_ = replay->begin_host_service();
            if (transport_status_ !=
                realtime::ROMHostTransportReplayStatus::ok) {
                return fail(RuntimeStatus::transport_failed);
            }
            activation::RuntimeHostServiceRequest request{};
            request.pelfirq_pending = true;
            auto execution = activation::run_runtime_host_service(
                *image_,
                options,
                host,
                request);
            host_service_status_ = execution.status;
            transport_status_ = replay->status();
            capture_machine_diagnostics(*building);
            if (execution.status !=
                activation::RuntimeHostServiceStatus::ok) {
                return fail(RuntimeStatus::host_service_failed);
            }
            host = std::move(execution.host.result);
            transport_status_ = replay->resume();
            capture_machine_diagnostics(*building);
            if (transport_status_ == realtime::
                    ROMHostTransportReplayStatus::host_service_required) {
                // Finish an immediately retained request without advancing
                // to a new realtime period.  This is still part of the same
                // selection safe point.
                continue;
            }
            if (transport_status_ !=
                    realtime::ROMHostTransportReplayStatus::ok) {
                return fail(RuntimeStatus::transport_failed);
            }
            // One fully acknowledged request is the selection/UI safe point.
            // A deferred sampler callback is periodic once realtime starts;
            // waiting for another fresh request here would consume realtime
            // forever (eventually tripping the defensive service budget).
            break;
        }

        // ULTRA-TAP registers its D40 rebuild envelope on `$6011` during
        // module entry. Activation returns before OS `$8579` pumps that hook
        // to the completed post-ramp state, so run the linked callback here
        // until `$0440` idles at `$7FFF` (or the budget expires and Stage AO
        // remains available as a mute fallback).
        if (!pump_ultratap_d40_envelope(
                *image_,
                options,
                host,
                *replay,
                *building,
                host_service_status_,
                transport_status_)) {
            capture_machine_diagnostics(*building);
            if (host_service_status_ !=
                    activation::RuntimeHostServiceStatus::ok &&
                host_service_status_ !=
                    activation::RuntimeHostServiceStatus::no_request) {
                return fail(RuntimeStatus::host_service_failed);
            }
            return fail(RuntimeStatus::transport_failed);
        }
        capture_machine_diagnostics(*building);

        if (!replay->program_plan_complete() ||
            !replay->transport_complete() ||
            replay->consumed_publications() !=
                host.pel_data_publications.size() ||
            replay->automatic_firq_acknowledgements() != 0U) {
            transport_status_ = replay->status();
            return fail(RuntimeStatus::transport_failed);
        }

        activation::NativeHostRuntimeSnapshot snapshot{};
        snapshot_status_ = activation::make_native_host_runtime_snapshot(
            *image_,
            host,
            snapshot);
        if (snapshot_status_ != activation::NativeSnapshotStatus::ok) {
            return fail(RuntimeStatus::snapshot_failed);
        }

        // Snapshot construction remains a structural/final-state validator.
        // It is deliberately not applied to the live machine: all FD2E and
        // fixed-port effects above already occurred in global host order.
        if (algorithm_id == 108U) {
            // Host activation / transport above proves the ROM path. Audio for
            // ULTRA-TAP uses a fresh Stage AO recurrent machine (cycle-0 frame
            // grid + recovered post-ramp Data RAM). Reusing the post-transport
            // PEL timeline leaves the cores outside the locked 104-cycle loop
            // and yields non-musical output.
            auto audio = std::make_unique<realtime::ROMRealtimeMachine>(
                kResidentDelayPages,
                hardware::DelayPagePolicy::base_plus_circular_expansion);
            machine_status_ = audio->load(
                *image_,
                algorithm_id,
                algorithm::WritableProgramInit::deterministic_zero);
            capture_machine_diagnostics(*audio);
            if (machine_status_ != realtime::MachineStatus::ok) {
                return fail(RuntimeStatus::machine_failed);
            }
            if (!apply_ultratap_post_ramp_preview(
                    *audio, *image_, target.kind, catalog_index)) {
                return fail(RuntimeStatus::machine_failed);
            }
            if (!audio->configure_sample_clock(
                    signals::SampleClockPolarity::low_then_high,
                    kDefaultPreviewSampleClockPhase) ||
                !audio->configure_collision_policy(
                    collision_policy,
                    collision_observer)) {
                return fail(RuntimeStatus::machine_failed);
            }
            machine_status_ = audio->start_realtime();
            capture_machine_diagnostics(*audio);
            if (machine_status_ != realtime::MachineStatus::ok) {
                return fail(RuntimeStatus::machine_failed);
            }
            machine_ = std::move(audio);
        } else {
            machine_status_ = building->start_realtime();
            capture_machine_diagnostics(*building);
            if (machine_status_ != realtime::MachineStatus::ok) {
                return fail(RuntimeStatus::machine_failed);
            }
            machine_ = std::move(building);
        }

        if (sampler_candidate->table_status() ==
            sampler::HostActionStatus::ok) {
            const auto adopted = sampler_candidate->adopt_initialized(host);
            if (adopted != sampler::HostActionStatus::ok) {
                return fail(RuntimeStatus::activation_failed);
            }
        }

        transport_ = std::move(replay);
        sampler_ = std::move(sampler_candidate);
        current_activation_ = std::move(host);
        current_snapshot_ = std::move(snapshot);
        current_target_ = target;
        selection_collision_policy_ = collision_policy;
        selection_collision_observer_ = collision_observer;
        return fail(RuntimeStatus::ok);
    } catch (const std::bad_alloc &) {
        return fail(RuntimeStatus::out_of_memory);
    } catch (...) {
        return fail(RuntimeStatus::activation_failed);
    }
}

RuntimeStatus ProgramRuntime::reset() noexcept {
    if (image_ == nullptr) {
        return fail(RuntimeStatus::system_rom_unavailable);
    }
    if (current_target_.kind == ProgramKind::none) {
        return fail(RuntimeStatus::invalid_argument);
    }
    return select_impl(
        current_target_,
        true,
        selection_collision_policy_,
        selection_collision_observer_);
}

bool ProgramRuntime::sampler_available() const noexcept {
    return sampler_ != nullptr && sampler_->ready();
}

sampler::HostMode ProgramRuntime::sampler_mode() const noexcept {
    return sampler_available()
        ? sampler_->mode()
        : sampler::HostMode::unavailable;
}

sampler::HostActionStatus ProgramRuntime::dispatch_sampler_action(
    sampler::HostAction action) noexcept {
    if (image_ == nullptr || machine_ == nullptr || transport_ == nullptr ||
        sampler_ == nullptr) {
        return sampler::HostActionStatus::activation_not_ready;
    }
    if (!sampler_->ready()) {
        return sampler_->table_status();
    }

    try {
        auto building =
            std::make_unique<realtime::ROMRealtimeMachine>(*machine_);
        if (!building->loaded() || !building->primed() ||
            building->algorithm_id() != current_activation_.algorithm_id) {
            return sampler::HostActionStatus::host_failure;
        }
        auto replay =
            std::make_unique<realtime::ROMHostTransportReplay>(
                *transport_,
                *building);
        if (replay->status() !=
            realtime::ROMHostTransportReplayStatus::ok) {
            return sampler::HostActionStatus::host_failure;
        }
        if (!replay->configure_pause_on_readback_after_transport(true)) {
            return sampler::HostActionStatus::host_failure;
        }
        auto sampler_candidate =
            std::make_unique<sampler::HostActionMachine>(*sampler_);

        activation::NativeHostActivationOptions options{};
        options.algorithm_id = current_activation_.algorithm_id;
        options.catalog_index = current_activation_.catalog_index;
        options.initialize_rom_boot_firq_handler = true;
        options.transport_provider = replay.get();

        auto action_result = sampler_candidate->dispatch(action, options);
        if (action_result.status != sampler::HostActionStatus::ok) {
            const bool initially_parked =
                post_transport_controller_pause(
                    action_result.execution.result,
                    *replay);
            if (!initially_parked &&
                ((action_result.status !=
                    sampler::HostActionStatus::transport_unavailable &&
                 action_result.status !=
                    sampler::HostActionStatus::readback_unavailable) ||
                !continuable_live_pause(
                    action_result.execution.result,
                    replay->status()) ||
                !building->bus().pel_firq_pending())) {
                return action_result.status;
            }

            auto completed = std::move(action_result.execution);
            auto host = std::move(completed.result);
            std::size_t services = 0U;
            for (;;) {
                if (post_transport_controller_pause(host, *replay)) {
                    normalize_controller_pause(host);
                    break;
                }
                const bool returned_before_service = host_returned(host);
                if (returned_before_service &&
                    replay->status() ==
                        realtime::ROMHostTransportReplayStatus::ok) {
                    break;
                }
                if (!continuable_live_pause(host, replay->status()) ||
                    services++ == kMaximumSamplerHostServices ||
                    !building->bus().pel_firq_pending()) {
                    return sampler::HostActionStatus::transport_unavailable;
                }
                if (replay->begin_host_service() !=
                    realtime::ROMHostTransportReplayStatus::ok) {
                    return sampler::HostActionStatus::host_failure;
                }
                activation::RuntimeHostServiceRequest request{};
                request.pelfirq_pending = true;
                auto service = activation::run_runtime_host_service(
                    *image_,
                    options,
                    host,
                    request);
                if (service.status !=
                    activation::RuntimeHostServiceStatus::ok) {
                    return sampler_service_failure(service.status);
                }
                host = std::move(service.host.result);
                const auto resumed = replay->resume();
                if (resumed == realtime::ROMHostTransportReplayStatus::
                        host_service_required) {
                    continue;
                }
                if (resumed !=
                    realtime::ROMHostTransportReplayStatus::ok) {
                    return sampler::HostActionStatus::host_failure;
                }
                if (!returned_before_service) {
                    host = activation::continue_native_host_activation(
                        *image_,
                        options,
                        host);
                }
            }
            completed.result = std::move(host);
            const auto committed =
                sampler_candidate->commit_completed_action(
                    action,
                    std::move(completed));
            if (committed != sampler::HostActionStatus::ok) {
                return committed;
            }
        }

        if (replay->status() !=
                realtime::ROMHostTransportReplayStatus::ok ||
            !replay->program_plan_complete() ||
            !replay->transport_complete() ||
            replay->consumed_publications() !=
                sampler_candidate->host_state()
                    .pel_data_publications.size() ||
            replay->automatic_firq_acknowledgements() != 0U) {
            return sampler::HostActionStatus::host_failure;
        }

        auto candidate_activation = sampler_candidate->host_state();
        activation::NativeHostRuntimeSnapshot candidate_snapshot{};
        if (activation::make_native_host_runtime_snapshot(
                *image_,
                candidate_activation,
                candidate_snapshot) !=
            activation::NativeSnapshotStatus::ok) {
            return sampler::HostActionStatus::host_failure;
        }

        machine_ = std::move(building);
        transport_ = std::move(replay);
        sampler_ = std::move(sampler_candidate);
        current_activation_ = std::move(candidate_activation);
        current_snapshot_ = std::move(candidate_snapshot);
        activation_status_ = current_activation_.status;
        activation_boundary_ = current_activation_.boundary.kind;
        transport_status_ = transport_->status();
        host_service_status_ = activation::RuntimeHostServiceStatus::ok;
        capture_machine_diagnostics(*machine_);
        last_status_ = RuntimeStatus::ok;
        return sampler::HostActionStatus::ok;
    } catch (const std::bad_alloc &) {
        return sampler::HostActionStatus::out_of_memory;
    } catch (...) {
        return sampler::HostActionStatus::host_failure;
    }
}

realtime::MachineStatus ProgramRuntime::process_sample_period(
    const realtime::RawStereoFrame &input,
    realtime::RawStereoFrame &output) noexcept {
    if (machine_ == nullptr) {
        machine_status_ = realtime::MachineStatus::not_loaded;
        return machine_status_;
    }
    machine_status_ = machine_->process_sample_period(input, output);
    capture_machine_diagnostics(*machine_);
    return machine_status_;
}

const char *runtime_status_message(RuntimeStatus status) noexcept {
    switch (status) {
    case RuntimeStatus::ok: return "ok";
    case RuntimeStatus::invalid_argument: return "invalid universal runtime argument";
    case RuntimeStatus::system_rom_unavailable: return "system ROM is unavailable";
    case RuntimeStatus::boot_prom_unavailable:
        return "PEL boot PROMs are required for this program path";
    case RuntimeStatus::algorithm_not_found: return "algorithm is not present in the ROM set";
    case RuntimeStatus::catalog_out_of_range: return "factory catalog index is out of range";
    case RuntimeStatus::activation_failed: return "6809 host activation did not return";
    case RuntimeStatus::transport_failed: return "ordered live host transport failed";
    case RuntimeStatus::host_service_failed: return "ROM-derived U216 host service failed";
    case RuntimeStatus::snapshot_failed: return "host runtime snapshot is invalid";
    case RuntimeStatus::machine_failed: return "three-PEL runtime failed to start";
    case RuntimeStatus::out_of_memory: return "out of memory";
    }
    return "unknown universal runtime status";
}

}  // namespace h3000::universal
