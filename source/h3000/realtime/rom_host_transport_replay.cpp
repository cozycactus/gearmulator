#include "rom_host_transport_replay.hpp"

#include "realtime/rom_realtime_machine.hpp"

#include <algorithm>
#include <limits>

namespace h3000::realtime {
namespace {

constexpr std::uint8_t kPelSelectorMask = 0x07U;
constexpr std::uint64_t kPelCyclesPerHostECycle = 4U;
// U60 decodes the Q3 control write while 6809 E is high. U62 changes Q3 on
// E's rising midpoint, whereas MemoryAccessTiming timestamps the falling-E
// bus commit. BRAINCLK is also the TMS machine clock, leaving exactly two PEL
// clocks between physical release and that end-of-E timestamp.
constexpr std::uint64_t kPelReleaseSubphaseCycles = 2U;

}  // namespace

ROMHostTransportReplay::ROMHostTransportReplay(
    ROMRealtimeMachine &machine,
    std::uint64_t max_boundaries) noexcept
    : machine_(&machine), max_boundaries_(max_boundaries) {
    if (max_boundaries == 0U) {
        status_ = ROMHostTransportReplayStatus::invalid_argument;
    } else if (!machine.loaded_ || machine.primed_ ||
               !machine.sample_clock_configured_ ||
               machine.loaded_image_ == nullptr ||
               !machine.scheduler_.has_value() ||
               machine.loader_.algorithm() == nullptr) {
        status_ = ROMHostTransportReplayStatus::machine_not_ready;
    } else {
        status_ = ROMHostTransportReplayStatus::ok;
    }
}

ROMHostTransportReplay::ROMHostTransportReplay(
    const ROMHostTransportReplay &source,
    ROMRealtimeMachine &machine) noexcept
    : machine_(&machine),
      max_boundaries_(source.max_boundaries_),
      last_event_sequence_(source.last_event_sequence_),
      has_event_sequence_(source.has_event_sequence_),
      overlay_counts_(source.overlay_counts_),
      program_loads_(source.program_loads_),
      physical_program_loads_(source.physical_program_loads_),
      bus_publications_(source.bus_publications_),
      fixed_port_writes_(source.fixed_port_writes_),
      control_latch_writes_(source.control_latch_writes_),
      pelfirq_acknowledgements_(source.pelfirq_acknowledgements_),
      fixed_port_reads_(source.fixed_port_reads_),
      admitted_publications_(source.admitted_publications_),
      consumed_publications_(source.consumed_publications_),
      control_known_mask_(source.control_known_mask_),
      control_value_mask_(source.control_value_mask_),
      pending_fd2e_(source.pending_fd2e_),
      active_publication_(source.active_publication_),
      host_service_active_(source.host_service_active_),
      host_service_acknowledged_(source.host_service_acknowledged_),
      pel_release_observed_(source.pel_release_observed_),
      host_timing_armed_(source.host_timing_armed_),
      timing_pause_pending_(source.timing_pause_pending_),
      pause_on_readback_after_transport_(
          source.pause_on_readback_after_transport_),
      parked_on_post_transport_readback_(
          source.parked_on_post_transport_readback_),
      last_host_e_cycle_(source.last_host_e_cycle_),
      pel_timing_target_cycle_(source.pel_timing_target_cycle_),
      status_(source.status_) {
    if (source.machine_ == nullptr ||
        source.machine_->loaded_image_ != machine.loaded_image_ ||
        source.machine_->algorithm_id_ != machine.algorithm_id_ ||
        source.machine_->loaded_ != machine.loaded_ ||
        source.machine_->primed_ != machine.primed_) {
        status_ = ROMHostTransportReplayStatus::invalid_argument;
    }
}

ROMHostTransportReplayStatus ROMHostTransportReplay::fail(
    ROMHostTransportReplayStatus status) noexcept {
    status_ = status;
    return status;
}

bool ROMHostTransportReplay::accept_event(
    std::uint64_t event_sequence) noexcept {
    if (status_ != ROMHostTransportReplayStatus::ok ||
        (has_event_sequence_ && event_sequence <= last_event_sequence_)) {
        if (status_ == ROMHostTransportReplayStatus::ok) {
            status_ = ROMHostTransportReplayStatus::invalid_event_order;
        }
        return false;
    }
    has_event_sequence_ = true;
    last_event_sequence_ = event_sequence;
    return true;
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::transport_result() const noexcept {
    switch (status_) {
    case ROMHostTransportReplayStatus::ok:
        return activation::NativeHostTransportStatus::accepted;
    case ROMHostTransportReplayStatus::host_service_required:
    case ROMHostTransportReplayStatus::boundary_budget_exhausted:
        return activation::NativeHostTransportStatus::unavailable;
    case ROMHostTransportReplayStatus::invalid_argument:
    case ROMHostTransportReplayStatus::invalid_event_order:
    case ROMHostTransportReplayStatus::program_plan_mismatch:
    case ROMHostTransportReplayStatus::transport_mismatch:
    case ROMHostTransportReplayStatus::machine_not_ready:
    case ROMHostTransportReplayStatus::machine_fault:
    case ROMHostTransportReplayStatus::unsupported_readback:
    case ROMHostTransportReplayStatus::unknown_mailbox:
        return activation::NativeHostTransportStatus::fault;
    }
    return activation::NativeHostTransportStatus::fault;
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::on_program_load(
    const activation::NativePelProgramTransfer &event) noexcept {
    if (!accept_event(event.event_sequence)) {
        return transport_result();
    }
    if (machine_ == nullptr || machine_->loaded_image_ == nullptr ||
        event.sequence != program_loads_ || event.selector < 1U ||
        event.selector > 6U) {
        fail(ROMHostTransportReplayStatus::invalid_event_order);
        return transport_result();
    }
    const auto selector_index = static_cast<std::size_t>(event.selector - 1U);
    if (event.overlay_index != overlay_counts_[selector_index]++) {
        fail(ROMHostTransportReplayStatus::program_plan_mismatch);
        return transport_result();
    }
    const auto *microcode =
        machine_->loaded_image_->microcode_image(event.image_index);
    if (microcode == nullptr || microcode->origin != event.origin ||
        microcode->word_count != event.word_count ||
        microcode->words.size() != event.word_count ||
        event.handle != static_cast<std::uint16_t>(
            ((microcode->record_id & 0x00FFU) << 8U) |
            (microcode->subtype & 0x00FFU))) {
        fail(ROMHostTransportReplayStatus::program_plan_mismatch);
        return transport_result();
    }
    if (event.physical_pel) {
        const auto *algorithm = machine_->loader_.algorithm();
        if (algorithm == nullptr || event.pel >= activation::kPelCount ||
            event.selector != event.pel + 1U ||
            physical_program_loads_ >= algorithm->microcode_loads.size()) {
            fail(ROMHostTransportReplayStatus::program_plan_mismatch);
            return transport_result();
        }
        const auto &expected =
            algorithm->microcode_loads[physical_program_loads_];
        if (expected.pel != event.pel ||
            expected.record_id != microcode->record_id ||
            expected.subtype != microcode->subtype ||
            expected.image_index != event.image_index) {
            fail(ROMHostTransportReplayStatus::program_plan_mismatch);
            return transport_result();
        }
        ++physical_program_loads_;
    }
    ++program_loads_;
    if (program_plan_complete()) {
        // The exact FD30 hook's successful return contract leaves both PEL
        // control outputs high. No synthetic control event is emitted for the
        // shortcut, so retain that proved state for the later Q3 falling-edge
        // release event.
        constexpr auto q2 = static_cast<std::uint8_t>(1U << 2U);
        constexpr auto q3 = static_cast<std::uint8_t>(1U << 3U);
        control_known_mask_ = static_cast<std::uint8_t>(
            control_known_mask_ | q2 | q3);
        control_value_mask_ = static_cast<std::uint8_t>(
            control_value_mask_ | q2 | q3);
    }
    return transport_result();
}

ROMHostTransportReplayStatus ROMHostTransportReplay::advance_host_timing(
    std::uint64_t absolute_host_e) noexcept {
    if (machine_ == nullptr || !machine_->scheduler_.has_value()) {
        return fail(ROMHostTransportReplayStatus::machine_not_ready);
    }
    if (absolute_host_e <= last_host_e_cycle_) {
        // A PA read may pause after its high-byte bus cycle and restore the
        // architectural instruction state. Callback service and the retry
        // can therefore present earlier logical offsets. Physical PEL time is
        // monotonic: those offsets have already elapsed and are not replayed.
        return status_;
    }
    const auto delta_e = absolute_host_e - last_host_e_cycle_;
    if (delta_e > std::numeric_limits<std::uint64_t>::max() /
            kPelCyclesPerHostECycle) {
        return fail(ROMHostTransportReplayStatus::machine_fault);
    }
    const auto delta_pel = delta_e * kPelCyclesPerHostECycle;
    if (pel_timing_target_cycle_ >
            std::numeric_limits<std::uint64_t>::max() - delta_pel) {
        return fail(ROMHostTransportReplayStatus::machine_fault);
    }
    const auto target = pel_timing_target_cycle_ + delta_pel;
    scheduler::BoundaryResult boundary{};
    std::uint64_t stepped = 0U;
    while (true) {
        const auto &cores = machine_->loader_.cores();
        const auto current = std::min({
            cores[0].cycles(), cores[1].cycles(), cores[2].cycles()});
        if (current >= target) {
            break;
        }
        if (stepped++ >= max_boundaries_) {
            machine_->fail(MachineStatus::boundary_budget_exhausted);
            return fail(
                ROMHostTransportReplayStatus::boundary_budget_exhausted);
        }
        machine_->scheduler_status_ =
            machine_->scheduler_->step_boundary(boundary);
        if (machine_->scheduler_status_ != scheduler::Status::ok) {
            machine_->fail(MachineStatus::scheduler_fault);
            return fail(ROMHostTransportReplayStatus::machine_fault);
        }
        ++machine_->boundaries_;
        const auto observed = observe_active_publication(boundary);
        if (observed != ROMHostTransportReplayStatus::ok) {
            return fail(observed);
        }
    }
    last_host_e_cycle_ = absolute_host_e;
    pel_timing_target_cycle_ = target;
    if (!host_service_active_ && machine_->bus_.pel_firq_pending()) {
        timing_pause_pending_ = true;
    }
    return status_;
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::on_host_cycle(
    const activation::NativeHostCycleEvent &event) noexcept {
    if (status_ == ROMHostTransportReplayStatus::host_service_required ||
        status_ == ROMHostTransportReplayStatus::boundary_budget_exhausted) {
        return activation::NativeHostTransportStatus::unavailable;
    }
    if (status_ != ROMHostTransportReplayStatus::ok) {
        return activation::NativeHostTransportStatus::fault;
    }
    // FD30 returns with Q2/Q3 high. The physical PELs are released only by the
    // later, post-plan Q3 falling edge while Q2 remains high. Start from the
    // first completed host boundary after that proved control transition.
    if (!pel_release_observed_) {
        return activation::NativeHostTransportStatus::accepted;
    }
    if (!host_timing_armed_) {
        host_timing_armed_ = true;
        last_host_e_cycle_ = event.absolute_e;
        const auto &cores = machine_->loader_.cores();
        const auto release_cycle = std::min({
            cores[0].cycles(), cores[1].cycles(), cores[2].cycles()});
        if (release_cycle > std::numeric_limits<std::uint64_t>::max() -
                kPelReleaseSubphaseCycles) {
            fail(ROMHostTransportReplayStatus::machine_fault);
            return activation::NativeHostTransportStatus::fault;
        }
        pel_timing_target_cycle_ =
            release_cycle + kPelReleaseSubphaseCycles;
        scheduler::BoundaryResult boundary{};
        while (std::min({
                   cores[0].cycles(),
                   cores[1].cycles(),
                   cores[2].cycles()}) < pel_timing_target_cycle_) {
            machine_->scheduler_status_ =
                machine_->scheduler_->step_boundary(boundary);
            if (machine_->scheduler_status_ != scheduler::Status::ok) {
                machine_->fail(MachineStatus::scheduler_fault);
                fail(ROMHostTransportReplayStatus::machine_fault);
                return activation::NativeHostTransportStatus::fault;
            }
            ++machine_->boundaries_;
            const auto observed = observe_active_publication(boundary);
            if (observed != ROMHostTransportReplayStatus::ok) {
                fail(observed);
                return activation::NativeHostTransportStatus::fault;
            }
        }
        return activation::NativeHostTransportStatus::accepted;
    }
    if (event.fd2e_latch_write && active_publication_.active) {
        // Account for the completed E cycles leading up to the decoded bus
        // access, but not its falling-edge commit: BRAIN SYNC may assert MRDY
        // during that final access cycle, before U212/U213 is overwritten.
        const auto pre_access_e = event.absolute_e > 0U
            ? event.absolute_e - 1U
            : 0U;
        if (pre_access_e > last_host_e_cycle_ &&
            advance_host_timing(pre_access_e) !=
                ROMHostTransportReplayStatus::ok) {
            return transport_result();
        }
        if (active_publication_.active) {
            // Host E now remains fixed while the independent PEL clock runs
            // until the old held-PA tuple has been received.
            const auto drain = consume_active_publication(true);
            if (drain != ROMHostTransportReplayStatus::ok) {
                fail(drain);
                return transport_result();
            }
            // MRDY wait cycles are real PEL time outside the 4:1 host-E
            // relation. Rebase at the first completed receiver boundary so
            // later host cycles cannot overlap or regress across the stall.
            const auto &cores = machine_->loader_.cores();
            pel_timing_target_cycle_ = std::min({
                cores[0].cycles(), cores[1].cycles(), cores[2].cycles()});
        }
    }
    if (advance_host_timing(event.absolute_e) !=
            ROMHostTransportReplayStatus::ok) {
        return transport_result();
    }
    if (event.point == m6809::TimingPoint::instruction_complete &&
        timing_pause_pending_ && !host_service_active_) {
        status_ = ROMHostTransportReplayStatus::host_service_required;
        return activation::NativeHostTransportStatus::unavailable;
    }
    return activation::NativeHostTransportStatus::accepted;
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::on_bus_publication(
    const activation::NativeBusPublication &event) noexcept {
    if (!accept_event(event.event_sequence)) {
        return transport_result();
    }
    if (machine_ == nullptr || event.sequence != bus_publications_) {
        fail(ROMHostTransportReplayStatus::invalid_event_order);
        return transport_result();
    }
    ++bus_publications_;

    // FD30's reset-wrapped boot/program transfers also traverse the physical
    // Host Address/Data registers. ROMAlgorithmLoader has already installed
    // and validated their final word plan, so their events retain only final
    // latch state.
    if (!event.has_fd2e_sequence) {
        if (event.role !=
                activation::NativeBusPublicationRole::unclassified ||
            pending_fd2e_.active || active_publication_.active) {
            fail(ROMHostTransportReplayStatus::transport_mismatch);
            return transport_result();
        }
        fail(apply_bus_publication({
            event.role,
            event.fd2e_sequence,
            event.address,
            event.value,
            event.has_fd2e_sequence,
        }));
        return transport_result();
    }

    if (event.role ==
        activation::NativeBusPublicationRole::fd2e_cache_redrive) {
        if (pending_fd2e_.active || event.address != 0U ||
            event.fd2e_sequence != admitted_publications_) {
            fail(ROMHostTransportReplayStatus::transport_mismatch);
            return transport_result();
        }
        if (active_publication_.active) {
            // The host is about to overwrite the single U212/U213 transport
            // latch with FD2E's cache redrive.  On the board BRAIN SYNC holds
            // MRDY here until every addressed PEL has consumed the previous
            // tuple.  This is the one physical point where host E may stop
            // while BRAINCLK keeps running; draining at FIRQ entry or resume
            // would instead invent elapsed PEL time at an unrelated boundary.
            const auto drain = consume_active_publication(true);
            if (drain != ROMHostTransportReplayStatus::ok) {
                fail(drain);
                return transport_result();
            }
        }
        pending_fd2e_ = {true, event.fd2e_sequence, event.value};
        fail(apply_bus_publication({
            event.role,
            event.fd2e_sequence,
            event.address,
            event.value,
            event.has_fd2e_sequence,
        }));
        return transport_result();
    }
    if (event.role !=
            activation::NativeBusPublicationRole::fd2e_publication ||
        !pending_fd2e_.active || active_publication_.active ||
        event.fd2e_sequence != pending_fd2e_.sequence ||
        event.fd2e_sequence != admitted_publications_ ||
        (event.address & 0x00FFU) >= activation::kPelDataWords) {
        fail(ROMHostTransportReplayStatus::transport_mismatch);
        return transport_result();
    }

    pending_fd2e_ = {};
    ++admitted_publications_;
    fail(apply_bus_publication({
        event.role,
        event.fd2e_sequence,
        event.address,
        event.value,
        event.has_fd2e_sequence,
    }));
    return transport_result();
}

ROMHostTransportReplayStatus ROMHostTransportReplay::apply_bus_publication(
    const BusPublication &event) noexcept {
    if (machine_ == nullptr || active_publication_.active) {
        return ROMHostTransportReplayStatus::machine_not_ready;
    }
    if (!event.has_fd2e_sequence) {
        if (event.role !=
            activation::NativeBusPublicationRole::unclassified) {
            return ROMHostTransportReplayStatus::transport_mismatch;
        }
        machine_->bus_.publish_host_transport(event.address, event.value);
        return ROMHostTransportReplayStatus::ok;
    }
    if (event.role ==
        activation::NativeBusPublicationRole::fd2e_cache_redrive) {
        if (event.address != 0U) {
            return ROMHostTransportReplayStatus::transport_mismatch;
        }
        machine_->bus_.publish_host_transport(event.address, event.value);
        return ROMHostTransportReplayStatus::ok;
    }
    if (event.role !=
            activation::NativeBusPublicationRole::fd2e_publication ||
        (event.address & 0x00FFU) >= activation::kPelDataWords) {
        return ROMHostTransportReplayStatus::transport_mismatch;
    }
    active_publication_ = {
        true,
        event.fd2e_sequence,
        event.address,
        event.value,
        static_cast<std::uint8_t>(
            (event.address >> 8U) & kPelSelectorMask),
        static_cast<std::uint8_t>(event.address & 0x00FFU),
        0U,
        0U,
    };
    machine_->bus_.publish_host_transport(event.address, event.value);
    if (!pel_release_observed_) {
        // ROMAlgorithmLoader installs the exact boot/program payload directly
        // while Q3 still holds the physical PELs. FD2E tuples seen between
        // FD30 and release are boot-side transport traffic; count them without
        // executing the already-preloaded payload at PC $0800.
        // Selected data tuples are valid here too (for example ID100/101
        // publish selectors 3/2/1 twice before Q3 falls). The direct loader
        // has already materialized the final boot/program state, so these
        // held-reset latch writes are ordered evidence but do not execute the
        // payload receiver at PC $0800.
        active_publication_ = {};
        ++consumed_publications_;
        return ROMHostTransportReplayStatus::ok;
    }
    // The physical latch write does not freeze BRAINCLK. Receiver progress is
    // observed incrementally while exact host E cycles advance the PEL clock.
    return ROMHostTransportReplayStatus::ok;
}

ROMHostTransportReplayStatus
ROMHostTransportReplay::observe_active_publication(
    const scheduler::BoundaryResult &boundary) noexcept {
    if (machine_ == nullptr) {
        return ROMHostTransportReplayStatus::machine_not_ready;
    }
    if (!active_publication_.active) {
        return ROMHostTransportReplayStatus::ok;
    }
    for (std::uint8_t index = 0; index < boundary.intent_count; ++index) {
        const auto &intent = boundary.intents[index];
        if (intent.write || intent.pel < 0 || intent.pel >= 3) {
            continue;
        }
        const auto pel_bit = static_cast<std::uint8_t>(1U << intent.pel);
        if (intent.port == 5) {
            active_publication_.address_read_mask =
                static_cast<std::uint8_t>(
                    active_publication_.address_read_mask | pel_bit);
        } else if (
            intent.port == 6 &&
            (active_publication_.address_read_mask & pel_bit) != 0U &&
            (active_publication_.target_mask & pel_bit) != 0U &&
            intent.data_address == active_publication_.data_cell) {
            active_publication_.data_read_mask =
                static_cast<std::uint8_t>(
                    active_publication_.data_read_mask | pel_bit);
        }
    }

    // A zero-selector FD2E tuple is a receiver synchronization sentinel: no
    // PEL reads PA6, so all three must observe PA5. Selected tuples need only
    // their addressed receivers; non-target PELs may be doing algorithm work.
    const auto required_address_mask = active_publication_.target_mask == 0U
        ? static_cast<std::uint8_t>(0x07U)
        : active_publication_.target_mask;
    if ((active_publication_.address_read_mask & required_address_mask) !=
            required_address_mask ||
        (active_publication_.data_read_mask &
         active_publication_.target_mask) !=
            active_publication_.target_mask) {
        return ROMHostTransportReplayStatus::ok;
    }
    for (std::size_t pel = 0; pel < machine_->loader_.cores().size(); ++pel) {
        if ((active_publication_.target_mask & (1U << pel)) != 0U &&
            machine_->loader_.cores()[pel]
                    .data()[active_publication_.data_cell] !=
                active_publication_.value) {
            return ROMHostTransportReplayStatus::transport_mismatch;
        }
    }
    active_publication_ = {};
    ++consumed_publications_;
    return ROMHostTransportReplayStatus::ok;
}

ROMHostTransportReplayStatus
ROMHostTransportReplay::consume_active_publication(
    bool host_latch_wait) noexcept {
    if (machine_ == nullptr || !machine_->scheduler_.has_value() ||
        !active_publication_.active) {
        return ROMHostTransportReplayStatus::machine_not_ready;
    }
    scheduler::BoundaryResult boundary{};
    for (std::uint64_t count = 0; count < max_boundaries_; ++count) {
        machine_->scheduler_status_ =
            machine_->scheduler_->step_boundary(boundary);
        if (machine_->scheduler_status_ != scheduler::Status::ok) {
            machine_->fail(MachineStatus::scheduler_fault);
            return ROMHostTransportReplayStatus::machine_fault;
        }
        ++machine_->boundaries_;
        const auto observed = observe_active_publication(boundary);
        if (observed != ROMHostTransportReplayStatus::ok) {
            return observed;
        }
        if (!active_publication_.active) {
            return ROMHostTransportReplayStatus::ok;
        }
        if (!host_latch_wait && !host_service_active_ &&
            machine_->bus_.pel_firq_pending()) {
            return ROMHostTransportReplayStatus::host_service_required;
        }
    }
    if (!host_latch_wait && !host_service_active_ &&
        machine_->bus_.pel_firq_pending()) {
        return ROMHostTransportReplayStatus::host_service_required;
    }
    machine_->fail(MachineStatus::boundary_budget_exhausted);
    return ROMHostTransportReplayStatus::boundary_budget_exhausted;
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::on_fixed_port_write(
    const activation::NativeFixedPortWrite &event) noexcept {
    if (!accept_event(event.event_sequence)) {
        return transport_result();
    }
    if (machine_ == nullptr || event.sequence != fixed_port_writes_ ||
        event.port >= 8U) {
        fail(ROMHostTransportReplayStatus::invalid_event_order);
        return transport_result();
    }
    ++fixed_port_writes_;

    if (event.port == 0U && ((event.value >> 13U) & 0x07U) == 1U) {
        const auto &cores = machine_->loader_.cores();
        const auto pel_cycle = std::min({
            cores[0].cycles(), cores[1].cycles(), cores[2].cycles()});
        if (pel_cycle > std::numeric_limits<std::uint64_t>::max() /
                hardware::kFsynTicksPerPelCycle ||
            !machine_->fsyn_status_.apply(
                event.value,
                pel_cycle * hardware::kFsynTicksPerPelCycle)) {
            fail(ROMHostTransportReplayStatus::machine_fault);
            return transport_result();
        }
    }
    if (!machine_->bus_.apply_host_safe_point_write(
            event.port,
            event.value)) {
        fail(ROMHostTransportReplayStatus::machine_fault);
    }
    return transport_result();
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::on_control_latch_write(
    const activation::NativeControlLatchWrite &event) noexcept {
    if (!accept_event(event.event_sequence)) {
        return transport_result();
    }
    if (event.sequence != control_latch_writes_ || event.output >= 8U) {
        fail(ROMHostTransportReplayStatus::invalid_event_order);
        return transport_result();
    }
    ++control_latch_writes_;
    const auto mask = static_cast<std::uint8_t>(1U << event.output);
    // FD30/FD7x ABI hooks may establish Q2/Q3 state without a callback.
    // Therefore the event's previous_* fields are host evidence, but they
    // cannot be reconstructed from this callback subsequence alone.
    control_known_mask_ = static_cast<std::uint8_t>(
        control_known_mask_ | mask);
    if (event.value) {
        control_value_mask_ = static_cast<std::uint8_t>(
            control_value_mask_ | mask);
    } else {
        control_value_mask_ = static_cast<std::uint8_t>(
            control_value_mask_ & static_cast<std::uint8_t>(~mask));
    }
    constexpr auto q2 = static_cast<std::uint8_t>(1U << 2U);
    constexpr auto q3 = static_cast<std::uint8_t>(1U << 3U);
    if (!pel_release_observed_ && program_plan_complete() &&
        event.output == 3U && event.previous_known && event.previous &&
        !event.value && (control_known_mask_ & (q2 | q3)) == (q2 | q3) &&
        (control_value_mask_ & q2) != 0U &&
        (control_value_mask_ & q3) == 0U) {
        pel_release_observed_ = true;
    }
    // Program-load Q2 pulses have already been resolved into the final loader
    // plan. Q3/BIO phase remains an explicit SampleSignals fixture; ongoing
    // host/PEL elapsed time comes only from the board-proved 4:1 clock tree.
    return transport_result();
}

activation::NativeHostTransportStatus
ROMHostTransportReplay::on_pelfirq_acknowledgement(
    const activation::NativePelFIRQAcknowledgement &event) noexcept {
    if (!accept_event(event.event_sequence)) {
        return transport_result();
    }
    if (event.sequence != pelfirq_acknowledgements_ ||
        (event.address != 0x8055U && event.address != 0x8155U) ||
        machine_ == nullptr ||
        (host_service_active_ && host_service_acknowledged_)) {
        fail(ROMHostTransportReplayStatus::invalid_event_order);
        return transport_result();
    }
    ++pelfirq_acknowledgements_;
    machine_->bus_.acknowledge_pel_firq();
    timing_pause_pending_ = false;
    if (host_service_active_) {
        host_service_acknowledged_ = true;
    }
    return transport_result();
}

activation::NativeHostReadbackStatus
ROMHostTransportReplay::read_fixed_port(
    const activation::NativeHostPortReadRequest &request,
    std::uint16_t &value) noexcept {
    if (status_ == ROMHostTransportReplayStatus::host_service_required ||
        status_ == ROMHostTransportReplayStatus::boundary_budget_exhausted) {
        return activation::NativeHostReadbackStatus::unavailable;
    }
    if (status_ != ROMHostTransportReplayStatus::ok || machine_ == nullptr ||
        request.sequence != fixed_port_reads_ || request.port < 1U ||
        request.port > 3U) {
        if (status_ == ROMHostTransportReplayStatus::ok) {
            fail(machine_ == nullptr || request.port < 1U || request.port > 3U
                ? ROMHostTransportReplayStatus::unsupported_readback
                : ROMHostTransportReplayStatus::invalid_event_order);
        }
        return activation::NativeHostReadbackStatus::fault;
    }
    if (pause_on_readback_after_transport_ && program_plan_complete() &&
        pel_release_observed_ && transport_complete()) {
        // This is a one-shot instruction boundary, not a sampled read. Keep
        // the sequence untouched so a deliberate retry observes the same
        // physical latch, while the normal sampler handoff can adopt the
        // completed initializer state without executing the polling loop.
        pause_on_readback_after_transport_ = false;
        parked_on_post_transport_readback_ = true;
        return activation::NativeHostReadbackStatus::unavailable;
    }
    const auto mailbox = static_cast<std::size_t>(request.port - 1U);
    const auto mailbox_mask = static_cast<std::uint8_t>(1U << mailbox);
    if ((machine_->bus_.mailbox_known() & mailbox_mask) == 0U) {
        fail(ROMHostTransportReplayStatus::unknown_mailbox);
        return activation::NativeHostReadbackStatus::fault;
    }
    // NativeHostMemory asks the provider only after the exact data-access
    // on_host_cycle callback, so all three PELs are already at the legal
    // trigger boundary. U71/U70 are persistent HC374 latches: LDD ,X samples
    // the retained word and must not wait for a future PEL OUT instruction.
    value = machine_->bus_.mailboxes()[mailbox];
    ++fixed_port_reads_;
    return activation::NativeHostReadbackStatus::value;
}

bool ROMHostTransportReplay::configure_pause_on_readback_after_transport(
    bool enabled) noexcept {
    if (status_ != ROMHostTransportReplayStatus::ok) {
        return false;
    }
    if (enabled) {
        const bool pristine = !has_event_sequence_;
        const bool completed_controller_safe_point =
            parked_on_post_transport_readback_ && transport_complete();
        if (pause_on_readback_after_transport_ ||
            (!pristine && !completed_controller_safe_point)) {
            return false;
        }
    }
    pause_on_readback_after_transport_ = enabled;
    if (enabled) {
        parked_on_post_transport_readback_ = false;
    }
    return true;
}

ROMHostTransportReplayStatus ROMHostTransportReplay::resume() noexcept {
    if (host_service_active_) {
        if (status_ != ROMHostTransportReplayStatus::ok ||
            !host_service_acknowledged_ || machine_ == nullptr ||
            machine_->bus_.pel_firq_pending() || pending_fd2e_.active ||
            active_publication_.active) {
            return fail(ROMHostTransportReplayStatus::invalid_event_order);
        }
        host_service_active_ = false;
        host_service_acknowledged_ = false;
        return status_;
    }
    if (status_ != ROMHostTransportReplayStatus::host_service_required) {
        return status_;
    }
    if (machine_ == nullptr || machine_->bus_.pel_firq_pending()) {
        return status_;
    }
    status_ = ROMHostTransportReplayStatus::ok;
    // Acknowledgement releases the 6809 mainline, not the host/PEL transport
    // latch.  Leave an in-flight tuple incremental; if a later FD2E call needs
    // the latch first, its cache-redrive write stalls through MRDY above.
    return status_;
}

ROMHostTransportReplayStatus
ROMHostTransportReplay::begin_host_service() noexcept {
    if (host_service_active_ || machine_ == nullptr ||
        !machine_->bus_.pel_firq_pending() || pending_fd2e_.active ||
        (status_ != ROMHostTransportReplayStatus::ok &&
         status_ != ROMHostTransportReplayStatus::host_service_required)) {
        return fail(ROMHostTransportReplayStatus::invalid_argument);
    }
    host_service_active_ = true;
    host_service_acknowledged_ = false;
    status_ = ROMHostTransportReplayStatus::ok;
    // Service-entry and handler instructions advance the receiver through the
    // same exact 4:1 clock relation. A callback publication is rejected only
    // if it actually reaches the shared latch before the outer tuple clears.
    return status_;
}

ROMHostTransportReplayStatus
ROMHostTransportReplay::advance_until_host_service() noexcept {
    if (status_ != ROMHostTransportReplayStatus::ok) {
        return status_;
    }
    if (machine_ == nullptr || !machine_->scheduler_.has_value() ||
        pending_fd2e_.active || active_publication_.active ||
        host_service_active_) {
        return fail(ROMHostTransportReplayStatus::machine_not_ready);
    }
    if (machine_->bus_.pel_firq_pending()) {
        return fail(ROMHostTransportReplayStatus::host_service_required);
    }

    scheduler::BoundaryResult boundary{};
    for (std::uint64_t count = 0; count < max_boundaries_; ++count) {
        machine_->scheduler_status_ =
            machine_->scheduler_->step_boundary(boundary);
        if (machine_->scheduler_status_ != scheduler::Status::ok) {
            machine_->fail(MachineStatus::scheduler_fault);
            return fail(ROMHostTransportReplayStatus::machine_fault);
        }
        ++machine_->boundaries_;
        if (machine_->bus_.pel_firq_pending()) {
            return fail(ROMHostTransportReplayStatus::host_service_required);
        }
    }
    machine_->fail(MachineStatus::boundary_budget_exhausted);
    return fail(ROMHostTransportReplayStatus::boundary_budget_exhausted);
}

bool ROMHostTransportReplay::program_plan_complete() const noexcept {
    if (machine_ == nullptr || machine_->loader_.algorithm() == nullptr) {
        return false;
    }
    return physical_program_loads_ ==
        machine_->loader_.algorithm()->microcode_loads.size();
}

const char *rom_host_transport_replay_status_message(
    ROMHostTransportReplayStatus status) noexcept {
    switch (status) {
    case ROMHostTransportReplayStatus::ok: return "ok";
    case ROMHostTransportReplayStatus::invalid_argument:
        return "invalid host replay argument";
    case ROMHostTransportReplayStatus::invalid_event_order:
        return "invalid host event order";
    case ROMHostTransportReplayStatus::program_plan_mismatch:
        return "PEL program plan mismatch";
    case ROMHostTransportReplayStatus::transport_mismatch:
        return "FD2E transport mismatch";
    case ROMHostTransportReplayStatus::machine_not_ready:
        return "three-PEL machine is not ready for host replay";
    case ROMHostTransportReplayStatus::host_service_required:
        return "U216 host service required";
    case ROMHostTransportReplayStatus::boundary_budget_exhausted:
        return "host replay boundary budget exhausted";
    case ROMHostTransportReplayStatus::machine_fault:
        return "three-PEL machine fault during host replay";
    case ROMHostTransportReplayStatus::unsupported_readback:
        return "unsupported live host readback";
    case ROMHostTransportReplayStatus::unknown_mailbox:
        return "physical mailbox latch is unknown";
    }
    return "unknown host transport replay status";
}

}  // namespace h3000::realtime
