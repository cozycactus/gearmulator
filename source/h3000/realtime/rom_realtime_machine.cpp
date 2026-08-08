#include "rom_realtime_machine.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>

namespace h3000::realtime {
namespace {

constexpr std::uint64_t kInputChannelBoundary = 52U;

constexpr std::uint64_t master_tick(std::uint64_t pel_cycle) noexcept {
    return pel_cycle * hardware::kFsynTicksPerPelCycle;
}

}  // namespace

ROMRealtimeMachine::ROMRealtimeMachine(
    std::size_t resident_delay_pages,
    hardware::DelayPagePolicy delay_page_policy)
    : bus_(resident_delay_pages, delay_page_policy) {
    bus_.set_external_io(this);
}

ROMRealtimeMachine::ROMRealtimeMachine(const ROMRealtimeMachine &source)
    : bus_(source.bus_),
      fsyn_status_(source.fsyn_status_),
      loader_(source.loader_),
      sample_signals_(source.sample_signals_),
      scheduler_(source.scheduler_),
      loaded_image_(source.loaded_image_),
      input_(source.input_),
      output_(source.output_),
      algorithm_id_(source.algorithm_id_),
      rendered_frames_(source.rendered_frames_),
      boundaries_(source.boundaries_),
      sample_deadline_cycle_(source.sample_deadline_cycle_),
      sample_timeline_known_(source.sample_timeline_known_),
      loaded_(source.loaded_),
      primed_(source.primed_),
      host_snapshot_applied_(source.host_snapshot_applied_),
      host_transport_replayed_(source.host_transport_replayed_),
      sample_clock_configured_(source.sample_clock_configured_),
      replayed_host_publications_(source.replayed_host_publications_),
      legacy_firq_acknowledgements_(
          source.legacy_firq_acknowledgements_),
      pending_host_publications_(source.pending_host_publications_),
      last_status_(source.last_status_),
      scheduler_status_(source.scheduler_status_) {
    bus_.set_external_io(this);
    auto &copied_cores = loader_.cores();
    for (std::size_t pel = 0U; pel < copied_cores.size(); ++pel) {
        copied_cores[pel].configure(static_cast<int>(pel), &bus_);
    }
    if (scheduler_.has_value() &&
        !scheduler_->rebind(
            {&copied_cores[0], &copied_cores[1], &copied_cores[2]},
            &sample_signals_)) {
        scheduler_.reset();
        loaded_ = false;
        primed_ = false;
        last_status_ = MachineStatus::invalid_argument;
        scheduler_status_ = scheduler::Status::invalid_argument;
    }
}

MachineStatus ROMRealtimeMachine::fail(MachineStatus status) noexcept {
    last_status_ = status;
    return status;
}

MachineStatus ROMRealtimeMachine::load(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    algorithm::WritableProgramInit writable_program_init) noexcept {
    loaded_ = false;
    primed_ = false;
    algorithm_id_ = 0;
    rendered_frames_ = 0;
    boundaries_ = 0;
    sample_deadline_cycle_ = 0;
    sample_timeline_known_ = false;
    input_ = {};
    output_ = {};
    scheduler_.reset();
    scheduler_status_ = scheduler::Status::invalid_argument;
    loaded_image_ = nullptr;
    host_snapshot_applied_ = false;
    host_transport_replayed_ = false;
    replayed_host_publications_ = 0;
    legacy_firq_acknowledgements_ = 0;
    pending_host_publications_.clear();
    sample_signals_ = signals::SampleSignals(
        signals::SampleClockPolarity::low_then_high,
        0U);
    sample_clock_configured_ = false;

    bus_.reset_delay_mapping(true);
    bus_.initialize_flags(0xFFU, 0U);
    bus_.initialize_pel_firq(false);
    (void)bus_.initialize_mailboxes({0U, 0U, 0U});
    bus_.publish_host_transport(0U, 0U);
    bus_.initialize_frequency_synths(
        hardware::kNominalFsynDivideWord,
        hardware::kNominalFsynDivideWord);
    fsyn_status_.initialize_nominal();

    const auto status = loader_.load(
        image,
        algorithm_id,
        &bus_,
        true,
        writable_program_init);
    if (status != algorithm::LoadStatus::ok) {
        return fail(MachineStatus::load_fault);
    }
    auto &machine_cores = loader_.cores();
    scheduler_.emplace(
        std::array<tms32010::Core *, 3>{
            &machine_cores[0], &machine_cores[1], &machine_cores[2]},
        &sample_signals_);
    algorithm_id_ = algorithm_id;
    loaded_image_ = &image;
    loaded_ = true;
    return fail(MachineStatus::ok);
}

bool ROMRealtimeMachine::configure_sample_clock(
    signals::SampleClockPolarity polarity,
    std::uint16_t phase_cycles,
    signals::SampleSignals::PelBIOSampleOffsets bio_sample_offsets,
    signals::SampleSignals::PelCLK5PhaseOffsets clk5_phase_offsets) noexcept {
    if (primed_ || phase_cycles >= signals::kSampleClockPeriodCycles) {
        return false;
    }
    sample_signals_ = signals::SampleSignals(
        polarity,
        phase_cycles,
        bio_sample_offsets,
        clk5_phase_offsets);
    sample_clock_configured_ = true;
    return true;
}

bool ROMRealtimeMachine::configure_collision_policy(
    scheduler::CollisionPolicy policy,
    scheduler::CollisionObserver *observer) noexcept {
    if (!loaded_ || primed_ || !scheduler_.has_value()) {
        return false;
    }
    return scheduler_->set_collision_policy(policy, observer);
}

bool ROMRealtimeMachine::configure_diagnostic_collision_policy(
    scheduler::CollisionPolicy policy,
    scheduler::CollisionObserver *observer) noexcept {
    return configure_collision_policy(policy, observer);
}

activation::NativeSnapshotStatus ROMRealtimeMachine::apply_host_snapshot(
    const activation::NativeHostRuntimeSnapshot &snapshot) noexcept {
    using activation::NativeSnapshotStatus;
    if (!loaded_ || loaded_image_ == nullptr || !scheduler_.has_value()) {
        return NativeSnapshotStatus::machine_not_loaded;
    }
    if (primed_) {
        return NativeSnapshotStatus::machine_already_primed;
    }
    if (host_snapshot_applied_) {
        return NativeSnapshotStatus::machine_snapshot_already_applied;
    }
    if (snapshot.algorithm_id != algorithm_id_ ||
        snapshot.source_status != activation::NativeHostStatus::returned ||
        snapshot.source_boundary.kind !=
            activation::NativeHostBoundaryKind::none) {
        return NativeSnapshotStatus::machine_algorithm_mismatch;
    }
    if (snapshot.sample_clock_phase_known !=
        snapshot.sample_clock_polarity_known ||
        (snapshot.sample_clock_phase_known &&
         snapshot.sample_clock_phase_cycles >=
             signals::kSampleClockPeriodCycles)) {
        return NativeSnapshotStatus::sample_clock_configuration;
    }
    constexpr std::uint8_t q2 = static_cast<std::uint8_t>(1U << 2U);
    constexpr std::uint8_t q3 = static_cast<std::uint8_t>(1U << 3U);
    if ((snapshot.control_output_known_mask & (q2 | q3)) != (q2 | q3) ||
        (snapshot.control_output_value_mask & q2) == 0U ||
        (snapshot.control_output_value_mask & q3) != 0U ||
        (snapshot.pelfirq_known && snapshot.pelfirq_pending)) {
        return NativeSnapshotStatus::pel_not_released;
    }

    const auto *algorithm = loader_.algorithm();
    if (algorithm == nullptr || algorithm->id != snapshot.algorithm_id) {
        return NativeSnapshotStatus::machine_algorithm_mismatch;
    }
    std::array<std::uint32_t, 6> overlay_counts{};
    std::size_t physical_index = 0;
    std::uint64_t last_transfer_event = 0;
    bool has_transfer_event = false;
    for (std::size_t index = 0;
         index < snapshot.pel_program_transfers.size();
         ++index) {
        const auto &transfer = snapshot.pel_program_transfers[index];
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
        const auto *microcode = loaded_image_->microcode_image(
            transfer.image_index);
        if (microcode == nullptr || microcode->origin != transfer.origin ||
            microcode->word_count != transfer.word_count ||
            microcode->words.size() != transfer.word_count ||
            transfer.handle != static_cast<std::uint16_t>(
                ((microcode->record_id & 0x00FFU) << 8U) |
                (microcode->subtype & 0x00FFU))) {
            return NativeSnapshotStatus::program_plan_mismatch;
        }
        if (transfer.physical_pel) {
            if (transfer.pel >= activation::kPelCount ||
                transfer.selector != transfer.pel + 1U ||
                physical_index >= algorithm->microcode_loads.size()) {
                return NativeSnapshotStatus::program_plan_mismatch;
            }
            const auto &expected = algorithm->microcode_loads[physical_index++];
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

    std::array<bool, 0x2000> required_delay_pages{};
    required_delay_pages[0] = true;
    std::size_t required_delay_page_count = 1U;
    std::array<std::uint16_t, 8> port_values{};
    std::uint8_t port_known_mask = 0;
    std::array<std::uint16_t, 3> mailbox_values{};
    std::uint8_t mailbox_known_mask = 0;
    std::uint8_t flag_values = 0;
    std::uint8_t flag_known = 0;
    std::uint64_t last_port_event = 0;
    bool has_port_event = false;
    for (std::size_t index = 0;
         index < snapshot.ordered_fixed_port_writes.size();
         ++index) {
        const auto &write = snapshot.ordered_fixed_port_writes[index];
        if (write.sequence != index || write.port >= 8U ||
            (has_port_event && write.event_sequence <= last_port_event)) {
            return NativeSnapshotStatus::invalid_event_order;
        }
        has_port_event = true;
        last_port_event = write.event_sequence;
        if (write.port == 0U) {
            const auto action = static_cast<std::uint8_t>(
                (write.value >> 13U) & 0x07U);
            if (action == 0U) {
                const auto page = static_cast<std::uint16_t>(
                    write.value & 0x1FFFU);
                if (!required_delay_pages[page]) {
                    required_delay_pages[page] = true;
                    ++required_delay_page_count;
                }
            } else if (action == 1U) {
                hardware::FrequencySynthUpdate update{};
                if (!hardware::decode_frequency_synth_update(
                        write.value,
                        update)) {
                    return NativeSnapshotStatus::unknown_control_action;
                }
            } else if (action == 4U) {
                const auto flag = static_cast<std::uint8_t>(
                    (write.value >> 10U) & 0x07U);
                const auto mask = static_cast<std::uint8_t>(1U << flag);
                flag_known = static_cast<std::uint8_t>(flag_known | mask);
                if ((write.value & 1U) != 0U) {
                    flag_values = static_cast<std::uint8_t>(flag_values | mask);
                }
            } else if (action != 5U && action != 6U) {
                return NativeSnapshotStatus::unknown_control_action;
            }
        } else if (write.port == 5U || write.port == 6U) {
            return NativeSnapshotStatus::unsupported_port_write;
        }
        const auto port_mask = static_cast<std::uint8_t>(1U << write.port);
        port_known_mask = static_cast<std::uint8_t>(
            port_known_mask | port_mask);
        port_values[write.port] = write.value;
        if (write.port >= 1U && write.port <= 3U) {
            const auto mailbox = static_cast<std::size_t>(write.port - 1U);
            mailbox_values[mailbox] = write.value;
            mailbox_known_mask = static_cast<std::uint8_t>(
                mailbox_known_mask | (1U << mailbox));
        }
    }
    if (bus_.delay_page_policy() ==
            hardware::DelayPagePolicy::strict_sparse &&
        required_delay_page_count > bus_.delay_pages()) {
        return NativeSnapshotStatus::delay_capacity;
    }
    if (snapshot.fixed_port_known_mask != port_known_mask ||
        snapshot.mailbox_known_mask != mailbox_known_mask ||
        snapshot.flag_known_mask != flag_known) {
        return NativeSnapshotStatus::invalid_event_order;
    }
    for (std::size_t port = 0; port < port_values.size(); ++port) {
        if ((port_known_mask & (1U << port)) != 0U &&
            snapshot.fixed_port_values[port] != port_values[port]) {
            return NativeSnapshotStatus::invalid_event_order;
        }
    }
    for (std::size_t mailbox = 0; mailbox < mailbox_values.size(); ++mailbox) {
        if ((mailbox_known_mask & (1U << mailbox)) != 0U &&
            snapshot.mailbox_values[mailbox] != mailbox_values[mailbox]) {
            return NativeSnapshotStatus::invalid_event_order;
        }
    }
    if ((snapshot.flag_value_mask & flag_known) != flag_values ||
        snapshot.host_address_known != snapshot.host_data_known) {
        return NativeSnapshotStatus::invalid_event_order;
    }

    for (const auto &publication : snapshot.pel_data_publications) {
        if (publication.pel_mask != 0U &&
            publication.data_cell >= activation::kPelDataWords) {
            return NativeSnapshotStatus::pel_data_transport_mismatch;
        }
    }
    std::vector<activation::NativePelDataPublication> pending_publications;
    try {
        pending_publications = snapshot.pel_data_publications;
    } catch (...) {
        return NativeSnapshotStatus::out_of_memory;
    }

    // Every possible failure has been checked above. The following writes are
    // fixed-size or capacity-proved safe-point operations.  Crucially, final
    // PEL Data RAM is not copied here: every FD2E word remains an ordered live
    // PA5/PA6 transaction and therefore cannot be erased by cold startup.
    for (const auto &write : snapshot.ordered_fixed_port_writes) {
        if (write.port == 0U && ((write.value >> 13U) & 0x07U) == 1U &&
            !fsyn_status_.apply(write.value, 0U)) {
            return NativeSnapshotStatus::machine_apply_fault;
        }
        if (!bus_.apply_host_safe_point_write(write.port, write.value)) {
            return NativeSnapshotStatus::machine_apply_fault;
        }
    }
    if (snapshot.pelfirq_known) {
        bus_.initialize_pel_firq(snapshot.pelfirq_pending);
    }
    if (snapshot.sample_clock_phase_known) {
        const auto polarity = snapshot.sample_clock_first_half_high
            ? signals::SampleClockPolarity::high_then_low
            : signals::SampleClockPolarity::low_then_high;
        if (!configure_sample_clock(
                polarity,
                snapshot.sample_clock_phase_cycles)) {
            return NativeSnapshotStatus::machine_apply_fault;
        }
    }
    pending_host_publications_ = std::move(pending_publications);
    replayed_host_publications_ = 0U;
    legacy_firq_acknowledgements_ = 0U;
    host_transport_replayed_ = pending_host_publications_.empty();
    host_snapshot_applied_ = true;
    return NativeSnapshotStatus::ok;
}

bool ROMRealtimeMachine::write_pel_data(
    std::size_t pel,
    std::uint16_t address,
    std::uint16_t value) noexcept {
    if (!loaded_ || primed_ || pel >= loader_.cores().size() ||
        address >= tms32010::kDataWords) {
        return false;
    }
    loader_.cores()[pel].data()[address] = value;
    return true;
}

void ROMRealtimeMachine::initialize_mailboxes(
    const std::array<std::uint16_t, 3> &values) noexcept {
    if (loaded_ && !primed_) {
        (void)bus_.initialize_mailboxes(values);
    }
}

void ROMRealtimeMachine::initialize_flags(
    std::uint8_t known_mask,
    std::uint8_t value_mask) noexcept {
    if (loaded_ && !primed_) {
        bus_.initialize_flags(known_mask, value_mask);
    }
}

void ROMRealtimeMachine::initialize_pel_firq(bool pending) noexcept {
    if (loaded_ && !primed_) {
        bus_.initialize_pel_firq(pending);
    }
}

void ROMRealtimeMachine::publish_host_transport(
    std::uint16_t address,
    std::uint16_t data) noexcept {
    if (loaded_ && !primed_) {
        bus_.publish_host_transport(address, data);
    }
}

MachineStatus ROMRealtimeMachine::run_to_next_stereo_dac(
    std::uint64_t max_boundaries) noexcept {
    if (!loaded_ || !scheduler_.has_value()) {
        return fail(MachineStatus::not_loaded);
    }
    if (max_boundaries == 0) {
        return fail(MachineStatus::invalid_argument);
    }
    const auto left_before = bus_.left_dac_writes();
    const auto right_before = bus_.right_dac_writes();
    scheduler::BoundaryResult boundary{};
    for (std::uint64_t count = 0; count < max_boundaries; ++count) {
        scheduler_status_ = scheduler_->step_boundary(boundary);
        if (scheduler_status_ != scheduler::Status::ok) {
            return fail(MachineStatus::scheduler_fault);
        }
        ++boundaries_;
        if (bus_.left_dac_writes() > left_before &&
            bus_.right_dac_writes() > right_before) {
            output_.left = bus_.last_left_dac().value;
            output_.right = bus_.last_right_dac().value;
            return fail(MachineStatus::ok);
        }
    }
    return fail(MachineStatus::boundary_budget_exhausted);
}

MachineStatus ROMRealtimeMachine::replay_host_transport(
    std::uint64_t max_boundaries) noexcept {
    if (!loaded_ || !scheduler_.has_value()) {
        return fail(MachineStatus::not_loaded);
    }
    if (!sample_clock_configured_) {
        return fail(MachineStatus::sample_clock_not_configured);
    }
    if (host_transport_replayed_ || !host_snapshot_applied_) {
        return fail(MachineStatus::ok);
    }
    if (max_boundaries == 0U) {
        return fail(MachineStatus::invalid_argument);
    }

    bool publication_active = true;
    std::uint8_t address_read_mask = 0U;
    std::uint8_t data_read_mask = 0U;
    {
        const auto &first = pending_host_publications_.front();
        // FD2E may precede the first PA5 receiver window.  Holding the tuple
        // in the physical latches is safe: no Data RAM is changed until the
        // ROM has completed its own clear and executes the matching PA5/PA6
        // path.
        bus_.publish_host_transport(first.destination, first.value);
    }
    scheduler::BoundaryResult boundary{};
    for (std::uint64_t count = 0; count < max_boundaries; ++count) {
        if (!publication_active) {
            // The cold-start receiver consumes its first tuple before it can
            // request service through U216, whereas the recurrent id000
            // receiver asserts PEL FIRQ before PA5/PA6.  Consequently U216 is
            // an acknowledgement to perform when present, not a prerequisite
            // for advancing every FD2E word.
            if (bus_.pel_firq_pending()) {
                bus_.acknowledge_pel_firq();
                ++legacy_firq_acknowledgements_;
            }
            const auto &publication =
                pending_host_publications_[replayed_host_publications_];
            bus_.publish_host_transport(
                publication.destination,
                publication.value);
            publication_active = true;
            address_read_mask = 0U;
            data_read_mask = 0U;
        }

        scheduler_status_ = scheduler_->step_boundary(boundary);
        if (scheduler_status_ != scheduler::Status::ok) {
            return fail(MachineStatus::scheduler_fault);
        }
        ++boundaries_;
        if (!publication_active) {
            continue;
        }

        const auto &publication =
            pending_host_publications_[replayed_host_publications_];
        for (std::uint8_t index = 0; index < boundary.intent_count; ++index) {
            const auto &intent = boundary.intents[index];
            if (intent.write || intent.pel < 0 || intent.pel >= 3) {
                continue;
            }
            const auto pel_bit = static_cast<std::uint8_t>(1U << intent.pel);
            if (intent.port == 5) {
                address_read_mask = static_cast<std::uint8_t>(
                    address_read_mask | pel_bit);
            } else if (intent.port == 6 &&
                       (address_read_mask & pel_bit) != 0U &&
                       (publication.pel_mask & pel_bit) != 0U &&
                       intent.data_address == publication.data_cell) {
                data_read_mask = static_cast<std::uint8_t>(
                    data_read_mask | pel_bit);
            }
        }

        const auto target_mask = publication.pel_mask;
        // Host Address is a shared latch and every receiver samples PA5 for
        // every FD2E tuple, including PELs not selected by bits 8..10.  Only
        // the selected PELs subsequently read PA6.  Advancing the latch after
        // merely the selected PA5 reads loses a tuple for the non-targets and
        // permanently dephases the three ROM receivers.
        if (address_read_mask != 0x07U ||
            (data_read_mask & target_mask) != target_mask) {
            continue;
        }
        bool stored = true;
        for (std::size_t pel = 0; pel < loader_.cores().size(); ++pel) {
            if ((target_mask & (1U << pel)) != 0U &&
                loader_.cores()[pel].data()[publication.data_cell] !=
                    publication.value) {
                stored = false;
                break;
            }
        }
        if (!stored) {
            return fail(MachineStatus::scheduler_fault);
        }

        ++replayed_host_publications_;
        publication_active = false;
        if (replayed_host_publications_ == pending_host_publications_.size()) {
            if (bus_.pel_firq_pending()) {
                bus_.acknowledge_pel_firq();
                ++legacy_firq_acknowledgements_;
            }
            host_transport_replayed_ = true;
            return fail(MachineStatus::ok);
        }
    }
    return fail(MachineStatus::boundary_budget_exhausted);
}

MachineStatus ROMRealtimeMachine::prime(std::uint64_t max_boundaries) noexcept {
    if (!loaded_) {
        return fail(MachineStatus::not_loaded);
    }
    if (primed_) {
        return fail(MachineStatus::ok);
    }
    if (!sample_clock_configured_) {
        return fail(MachineStatus::sample_clock_not_configured);
    }
    const auto replay = replay_host_transport(max_boundaries);
    if (replay != MachineStatus::ok) {
        return replay;
    }
    const auto status = run_to_next_stereo_dac(max_boundaries);
    if (status == MachineStatus::ok) {
        primed_ = true;
    }
    return status;
}

MachineStatus ROMRealtimeMachine::start_realtime() noexcept {
    if (!loaded_) {
        return fail(MachineStatus::not_loaded);
    }
    if (!sample_clock_configured_) {
        return fail(MachineStatus::sample_clock_not_configured);
    }
    const auto replay = replay_host_transport(4'000'000U);
    if (replay != MachineStatus::ok) {
        return replay;
    }
    primed_ = true;
    sample_deadline_cycle_ = 0;
    sample_timeline_known_ = false;
    return fail(MachineStatus::ok);
}

MachineStatus ROMRealtimeMachine::process_sample_period(
    const RawStereoFrame &input,
    RawStereoFrame &output,
    std::uint64_t sample_cycles,
    std::uint64_t max_boundaries) noexcept {
    if (!primed_) {
        return fail(MachineStatus::not_loaded);
    }
    if (sample_cycles == 0U || max_boundaries == 0U) {
        return fail(MachineStatus::invalid_argument);
    }
    input_ = input;
    const auto &machine_cores = loader_.cores();
    // Commit the sample deadline only after the period completes. Rolling a
    // failed period forward permanently desyncs the host timeline and leaves
    // every later call budget-exhausted (permanent silence).
    const auto previous_deadline = sample_deadline_cycle_;
    const bool previous_known = sample_timeline_known_;
    std::uint64_t deadline = previous_deadline;
    if (!sample_timeline_known_) {
        const auto start = std::min({
            machine_cores[0].cycles(),
            machine_cores[1].cycles(),
            machine_cores[2].cycles(),
        });
        if (start > std::numeric_limits<std::uint64_t>::max() - sample_cycles) {
            return fail(MachineStatus::invalid_argument);
        }
        deadline = start + sample_cycles;
    } else {
        if (sample_deadline_cycle_ >
            std::numeric_limits<std::uint64_t>::max() - sample_cycles) {
            return fail(MachineStatus::invalid_argument);
        }
        deadline = sample_deadline_cycle_ + sample_cycles;
    }

    scheduler::BoundaryResult boundary{};
    for (std::uint64_t count = 0; count < max_boundaries; ++count) {
        const auto next_cycle = std::min({
            machine_cores[0].cycles(),
            machine_cores[1].cycles(),
            machine_cores[2].cycles(),
        });
        if (next_cycle >= deadline) {
            sample_deadline_cycle_ = deadline;
            sample_timeline_known_ = true;
            output = output_;
            ++rendered_frames_;
            return fail(MachineStatus::ok);
        }
        scheduler_status_ = scheduler_->step_boundary(boundary);
        if (scheduler_status_ != scheduler::Status::ok) {
            sample_deadline_cycle_ = previous_deadline;
            sample_timeline_known_ = previous_known;
            return fail(MachineStatus::scheduler_fault);
        }
        ++boundaries_;
    }
    sample_deadline_cycle_ = previous_deadline;
    sample_timeline_known_ = previous_known;
    return fail(MachineStatus::boundary_budget_exhausted);
}

MachineStatus ROMRealtimeMachine::process_frame(
    const RawStereoFrame &input,
    RawStereoFrame &output,
    std::uint64_t max_boundaries) noexcept {
    if (!primed_) {
        return fail(MachineStatus::not_loaded);
    }
    sample_timeline_known_ = false;
    input_ = input;
    const auto status = run_to_next_stereo_dac(max_boundaries);
    if (status != MachineStatus::ok) {
        return status;
    }
    output = output_;
    ++rendered_frames_;
    return MachineStatus::ok;
}

bool ROMRealtimeMachine::read_status(
    std::uint64_t cycle,
    int pel,
    std::uint16_t,
    std::uint16_t &value) noexcept {
    // GD15 is the schematic-confirmed CLK5* odd/even indicator. Sheet 13's
    // cross-coupled NANDs retain each deglitched FSYN terminal event until the
    // matching DAC-write strobe acknowledges it.
    std::uint16_t fsyn = 0;
    if (!fsyn_status_.read(master_tick(cycle), fsyn)) {
        return false;
    }
    value = static_cast<std::uint16_t>(
        (sample_signals_.sampled_clk5_star_level(cycle, pel) ? 0x8000U : 0U) |
        fsyn);
    return true;
}

bool ROMRealtimeMachine::read_adc(
    std::uint64_t cycle,
    int,
    std::uint16_t,
    std::uint16_t &value) noexcept {
    // The converter interface serializes right then left within one 104-slot
    // input frame. Absolute sub-cycle analogue aperture remains out of scope.
    value = cycle % signals::kPelCyclesPerSample < kInputChannelBoundary
        ? input_.right
        : input_.left;
    return true;
}

bool ROMRealtimeMachine::write_fsyn(
    const hardware::ControlWrite &event) noexcept {
    return fsyn_status_.apply(event.value, master_tick(event.cycle));
}

void ROMRealtimeMachine::write_dac(
    const hardware::DACWrite &event) noexcept {
    if (event.port == 5) {
        (void)fsyn_status_.acknowledge(
            hardware::FrequencySynthChannel::left,
            master_tick(event.cycle));
        output_.left = event.value;
    } else if (event.port == 6) {
        (void)fsyn_status_.acknowledge(
            hardware::FrequencySynthChannel::right,
            master_tick(event.cycle));
        output_.right = event.value;
    }
}

const char *machine_status_message(MachineStatus status) noexcept {
    switch (status) {
    case MachineStatus::ok: return "ok";
    case MachineStatus::invalid_argument: return "invalid machine argument";
    case MachineStatus::not_loaded: return "algorithm machine is not ready";
    case MachineStatus::load_fault: return "ROM algorithm load failed";
    case MachineStatus::scheduler_fault: return "three-PEL scheduler fault";
    case MachineStatus::boundary_budget_exhausted:
        return "PEL boundary budget exhausted before stereo DAC update";
    case MachineStatus::sample_clock_not_configured:
        return "sample clock polarity/phase must be configured before start";
    }
    return "unknown realtime machine status";
}

}  // namespace h3000::realtime
