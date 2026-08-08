#include "three_pel_scheduler.hpp"

#include <algorithm>

namespace h3000::scheduler {

ThreePELScheduler::ThreePELScheduler(
    const std::array<tms32010::Core *, 3> &cores,
    SignalSource *signals,
    CollisionPolicy collision_policy) noexcept
    : cores_(cores),
      signals_(signals),
      collision_policy_(collision_policy) {
    valid_ = std::all_of(
        cores_.begin(),
        cores_.end(),
        [](const tms32010::Core *core) { return core != nullptr; });
    valid_ = valid_ && cores_[0] != cores_[1] && cores_[0] != cores_[2] &&
        cores_[1] != cores_[2];
    valid_ = valid_ &&
        collision_policy_ >= CollisionPolicy::strict &&
        collision_policy_ <= CollisionPolicy::coexecute_pel_order;
    last_status_ = valid_ ? Status::ok : Status::invalid_argument;
}

void ThreePELScheduler::set_signal_source(SignalSource *signals) noexcept {
    signals_ = signals;
}

bool ThreePELScheduler::rebind(
    const std::array<tms32010::Core *, 3> &cores,
    SignalSource *signals) noexcept {
    const bool valid = std::all_of(
        cores.begin(),
        cores.end(),
        [](const tms32010::Core *core) { return core != nullptr; }) &&
        cores[0] != cores[1] && cores[0] != cores[2] &&
        cores[1] != cores[2];
    if (!valid) {
        return false;
    }
    cores_ = cores;
    signals_ = signals;
    valid_ = true;
    return true;
}

bool ThreePELScheduler::set_collision_policy(
    CollisionPolicy policy,
    CollisionObserver *observer) noexcept {
    if (policy < CollisionPolicy::strict ||
        policy > CollisionPolicy::coexecute_pel_order) {
        return false;
    }
    collision_policy_ = policy;
    collision_observer_ = observer;
    round_robin_next_pel_ = 0U;
    return true;
}

Status ThreePELScheduler::fail(Status status, int pel) noexcept {
    last_status_ = status;
    fault_pel_ = pel;
    if (pel >= 0 && pel < 3 && cores_[static_cast<std::size_t>(pel)] != nullptr) {
        core_status_ = cores_[static_cast<std::size_t>(pel)]->last_status();
    }
    return status;
}

bool ThreePELScheduler::apply_signals(
    std::uint64_t cycle,
    std::uint8_t ready_mask) noexcept {
    if (signals_ == nullptr) {
        return true;
    }
    for (int pel = 0; pel < 3; ++pel) {
        if ((ready_mask & (1U << pel)) == 0) {
            continue;
        }
        bool bio_high = true;
        if (!signals_->bio(cycle, pel, bio_high)) {
            return false;
        }
        cores_[static_cast<std::size_t>(pel)]->set_bio(bio_high);
        bool int_high = true;
        if (!signals_->interrupt(cycle, pel, int_high)) {
            return false;
        }
        cores_[static_cast<std::size_t>(pel)]->set_interrupt(int_high);
    }
    return true;
}

std::uint8_t ThreePELScheduler::instruction_span(std::uint16_t word) noexcept {
    const auto high = static_cast<std::uint8_t>(word >> 8U);
    if (high == 0x67U || high == 0x7DU) {
        return 3;
    }
    if ((high >= 0x40U && high <= 0x4FU) || high >= 0xF4U ||
        word == 0x7F8CU || word == 0x7F8DU || word == 0x7F9CU ||
        word == 0x7F9DU) {
        return 2;
    }
    return 1;
}

bool ThreePELScheduler::collision(const BoundaryResult &result) noexcept {
    if (result.intent_count <= 1) {
        return false;
    }
    const auto &first = result.intents[0];
    for (std::uint8_t index = 1; index < result.intent_count; ++index) {
        const auto &intent = result.intents[index];
        if (intent.write != first.write || intent.port != first.port) {
            return true;
        }
        if (first.write &&
            (intent.data_address != first.data_address ||
             intent.value != first.value)) {
            return true;
        }
    }
    return false;
}

bool ThreePELScheduler::different_device_collision(
    const BoundaryResult &result) noexcept {
    if (result.intent_count <= 1U) {
        return false;
    }
    const int first_port = result.intents[0].port;
    for (std::uint8_t index = 1U; index < result.intent_count; ++index) {
        if (result.intents[index].port != first_port) {
            return true;
        }
    }
    return false;
}

int ThreePELScheduler::serialized_collision_pel(
    const BoundaryResult &result) noexcept {
    if (result.intent_count == 0U) {
        return -1;
    }
    int selected = result.intents[0].pel;
    if (collision_policy_ == CollisionPolicy::serialize_lowest_pel) {
        for (std::uint8_t index = 1U; index < result.intent_count; ++index) {
            selected = std::min(selected, result.intents[index].pel);
        }
        return selected;
    }
    if (collision_policy_ == CollisionPolicy::serialize_highest_pel) {
        for (std::uint8_t index = 1U; index < result.intent_count; ++index) {
            selected = std::max(selected, result.intents[index].pel);
        }
        return selected;
    }
    for (std::uint8_t offset = 0U; offset < 3U; ++offset) {
        const auto candidate = static_cast<int>(
            (round_robin_next_pel_ + offset) % 3U);
        for (std::uint8_t index = 0U; index < result.intent_count; ++index) {
            if (result.intents[index].pel == candidate) {
                round_robin_next_pel_ = static_cast<std::uint8_t>(
                    (candidate + 1) % 3);
                return candidate;
            }
        }
    }
    return -1;
}

Status ThreePELScheduler::step_boundary(
    BoundaryResult &result,
    std::uint8_t active_mask) noexcept {
    result = {};
    fault_pel_ = -1;
    core_status_ = tms32010::Status::ok;
    if (!valid_ || (active_mask & 0x07U) == 0 || (active_mask & 0xF8U) != 0) {
        return fail(Status::invalid_argument);
    }

    std::uint64_t cycle = std::numeric_limits<std::uint64_t>::max();
    for (int pel = 0; pel < 3; ++pel) {
        if ((active_mask & (1U << pel)) != 0) {
            cycle = std::min(
                cycle,
                cores_[static_cast<std::size_t>(pel)]->cycles());
        }
    }
    if (timeline_known_ && cycle < last_boundary_cycle_) {
        return fail(Status::invalid_argument);
    }

    std::uint8_t ready_mask = 0;
    for (int pel = 0; pel < 3; ++pel) {
        if ((active_mask & (1U << pel)) != 0 &&
            cores_[static_cast<std::size_t>(pel)]->cycles() == cycle) {
            ready_mask = static_cast<std::uint8_t>(ready_mask | (1U << pel));
        }
    }
    if (!apply_signals(cycle, ready_mask)) {
        return fail(Status::signal_fault);
    }

    result.cycle = cycle;
    for (int pel = 0; pel < 3; ++pel) {
        if ((ready_mask & (1U << pel)) == 0) {
            continue;
        }
        auto *core = cores_[static_cast<std::size_t>(pel)];
        if (core->interrupt_ready()) {
            result.interrupt_mask = static_cast<std::uint8_t>(
                result.interrupt_mask | (1U << pel));
            continue;
        }
        const std::uint16_t pc = core->state().pc;
        if (!core->program_initialized(pc)) {
            return fail(Status::uninitialized_program, pel);
        }
        tms32010::IOPreview preview{};
        if (core->preview_next_io(preview)) {
            result.intents[result.intent_count++] = {
                pel,
                preview.write,
                preview.port,
                preview.data_address,
                preview.value,
            };
        }
    }
    if (collision(result)) {
        const bool coexecute_collision =
            collision_policy_ == CollisionPolicy::coexecute_pel_order &&
            different_device_collision(result);
        if (coexecute_collision) {
            if (collision_observer_ != nullptr) {
                collision_observer_->on_serialized_collision(result, -1);
            }
        } else
        {
        if (collision_policy_ == CollisionPolicy::strict ||
            collision_policy_ == CollisionPolicy::coexecute_pel_order ||
            !different_device_collision(result)) {
            last_boundary_ = result;
            return fail(Status::bus_collision);
        }
        const int selected = serialized_collision_pel(result);
        if (selected < 0 || selected >= 3) {
            last_boundary_ = result;
            return fail(Status::invalid_argument);
        }
        if (collision_observer_ != nullptr) {
            collision_observer_->on_serialized_collision(result, selected);
        }
        BusIntent selected_intent{};
        bool selected_intent_known = false;
        for (std::uint8_t index = 0U; index < result.intent_count; ++index) {
            if (result.intents[index].pel == selected) {
                selected_intent = result.intents[index];
                selected_intent_known = true;
                break;
            }
        }
        if (!selected_intent_known) {
            last_boundary_ = result;
            return fail(Status::invalid_argument);
        }
        const auto core_result =
            cores_[static_cast<std::size_t>(selected)]->step();
        if (core_result != tms32010::Status::ok) {
            core_status_ = core_result;
            return fail(Status::core_fault, selected);
        }
        result.interrupt_mask = 0U;
        result.stepped_mask = static_cast<std::uint8_t>(1U << selected);
        result.intent_count = 1U;
        result.intents = {};
        result.intents[0] = selected_intent;
        timeline_known_ = true;
        last_boundary_cycle_ = cycle;
        last_boundary_ = result;
        last_status_ = Status::ok;
        return Status::ok;
        }
    }

    for (int pel = 0; pel < 3; ++pel) {
        if ((result.interrupt_mask & (1U << pel)) == 0) {
            continue;
        }
        const auto core_result =
            cores_[static_cast<std::size_t>(pel)]->service_interrupt();
        if (core_result != tms32010::Status::ok) {
            core_status_ = core_result;
            return fail(Status::core_fault, pel);
        }
    }
    for (int pel = 0; pel < 3; ++pel) {
        if ((ready_mask & (1U << pel)) == 0 ||
            (result.interrupt_mask & (1U << pel)) != 0) {
            continue;
        }
        const auto core_result = cores_[static_cast<std::size_t>(pel)]->step();
        if (core_result != tms32010::Status::ok) {
            core_status_ = core_result;
            return fail(Status::core_fault, pel);
        }
        result.stepped_mask = static_cast<std::uint8_t>(
            result.stepped_mask | (1U << pel));
    }

    timeline_known_ = true;
    last_boundary_cycle_ = cycle;
    last_boundary_ = result;
    last_status_ = Status::ok;
    return Status::ok;
}

Status ThreePELScheduler::run_until(
    const std::array<std::uint16_t, 3> &stop_pcs,
    std::uint64_t max_global_cycles,
    std::uint64_t max_instructions,
    RunResult &result) noexcept {
    result = {};
    if (!valid_ || max_global_cycles == 0 || max_instructions == 0 ||
        std::any_of(stop_pcs.begin(), stop_pcs.end(), [](std::uint16_t pc) {
            return pc >= tms32010::kProgramWords;
        })) {
        return fail(Status::invalid_argument);
    }

    result.start_cycle = std::min({
        cores_[0]->cycles(), cores_[1]->cycles(), cores_[2]->cycles()});
    const std::uint64_t deadline =
        result.start_cycle > std::numeric_limits<std::uint64_t>::max() -
                max_global_cycles
        ? std::numeric_limits<std::uint64_t>::max()
        : result.start_cycle + max_global_cycles;
    const std::array<std::uint64_t, 3> start_instructions{
        cores_[0]->instructions(),
        cores_[1]->instructions(),
        cores_[2]->instructions(),
    };

    while (true) {
        std::uint8_t active_mask = 0;
        for (int pel = 0; pel < 3; ++pel) {
            if (cores_[static_cast<std::size_t>(pel)]->state().pc !=
                stop_pcs[static_cast<std::size_t>(pel)]) {
                active_mask = static_cast<std::uint8_t>(
                    active_mask | (1U << pel));
            }
        }
        if (active_mask == 0) {
            break;
        }

        std::uint64_t next_cycle = std::numeric_limits<std::uint64_t>::max();
        std::uint64_t used_instructions = 0;
        std::uint64_t ready_instructions = 0;
        for (int pel = 0; pel < 3; ++pel) {
            const auto *core = cores_[static_cast<std::size_t>(pel)];
            used_instructions += core->instructions() -
                start_instructions[static_cast<std::size_t>(pel)];
            if ((active_mask & (1U << pel)) != 0) {
                next_cycle = std::min(next_cycle, core->cycles());
            }
        }
        if (next_cycle > deadline) {
            return fail(Status::cycle_budget_exhausted);
        }
        for (int pel = 0; pel < 3; ++pel) {
            const auto *core = cores_[static_cast<std::size_t>(pel)];
            if ((active_mask & (1U << pel)) == 0 ||
                core->cycles() != next_cycle || core->interrupt_ready()) {
                continue;
            }
            const auto word = core->program_word(core->state().pc);
            const auto span = instruction_span(word);
            if (static_cast<std::uint64_t>(span) > deadline - next_cycle) {
                return fail(Status::cycle_budget_exhausted);
            }
            ++ready_instructions;
        }
        if (used_instructions > max_instructions ||
            ready_instructions > max_instructions - used_instructions) {
            return fail(Status::instruction_budget_exhausted);
        }

        BoundaryResult boundary{};
        const auto status = step_boundary(boundary, active_mask);
        if (status != Status::ok) {
            return status;
        }
        ++result.boundaries;
    }

    result.end_cycle = std::max({
        cores_[0]->cycles(), cores_[1]->cycles(), cores_[2]->cycles()});
    for (std::size_t pel = 0; pel < 3; ++pel) {
        result.instructions[pel] =
            cores_[pel]->instructions() - start_instructions[pel];
    }
    last_status_ = Status::ok;
    return Status::ok;
}

const char *status_message(Status status) noexcept {
    switch (status) {
    case Status::ok: return "ok";
    case Status::invalid_argument: return "invalid scheduler argument/timeline";
    case Status::uninitialized_program: return "uninitialized next program word";
    case Status::bus_collision: return "simultaneous PEL bus collision";
    case Status::signal_fault: return "BIO/INT signal provider failed";
    case Status::core_fault: return "TMS32010 core fault";
    case Status::cycle_budget_exhausted: return "global cycle budget exhausted";
    case Status::instruction_budget_exhausted: return "instruction budget exhausted";
    }
    return "unknown three-PEL scheduler status";
}

}  // namespace h3000::scheduler
