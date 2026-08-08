#include "h3000_frequency_synth.hpp"

#include <cstddef>
#include <limits>

namespace h3000::hardware {
namespace {

constexpr std::uint16_t kActionMask = 0xE000U;
constexpr std::uint16_t kWriteFsynAction = 0x2000U;
constexpr std::uint16_t kChannelMask = 0x1000U;
constexpr std::uint16_t kDivideMask = 0x0FFFU;
constexpr std::uint32_t kCounterModulus = 0x1000U;

constexpr std::size_t channel_index(FrequencySynthChannel channel) noexcept {
    return channel == FrequencySynthChannel::right ? 1U : 0U;
}

constexpr std::uint32_t terminal_interval(std::uint16_t divide_word) noexcept {
    return kCounterModulus - (divide_word & kDivideMask);
}

}  // namespace

bool decode_frequency_synth_update(
    std::uint16_t control_word,
    FrequencySynthUpdate &update) noexcept {
    if ((control_word & kActionMask) != kWriteFsynAction) {
        return false;
    }
    const auto divide_word = static_cast<std::uint16_t>(
        control_word & kDivideMask);
    update = {
        (control_word & kChannelMask) != 0
            ? FrequencySynthChannel::right
            : FrequencySynthChannel::left,
        divide_word,
        static_cast<std::uint16_t>(terminal_interval(divide_word)),
    };
    return true;
}

FrequencyRatio frequency_synth_transition_rate(
    std::uint16_t divide_word) noexcept {
    return {kFsynMasterClockHz, terminal_interval(divide_word)};
}

FrequencyRatio frequency_synth_output_rate(
    std::uint16_t divide_word) noexcept {
    return {
        kFsynMasterClockHz,
        static_cast<std::uint32_t>(2U * terminal_interval(divide_word)),
    };
}

EventCountBounds frequency_synth_event_count_bounds(
    std::uint16_t divide_word,
    std::uint64_t elapsed_master_ticks) noexcept {
    const auto interval = static_cast<std::uint64_t>(
        terminal_interval(divide_word));
    const auto minimum = elapsed_master_ticks / interval;
    return {
        minimum,
        minimum + (elapsed_master_ticks % interval == 0 ? 0U : 1U),
    };
}

void FrequencySynthBank::reset_unknown() noexcept {
    divide_words_.fill(0);
    known_.fill(false);
}

void FrequencySynthBank::initialize_nominal() noexcept {
    divide_words_.fill(kNominalFsynDivideWord);
    known_.fill(true);
}

bool FrequencySynthBank::apply(std::uint16_t control_word) noexcept {
    FrequencySynthUpdate update{};
    if (!decode_frequency_synth_update(control_word, update)) {
        return false;
    }
    const auto index = channel_index(update.channel);
    divide_words_[index] = update.divide_word;
    known_[index] = true;
    return true;
}

bool FrequencySynthBank::known(FrequencySynthChannel channel) const noexcept {
    return known_[channel_index(channel)];
}

std::uint16_t FrequencySynthBank::divide_word(
    FrequencySynthChannel channel) const noexcept {
    return divide_words_[channel_index(channel)];
}

FrequencyRatio FrequencySynthBank::output_rate(
    FrequencySynthChannel channel) const noexcept {
    if (!known(channel)) {
        return {};
    }
    return frequency_synth_output_rate(divide_word(channel));
}

void FrequencySynthStatusLatches::reset_unknown() noexcept {
    channels_.fill({});
    last_master_tick_ = 0;
    timeline_known_ = false;
}

void FrequencySynthStatusLatches::initialize_nominal(
    std::uint64_t master_tick) noexcept {
    const auto interval = static_cast<std::uint16_t>(
        terminal_interval(kNominalFsynDivideWord));
    for (auto &channel : channels_) {
        channel = {
            kNominalFsynDivideWord,
            interval,
            master_tick + interval,
            true,
            false,
        };
    }
    last_master_tick_ = master_tick;
    timeline_known_ = true;
}

bool FrequencySynthStatusLatches::advance_to(
    std::uint64_t master_tick) noexcept {
    if (timeline_known_ && master_tick < last_master_tick_) {
        return false;
    }
    for (auto &channel : channels_) {
        if (!channel.known || master_tick < channel.next_terminal_tick) {
            continue;
        }
        channel.pending = true;
        const auto interval = static_cast<std::uint64_t>(
            channel.interval_ticks);
        const auto event_count =
            (master_tick - channel.next_terminal_tick) / interval + 1U;
        const auto room = std::numeric_limits<std::uint64_t>::max() -
            channel.next_terminal_tick;
        channel.next_terminal_tick = event_count > room / interval
            ? std::numeric_limits<std::uint64_t>::max()
            : channel.next_terminal_tick + event_count * interval;
    }
    last_master_tick_ = master_tick;
    timeline_known_ = true;
    return true;
}

bool FrequencySynthStatusLatches::apply(
    std::uint16_t control_word,
    std::uint64_t master_tick) noexcept {
    FrequencySynthUpdate update{};
    if (!decode_frequency_synth_update(control_word, update) ||
        !advance_to(master_tick)) {
        return false;
    }
    auto &channel = channels_[channel_index(update.channel)];
    channel.divide_word = update.divide_word;
    channel.interval_ticks = update.terminal_interval_ticks;
    channel.next_terminal_tick = master_tick + update.terminal_interval_ticks;
    channel.known = true;
    return true;
}

bool FrequencySynthStatusLatches::read(
    std::uint64_t master_tick,
    std::uint16_t &status_bits) noexcept {
    if (!advance_to(master_tick) || !channels_[0].known ||
        !channels_[1].known) {
        return false;
    }
    status_bits = 0;
    if (channels_[channel_index(FrequencySynthChannel::right)].pending) {
        status_bits = static_cast<std::uint16_t>(
            status_bits | kRightFsynStatusMask);
    }
    if (channels_[channel_index(FrequencySynthChannel::left)].pending) {
        status_bits = static_cast<std::uint16_t>(
            status_bits | kLeftFsynStatusMask);
    }
    return true;
}

bool FrequencySynthStatusLatches::acknowledge(
    FrequencySynthChannel channel,
    std::uint64_t master_tick) noexcept {
    if (!advance_to(master_tick)) {
        return false;
    }
    auto &state = channels_[channel_index(channel)];
    if (!state.known) {
        return false;
    }
    state.pending = false;
    return true;
}

bool FrequencySynthStatusLatches::known(
    FrequencySynthChannel channel) const noexcept {
    return channels_[channel_index(channel)].known;
}

bool FrequencySynthStatusLatches::pending(
    FrequencySynthChannel channel) const noexcept {
    return channels_[channel_index(channel)].pending;
}

std::uint16_t FrequencySynthStatusLatches::divide_word(
    FrequencySynthChannel channel) const noexcept {
    return channels_[channel_index(channel)].divide_word;
}

std::uint64_t FrequencySynthStatusLatches::next_terminal_tick(
    FrequencySynthChannel channel) const noexcept {
    return channels_[channel_index(channel)].next_terminal_tick;
}

}  // namespace h3000::hardware
