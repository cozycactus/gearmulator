#include "h3000_sample_signals.hpp"

namespace h3000::signals {

SampleSignals::SampleSignals(
    SampleClockPolarity polarity,
    std::uint64_t phase_cycles,
    PelBIOSampleOffsets bio_sample_offsets,
    PelCLK5PhaseOffsets clk5_phase_offsets) noexcept
    : polarity_(polarity),
      phase_cycles_(phase_cycles % kSampleClockPeriodCycles),
      bio_sample_offsets_(bio_sample_offsets),
      clk5_phase_offsets_(clk5_phase_offsets) {
    for (auto &offset : clk5_phase_offsets_) {
        offset &= 1U;
    }
}

std::uint64_t SampleSignals::board_position(
    std::uint64_t cycle,
    std::int64_t sample_offset) const noexcept {
    // Reduce before adding so UINT64_MAX remains well-defined modulo the
    // physical 208-cycle period rather than modulo 2^64.
    const auto period = static_cast<std::int64_t>(
        kSampleClockPeriodCycles);
    const auto reduced_offset = sample_offset % period;
    const auto nonnegative_offset = static_cast<std::uint64_t>(
        reduced_offset < 0 ? reduced_offset + period : reduced_offset);
    return ((cycle % kSampleClockPeriodCycles) + phase_cycles_ +
            nonnegative_offset) % kSampleClockPeriodCycles;
}

bool SampleSignals::bio_at_position(std::uint64_t position) const noexcept {
    const bool second_half = position >= kPelCyclesPerSample;
    return polarity_ == SampleClockPolarity::low_then_high
        ? second_half
        : !second_half;
}

bool SampleSignals::bio_level(std::uint64_t cycle) const noexcept {
    return bio_at_position(board_position(cycle));
}

bool SampleSignals::sampled_bio_level(
    std::uint64_t cycle,
    int pel) const noexcept {
    if (pel < 0 || pel >= static_cast<int>(bio_sample_offsets_.size())) {
        return true;
    }
    return bio_at_position(board_position(
        cycle,
        bio_sample_offsets_[static_cast<std::size_t>(pel)]));
}

bool SampleSignals::clk5_star_level(std::uint64_t cycle) const noexcept {
    return (board_position(cycle) & 1U) == 0U;
}

bool SampleSignals::sampled_clk5_star_level(
    std::uint64_t cycle,
    int pel) const noexcept {
    if (pel < 0 || pel >= static_cast<int>(clk5_phase_offsets_.size())) {
        return true;
    }
    return (board_position(
        cycle,
        clk5_phase_offsets_[static_cast<std::size_t>(pel)]) & 1U) == 0U;
}

bool SampleSignals::bio(
    std::uint64_t cycle,
    int pel,
    bool &high) noexcept {
    if (pel < 0 || pel >= static_cast<int>(bio_sample_offsets_.size())) {
        return false;
    }
    high = sampled_bio_level(cycle, pel);
    return true;
}

bool SampleSignals::interrupt(
    std::uint64_t,
    int,
    bool &high) noexcept {
    // This source proves only the common sample clock. No PEL interrupt is
    // inferred from it; active-low INT remains explicitly inactive.
    high = true;
    return true;
}

}  // namespace h3000::signals
