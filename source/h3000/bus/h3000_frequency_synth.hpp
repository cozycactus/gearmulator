#ifndef H3000_FREQUENCY_SYNTH_HPP
#define H3000_FREQUENCY_SYNTH_HPP

#include <array>
#include <cstdint>

namespace h3000::hardware {

// Schematic sheet 12 labels CLK1 as 40 MHz.  The fitted H3000 clock family is
// 36.6912 MHz: CLK2 is 18.3456 MHz and a TMS32010 machine cycle is four CLK2
// periods.  Consequently one TMS machine cycle contains exactly eight CLK1
// ticks.  Keeping this as an integer clock domain avoids floating-point drift.
inline constexpr std::uint32_t kFsynMasterClockHz = 36'691'200U;
inline constexpr std::uint32_t kFsynTicksPerPelCycle = 8U;
inline constexpr std::uint16_t kNominalFsynDivideWord = 0x0E60U;
inline constexpr std::uint16_t kRightFsynStatusMask = 0x0004U;
inline constexpr std::uint16_t kLeftFsynStatusMask = 0x0008U;

enum class FrequencySynthChannel : std::uint8_t {
    left = 0,
    right = 1,
};

struct FrequencySynthUpdate {
    FrequencySynthChannel channel = FrequencySynthChannel::left;
    std::uint16_t divide_word = 0;
    std::uint16_t terminal_interval_ticks = 0;
};

struct FrequencyRatio {
    std::uint32_t numerator = 0;
    std::uint32_t denominator = 1;
};

struct EventCountBounds {
    std::uint64_t minimum = 0;
    std::uint64_t maximum = 0;
};

// Decode the exact PA0 WRITE-FSYN format.  GD12 selects the synthesizer and
// GD11..GD0 are loaded into the cascaded 74F163 counters.  The counters count
// upward to $FFF, hence terminal events are separated by 4096-divide_word
// CLK1 ticks.  Words whose U93 action is not WRITE FSYN are rejected.
bool decode_frequency_synth_update(
    std::uint16_t control_word,
    FrequencySynthUpdate &update) noexcept;

// The counter terminal event toggles the output flip-flop.  These helpers
// return exact rational rates; callers decide where/when to resample.
FrequencyRatio frequency_synth_transition_rate(
    std::uint16_t divide_word) noexcept;
FrequencyRatio frequency_synth_output_rate(
    std::uint16_t divide_word) noexcept;

// Bounds for the number of periodic terminal events in a half-open interval
// of CLK1 ticks when the initial counter phase is unknown.  The two values can
// differ by at most one.  This is the evidence-safe form used by the F610
// self-test oracle; it does not invent a power-on counter phase.
EventCountBounds frequency_synth_event_count_bounds(
    std::uint16_t divide_word,
    std::uint64_t elapsed_master_ticks) noexcept;

class FrequencySynthBank {
public:
    void reset_unknown() noexcept;
    void initialize_nominal() noexcept;
    bool apply(std::uint16_t control_word) noexcept;

    [[nodiscard]] bool known(FrequencySynthChannel channel) const noexcept;
    [[nodiscard]] std::uint16_t divide_word(
        FrequencySynthChannel channel) const noexcept;
    [[nodiscard]] FrequencyRatio output_rate(
        FrequencySynthChannel channel) const noexcept;

private:
    std::array<std::uint16_t, 2> divide_words_{};
    std::array<bool, 2> known_{};
};

// Sheet 13 uses the deglitched LEFT/RIGHT FSYN event to set a cross-coupled
// NAND latch.  WRITE LEFT/RIGHT DAC is the corresponding acknowledgement, so
// a narrow hardware event remains visible at PA0 until software services it.
// This class models that digital contract in the CLK1 domain.  Updating a
// divide word deterministically parallel-loads the counter at the supplied
// tick; it does not discard an already-pending event from the separate latch.
class FrequencySynthStatusLatches {
public:
    void reset_unknown() noexcept;
    void initialize_nominal(std::uint64_t master_tick = 0U) noexcept;

    bool apply(
        std::uint16_t control_word,
        std::uint64_t master_tick) noexcept;
    bool read(
        std::uint64_t master_tick,
        std::uint16_t &status_bits) noexcept;
    bool acknowledge(
        FrequencySynthChannel channel,
        std::uint64_t master_tick) noexcept;

    [[nodiscard]] bool known(FrequencySynthChannel channel) const noexcept;
    [[nodiscard]] bool pending(FrequencySynthChannel channel) const noexcept;
    [[nodiscard]] std::uint16_t divide_word(
        FrequencySynthChannel channel) const noexcept;
    [[nodiscard]] std::uint64_t next_terminal_tick(
        FrequencySynthChannel channel) const noexcept;

private:
    struct ChannelState {
        std::uint16_t divide_word = 0;
        std::uint16_t interval_ticks = 0;
        std::uint64_t next_terminal_tick = 0;
        bool known = false;
        bool pending = false;
    };

    std::array<ChannelState, 2> channels_{};
    std::uint64_t last_master_tick_ = 0;
    bool timeline_known_ = false;

    bool advance_to(std::uint64_t master_tick) noexcept;
};

}  // namespace h3000::hardware

#endif  // H3000_FREQUENCY_SYNTH_HPP
