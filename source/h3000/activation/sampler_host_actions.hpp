#ifndef H3000_SAMPLER_HOST_ACTIONS_HPP
#define H3000_SAMPLER_HOST_ACTIONS_HPP

#include "activation/native_host_activation.hpp"

#include <array>
#include <cstdint>

namespace h3000::sampler {

enum class HostAction : std::uint8_t {
    record = 0,
    stop = 1,
    play_1 = 2,
    play_2 = 3,
};

enum class HostMode : std::uint8_t {
    unavailable,
    idle,
    record_selected,
    play_1_selected,
    play_2_selected,
};

enum class HostActionStatus : std::uint8_t {
    ok,
    invalid_argument,
    unsupported_algorithm,
    resolve_error,
    rom_contract_mismatch,
    activation_not_ready,
    readback_unavailable,
    host_boundary,
    host_failure,
    out_of_memory,
    transport_unavailable,
};

// The four entries and two trailing ROM slots are decoded at runtime from the
// caller's sampler host module. Only the table layout is compiled here.
struct HostActionTable {
    std::array<std::uint16_t, 4> entries{};
    std::array<std::uint16_t, 2> trailing_entries{};
    std::uint16_t table_address = 0;
    std::uint8_t module_page = 0;

    [[nodiscard]] std::uint16_t entry(HostAction action) const noexcept;
};

HostActionStatus resolve_host_action_table(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    std::uint32_t catalog_index,
    HostActionTable &out) noexcept;

struct HostActionResult {
    HostActionStatus status = HostActionStatus::invalid_argument;
    HostAction action = HostAction::stop;
    HostMode mode_before = HostMode::idle;
    HostMode mode_after = HostMode::idle;
    std::uint16_t callback_address = 0;
    activation::NativeHostCallbackExecution execution{};
};

// Safe-point host action machine. `HostMode` records the last completed ROM
// front-panel action; it deliberately does not infer the sampler's physical
// recording/playback state before the live PEL receiver confirms it.
// Initialization and each action are
// transactional: a typed readback boundary or provider fault leaves the last
// completed host state and public mode unchanged, so the caller may retry with
// a live NativeHostReadbackProvider.
class HostActionMachine final {
public:
    HostActionMachine(
        const runtime_rom::Image &image,
        std::uint32_t algorithm_id,
        std::uint32_t catalog_index =
            activation::kDefaultAlgorithmCatalog) noexcept;

    HostActionStatus initialize(
        const activation::NativeHostActivationOptions &options);
    // Adopt the exact state produced by a live ProgramRuntime selection. This
    // avoids rerunning activation against a second PEL machine before the
    // first front-panel action. The existing session is unchanged unless the
    // supplied state is a completed activation for this exact target.
    HostActionStatus adopt_initialized(
        const activation::NativeHostActivationResult &initialized);
    HostActionResult dispatch(
        HostAction action,
        const activation::NativeHostActivationOptions &options);
    // Commit a callback that initially paused on live transport and was then
    // completed by the owning ProgramRuntime. The trace cursor must still
    // match this session's last committed state; every validation failure is
    // transactional and leaves both host state and mode unchanged.
    HostActionStatus commit_completed_action(
        HostAction action,
        activation::NativeHostCallbackExecution completed);

    [[nodiscard]] bool ready() const noexcept { return ready_; }
    [[nodiscard]] HostMode mode() const noexcept { return mode_; }
    [[nodiscard]] HostActionStatus table_status() const noexcept {
        return table_status_;
    }
    [[nodiscard]] const HostActionTable &action_table() const noexcept {
        return table_;
    }
    [[nodiscard]] const activation::NativeHostActivationResult &host_state()
        const noexcept {
        return state_;
    }

private:
    const runtime_rom::Image *image_ = nullptr;
    std::uint32_t algorithm_id_ = 0;
    std::uint32_t catalog_index_ = activation::kDefaultAlgorithmCatalog;
    HostActionTable table_{};
    activation::NativeHostActivationResult state_{};
    HostActionStatus table_status_ = HostActionStatus::invalid_argument;
    HostMode mode_ = HostMode::unavailable;
    HostAction pending_action_ = HostAction::stop;
    activation::NativeHostTraceCursor pending_trace_{};
    bool completion_pending_ = false;
    bool ready_ = false;
};

const char *host_action_status_message(HostActionStatus status) noexcept;

}  // namespace h3000::sampler

#endif  // H3000_SAMPLER_HOST_ACTIONS_HPP
