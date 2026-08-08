#ifndef H3000_THREE_PEL_SCHEDULER_HPP
#define H3000_THREE_PEL_SCHEDULER_HPP

#include "tms32010/tms32010_core.hpp"

#include <array>
#include <cstdint>
#include <limits>

namespace h3000::scheduler {

enum class Status {
    ok,
    invalid_argument,
    uninitialized_program,
    bus_collision,
    signal_fault,
    core_fault,
    cycle_budget_exhausted,
    instruction_budget_exhausted,
};

// Explicit arbitration for simultaneous nominal-cycle PEL transactions.
// Construction remains strict unless the owner selects another policy.
enum class CollisionPolicy : std::uint8_t {
    strict,
    serialize_lowest_pel,
    serialize_highest_pel,
    serialize_round_robin,
    // Independent devices can transact on the same nominal cycle. Every ready
    // PEL executes on its architectural timeline and transactions commit in
    // stable PEL order. Same-device conflicting writes still trap atomically.
    coexecute_pel_order,
};

struct BusIntent {
    int pel = -1;
    bool write = false;
    int port = -1;
    std::uint16_t data_address = 0;
    std::uint16_t value = 0;
};

struct BoundaryResult {
    std::uint64_t cycle = 0;
    std::uint8_t stepped_mask = 0;
    std::uint8_t interrupt_mask = 0;
    std::uint8_t intent_count = 0;
    std::array<BusIntent, 3> intents{};
};

class CollisionObserver {
public:
    virtual ~CollisionObserver() = default;
    virtual void on_serialized_collision(
        const BoundaryResult &preview,
        int selected_pel) noexcept = 0;
};

struct RunResult {
    std::uint64_t start_cycle = 0;
    std::uint64_t end_cycle = 0;
    std::uint64_t boundaries = 0;
    std::array<std::uint64_t, 3> instructions{};
};

class SignalSource {
public:
    virtual ~SignalSource() = default;

    // BIO is one fan-out board signal, but a transition can be sampled on an
    // adjacent instruction boundary at different PEL pins.  The provider
    // owns that explicit sampling model. INT is independently synchronized.
    virtual bool bio(
        std::uint64_t cycle,
        int pel,
        bool &high) noexcept = 0;
    virtual bool interrupt(
        std::uint64_t cycle,
        int pel,
        bool &high) noexcept = 0;
};

class ThreePELScheduler {
public:
    explicit ThreePELScheduler(
        const std::array<tms32010::Core *, 3> &cores,
        SignalSource *signals = nullptr,
        CollisionPolicy collision_policy = CollisionPolicy::strict) noexcept;

    void set_signal_source(SignalSource *signals) noexcept;

    // Rebind a copied scheduler to copied core/signal owners without resetting
    // its recovered timeline or diagnostics. This is a safe-point operation;
    // invalid/non-distinct core pointers are rejected transactionally.
    bool rebind(
        const std::array<tms32010::Core *, 3> &cores,
        SignalSource *signals) noexcept;

    // Safe-point policy hook. It never changes the default strict policy.
    // The observer is borrowed and must outlive all subsequent scheduler use.
    bool set_collision_policy(
        CollisionPolicy policy,
        CollisionObserver *observer = nullptr) noexcept;

    Status step_boundary(
        BoundaryResult &result,
        std::uint8_t active_mask = 0x07U) noexcept;

    Status run_until(
        const std::array<std::uint16_t, 3> &stop_pcs,
        std::uint64_t max_global_cycles,
        std::uint64_t max_instructions,
        RunResult &result) noexcept;

    [[nodiscard]] Status last_status() const noexcept { return last_status_; }
    [[nodiscard]] int fault_pel() const noexcept { return fault_pel_; }
    [[nodiscard]] tms32010::Status core_status() const noexcept {
        return core_status_;
    }
    [[nodiscard]] const BoundaryResult &last_boundary() const noexcept {
        return last_boundary_;
    }

private:
    std::array<tms32010::Core *, 3> cores_{};
    SignalSource *signals_ = nullptr;
    bool valid_ = false;
    bool timeline_known_ = false;
    std::uint64_t last_boundary_cycle_ = 0;
    Status last_status_ = Status::invalid_argument;
    int fault_pel_ = -1;
    tms32010::Status core_status_ = tms32010::Status::ok;
    BoundaryResult last_boundary_{};
    CollisionPolicy collision_policy_ = CollisionPolicy::strict;
    CollisionObserver *collision_observer_ = nullptr;
    std::uint8_t round_robin_next_pel_ = 0;

    Status fail(Status status, int pel = -1) noexcept;
    bool apply_signals(std::uint64_t cycle, std::uint8_t ready_mask) noexcept;
    static std::uint8_t instruction_span(std::uint16_t word) noexcept;
    static bool collision(const BoundaryResult &result) noexcept;
    static bool different_device_collision(
        const BoundaryResult &result) noexcept;
    int serialized_collision_pel(const BoundaryResult &result) noexcept;
};

const char *status_message(Status status) noexcept;

}  // namespace h3000::scheduler

#endif  // H3000_THREE_PEL_SCHEDULER_HPP
