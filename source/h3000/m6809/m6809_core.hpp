#ifndef H3000_M6809_CORE_HPP
#define H3000_M6809_CORE_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace h3000::m6809 {

inline constexpr std::size_t kMemoryBytes = 0x10000U;

inline constexpr std::uint8_t kCCEntire = 0x80U;
inline constexpr std::uint8_t kCCFIRQMask = 0x40U;
inline constexpr std::uint8_t kCCHalfCarry = 0x20U;
inline constexpr std::uint8_t kCCIRQMask = 0x10U;
inline constexpr std::uint8_t kCCNegative = 0x08U;
inline constexpr std::uint8_t kCCZero = 0x04U;
inline constexpr std::uint8_t kCCOverflow = 0x02U;
inline constexpr std::uint8_t kCCCarry = 0x01U;

enum class DeviceAccess : std::uint8_t {
    unhandled,
    handled,
    fault,
    pause,
};

enum class MemoryAccess : std::uint8_t {
    none,
    read,
    write,
};

enum class TimingPoint : std::uint8_t {
    data_access,
    instruction_complete,
};

// Absolute E/Q-bus timing for the instruction currently being executed.
// `e_offset` is one based: the data byte is sampled/committed on falling E at
// `instruction_start_e + e_offset`. Word transfers therefore report their
// high byte at total-1 and low byte at total. A device may use this callback
// to co-schedule independently clocked hardware before the byte is observed.
struct MemoryAccessTiming {
    std::uint64_t instruction = 0;
    std::uint64_t instruction_start_e = 0;
    std::uint64_t absolute_e = 0;
    std::uint16_t pc = 0;
    std::uint16_t opcode = 0;
    std::uint16_t address = 0;
    std::uint8_t instruction_e_cycles = 0;
    std::uint8_t e_offset = 0;
    std::uint8_t byte_ordinal = 0;
    std::uint8_t byte_count = 0;
    MemoryAccess access = MemoryAccess::none;
    TimingPoint point = TimingPoint::instruction_complete;
};

class MemoryDevice {
public:
    virtual ~MemoryDevice() = default;

    virtual DeviceAccess read(
        std::uint16_t address,
        std::uint8_t &value) noexcept = 0;
    virtual DeviceAccess write(
        std::uint16_t address,
        std::uint8_t value) noexcept = 0;

    // Timing is observational by default, preserving existing devices. A
    // fault or pause is surfaced through the same transactional rules as the
    // corresponding memory byte.
    virtual DeviceAccess synchronize(
        const MemoryAccessTiming &) noexcept {
        return DeviceAccess::unhandled;
    }
};

enum class MemoryStatus : std::uint8_t {
    ok,
    invalid_argument,
    range_error,
    device_fault,
    device_paused,
};

class Memory {
public:
    Memory() noexcept = default;

    void clear(std::uint8_t fill = 0) noexcept;
    MemoryStatus replace(const std::uint8_t *bytes, std::size_t size) noexcept;
    MemoryStatus load(
        std::uint16_t origin,
        const std::uint8_t *bytes,
        std::size_t size) noexcept;

    [[nodiscard]] std::uint8_t peek8(std::uint16_t address) const noexcept;
    [[nodiscard]] std::uint16_t peek16(std::uint16_t address) const noexcept;
    void poke8(std::uint16_t address, std::uint8_t value) noexcept;
    void poke16(std::uint16_t address, std::uint16_t value) noexcept;

    MemoryStatus read8(std::uint16_t address, std::uint8_t &value) noexcept;
    MemoryStatus read16(std::uint16_t address, std::uint16_t &value) noexcept;
    MemoryStatus write8(std::uint16_t address, std::uint8_t value) noexcept;
    MemoryStatus write16(std::uint16_t address, std::uint16_t value) noexcept;
    MemoryStatus synchronize(const MemoryAccessTiming &timing) noexcept;

    void set_device(MemoryDevice *device) noexcept { device_ = device; }
    [[nodiscard]] MemoryDevice *device() const noexcept { return device_; }
    [[nodiscard]] const std::array<std::uint8_t, kMemoryBytes> &backing()
        const noexcept {
        return data_;
    }
    [[nodiscard]] std::array<std::uint8_t, kMemoryBytes> &backing() noexcept {
        return data_;
    }
    [[nodiscard]] MemoryStatus last_status() const noexcept {
        return last_status_;
    }
    [[nodiscard]] std::uint16_t fault_address() const noexcept {
        return fault_address_;
    }
    [[nodiscard]] MemoryAccess fault_access() const noexcept {
        return fault_access_;
    }

private:
    std::array<std::uint8_t, kMemoryBytes> data_{};
    MemoryDevice *device_ = nullptr;
    MemoryStatus last_status_ = MemoryStatus::ok;
    std::uint16_t fault_address_ = 0;
    MemoryAccess fault_access_ = MemoryAccess::none;

    MemoryStatus finish(MemoryStatus status) noexcept;
    MemoryStatus fail_device(
        std::uint16_t address,
        MemoryAccess access) noexcept;
    MemoryStatus pause_device(
        std::uint16_t address,
        MemoryAccess access) noexcept;
};

struct State {
    std::uint8_t cc = 0;
    std::uint8_t a = 0;
    std::uint8_t b = 0;
    std::uint8_t dp = 0;
    std::uint16_t x = 0;
    std::uint16_t y = 0;
    std::uint16_t u = 0;
    std::uint16_t s = 0;
    std::uint16_t pc = 0;
};

enum class Status : std::uint8_t {
    ok,
    invalid_argument,
    unsupported_opcode,
    unsupported_indexed_mode,
    unsupported_register,
    register_width_mismatch,
    memory_fault,
    stack_fault,
    hook_fault,
    budget_exhausted,
    paused,
};

enum class HookResult : std::uint8_t {
    unhandled,
    handled,
    fault,
};

class Core;

class SubroutineHookBoundary {
public:
    virtual ~SubroutineHookBoundary() = default;
    virtual HookResult invoke(std::uint16_t target, Core &core) noexcept = 0;
};

struct StepResult {
    Status status = Status::ok;
    std::uint16_t pc = 0;
    std::uint16_t opcode = 0;
    const char *mnemonic = "";
    std::uint16_t next_pc = 0;
    std::uint16_t call_target = 0;
    bool has_call_target = false;
    bool hooked = false;
    std::uint8_t e_cycles = 0;
};

struct RunResult {
    Status status = Status::ok;
    std::uint16_t start_pc = 0;
    std::uint16_t stop_pc = 0;
    std::uint64_t instructions = 0;
    std::uint64_t e_cycles = 0;
    bool paused = false;
};

class Core {
public:
    explicit Core(
        Memory &memory,
        const State &state = {},
        SubroutineHookBoundary *hooks = nullptr) noexcept;

    void reset(const State &state = {}) noexcept;
    void set_hooks(SubroutineHookBoundary *hooks) noexcept { hooks_ = hooks; }
    [[nodiscard]] SubroutineHookBoundary *hooks() const noexcept {
        return hooks_;
    }

    Status step(StepResult *result = nullptr) noexcept;
    // `pause_requested` is sampled only between completed instructions. This
    // is used by ordered host/PEL coexecution: the MMIO operation that raised
    // U216 commits exactly once, then the caller services FIRQ before the next
    // 6809 instruction executes.
    RunResult run(
        std::uint16_t stop_pc,
        std::uint64_t max_instructions,
        const bool *pause_requested = nullptr) noexcept;
    RunResult call(
        std::uint16_t entry,
        std::uint16_t return_pc,
        std::uint64_t max_instructions,
        const bool *pause_requested = nullptr) noexcept;

    [[nodiscard]] const State &state() const noexcept { return state_; }
    [[nodiscard]] State &state() noexcept { return state_; }
    [[nodiscard]] Memory &memory() noexcept { return memory_; }
    [[nodiscard]] const Memory &memory() const noexcept { return memory_; }
    [[nodiscard]] std::uint16_t d() const noexcept;
    void set_d(std::uint16_t value) noexcept;
    [[nodiscard]] std::uint64_t instructions() const noexcept {
        return instructions_;
    }
    [[nodiscard]] std::uint64_t e_cycles() const noexcept {
        return e_cycles_;
    }
    [[nodiscard]] Status last_status() const noexcept { return last_status_; }
    [[nodiscard]] const StepResult &last_step() const noexcept {
        return last_step_;
    }
    [[nodiscard]] std::uint16_t fault_pc() const noexcept { return fault_pc_; }
    [[nodiscard]] std::uint16_t fault_opcode() const noexcept {
        return fault_opcode_;
    }
    [[nodiscard]] std::uint8_t fault_postbyte() const noexcept {
        return fault_postbyte_;
    }

private:
    enum class Stack : std::uint8_t {
        system,
        user,
    };

    struct RegisterValue {
        std::uint16_t value = 0;
        std::uint8_t width = 0;
    };

    Memory &memory_;
    State state_{};
    SubroutineHookBoundary *hooks_ = nullptr;
    std::uint64_t instructions_ = 0;
    std::uint64_t e_cycles_ = 0;
    Status last_status_ = Status::ok;
    StepResult last_step_{};
    std::uint16_t fault_pc_ = 0;
    std::uint16_t fault_opcode_ = 0;
    std::uint8_t fault_postbyte_ = 0;
    std::uint8_t current_indexed_postbyte_ = 0;
    std::uint8_t current_stack_mask_ = 0;
    bool current_branch_taken_ = false;
    bool current_rti_entire_state_ = false;

    Status fail(Status status, std::uint16_t pc, std::uint16_t opcode) noexcept;
    Status succeed(StepResult *result) noexcept;
    [[nodiscard]] std::uint8_t current_instruction_e_cycles() const noexcept;
    Status synchronize_access(
        std::uint16_t address,
        MemoryAccess access,
        std::uint8_t cycles_before_end,
        std::uint8_t byte_ordinal,
        std::uint8_t byte_count) noexcept;
    Status synchronize_instruction_complete() noexcept;
    Status fetch8(std::uint8_t &value) noexcept;
    Status fetch16(std::uint16_t &value) noexcept;
    Status read8(std::uint16_t address, std::uint8_t &value) noexcept;
    Status read16(std::uint16_t address, std::uint16_t &value) noexcept;
    Status write8(std::uint16_t address, std::uint8_t value) noexcept;
    Status write16(std::uint16_t address, std::uint16_t value) noexcept;
    void set_flag(std::uint8_t flag, bool enabled) noexcept;
    void set_nz8(std::uint8_t value) noexcept;
    void set_nz16(std::uint16_t value) noexcept;
    std::uint8_t add8(
        std::uint8_t left,
        std::uint8_t right,
        std::uint8_t carry_in = 0) noexcept;
    std::uint16_t add16(std::uint16_t left, std::uint16_t right) noexcept;
    std::uint8_t subtract8(std::uint8_t left, std::uint8_t right) noexcept;
    std::uint16_t subtract16(std::uint16_t left, std::uint16_t right) noexcept;
    void compare8(std::uint8_t left, std::uint8_t right) noexcept;
    Status logical_shift_right_memory(std::uint16_t address) noexcept;
    Status rotate_right_memory(std::uint16_t address) noexcept;
    Status rotate_left_memory(std::uint16_t address) noexcept;
    Status decrement_memory(std::uint16_t address) noexcept;
    Status increment_memory(std::uint16_t address) noexcept;
    std::uint16_t &stack_pointer(Stack stack) noexcept;
    Status push8(Stack stack, std::uint8_t value) noexcept;
    Status push16(Stack stack, std::uint16_t value) noexcept;
    Status pull8(Stack stack, std::uint8_t &value) noexcept;
    Status pull16(Stack stack, std::uint16_t &value) noexcept;
    Status push_mask(Stack stack, std::uint8_t mask) noexcept;
    Status pull_mask(Stack stack, std::uint8_t mask) noexcept;
    std::uint16_t &index_register(std::uint8_t selector) noexcept;
    Status indexed_address(std::uint16_t &address) noexcept;
    Status register_value(std::uint8_t code, RegisterValue &result) noexcept;
    Status set_register_value(
        std::uint8_t code,
        const RegisterValue &value) noexcept;
    Status branch8(bool condition) noexcept;
    [[nodiscard]] bool branch_condition(std::uint8_t opcode) const noexcept;
    Status call_target(std::uint16_t target) noexcept;
    Status step_prefix10(std::uint16_t pc, std::uint8_t opcode) noexcept;
};

const char *memory_status_message(MemoryStatus status) noexcept;
const char *status_message(Status status) noexcept;

}  // namespace h3000::m6809

#endif  // H3000_M6809_CORE_HPP
