#ifndef H3000_TMS32010_CORE_HPP
#define H3000_TMS32010_CORE_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace h3000::tms32010 {

inline constexpr std::size_t kProgramWords = 0x1000;
inline constexpr std::size_t kDataWords = 0x0090;

enum class Status : std::uint8_t {
    ok,
    invalid_argument,
    uninitialized_program,
    illegal_instruction,
    data_address_fault,
    stack_underflow,
    port_fault,
};

struct State {
    std::uint16_t pc = 0;
    std::uint32_t acc = 0;
    std::uint32_t p = 0;
    std::uint16_t t = 0;
    std::uint16_t ar0 = 0;
    std::uint16_t ar1 = 0;
    std::uint8_t arp = 0;
    std::uint8_t dp = 0;
    bool ov = false;
    bool ovm = false;
    bool intm = true;
    std::array<std::uint16_t, 4> stack{};
    std::uint8_t stack_size = 0;
};

// Side-effect-free description of the I/O instruction at the current PC.
// data_address is the physical on-chip Data RAM cell after the C10's page-1
// alias decode, not merely the eight-bit logical operand encoded by the ROM.
struct IOPreview {
    bool write = false;
    int port = -1;
    std::uint16_t data_address = 0;
    std::uint16_t value = 0;
};

class PortBus {
public:
    virtual ~PortBus() = default;

    virtual bool read(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept = 0;

    virtual bool write(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address,
        std::uint16_t value) noexcept = 0;
};

class Core {
public:
    Core() noexcept = default;

    void configure(int pel, PortBus *ports) noexcept;
    void clear_program() noexcept;
    Status load_program(
        std::uint16_t origin,
        const std::uint16_t *words,
        std::size_t word_count,
        bool overwrite = true) noexcept;
    // Board profiles can mark a mapped program-memory range read-only after
    // loading it. TBLW still consumes its normal three cycles and drives the
    // external write transaction, but a read-only device (for example the
    // H3000 lower-half boot PROM) ignores the write electrically.
    Status set_program_read_only(
        std::uint16_t origin,
        std::size_t word_count,
        bool read_only = true) noexcept;

    void reset(
        const State &state,
        const std::array<std::uint16_t, kDataWords> &data = {},
        std::uint64_t cycle_origin = 0U) noexcept;

    void set_bio(bool high) noexcept;
    void set_interrupt(bool high) noexcept;
    [[nodiscard]] bool interrupt_ready() const noexcept;
    Status service_interrupt() noexcept;
    Status step() noexcept;

    [[nodiscard]] const State &state() const noexcept { return state_; }
    [[nodiscard]] State &state() noexcept { return state_; }
    [[nodiscard]] const std::array<std::uint16_t, kDataWords> &data() const noexcept {
        return data_;
    }
    [[nodiscard]] std::array<std::uint16_t, kDataWords> &data() noexcept {
        return data_;
    }
    [[nodiscard]] std::uint64_t cycles() const noexcept { return cycles_; }
    void set_cycles(std::uint64_t cycles) noexcept { cycles_ = cycles; }
    [[nodiscard]] std::uint64_t instructions() const noexcept {
        return instructions_;
    }
    [[nodiscard]] Status last_status() const noexcept { return last_status_; }
    [[nodiscard]] bool program_initialized(std::uint16_t address) const noexcept;
    [[nodiscard]] bool program_read_only(std::uint16_t address) const noexcept;
    [[nodiscard]] std::uint16_t program_word(std::uint16_t address) const noexcept;
    [[nodiscard]] bool program_fault_address_known() const noexcept {
        return program_fault_address_known_;
    }
    [[nodiscard]] std::uint16_t program_fault_address() const noexcept {
        return program_fault_address_;
    }
    [[nodiscard]] bool preview_next_io(IOPreview &preview) const noexcept;

private:
    struct OperandAddress {
        std::uint16_t logical = 0;
        std::uint16_t address = 0;
        int old_arp = -1;
    };

    std::array<std::uint16_t, kProgramWords> program_{};
    std::array<bool, kProgramWords> program_initialized_{};
    std::array<bool, kProgramWords> program_read_only_{};
    std::array<std::uint16_t, kDataWords> data_{};
    State state_{};
    PortBus *ports_ = nullptr;
    std::uint64_t cycles_ = 0;
    std::uint64_t instructions_ = 0;
    int pel_ = 0;
    bool bio_high_ = true;
    bool int_high_ = true;
    bool int_latched_ = false;
    bool interrupt_defer_ = false;
    std::uint16_t program_fault_address_ = 0;
    bool program_fault_address_known_ = false;
    Status last_status_ = Status::ok;

    Status fail(Status status) noexcept;
    bool fetch(std::uint16_t address, std::uint16_t &word) noexcept;
    std::uint16_t &ar(int index) noexcept;
    bool operand_address(std::uint8_t low, OperandAddress &result) noexcept;
    void finish_addressing(
        std::uint8_t low,
        int old_arp,
        bool suppress_post = false) noexcept;
    bool read_operand(std::uint8_t low, std::uint16_t &value) noexcept;
    bool write_operand(std::uint8_t low, std::uint16_t value) noexcept;
    bool write_data(std::uint16_t address, std::uint16_t value) noexcept;
    bool push(std::uint16_t value) noexcept;
    bool pop(std::uint16_t &value) noexcept;
    void use_table_stack_level() noexcept;
    void add(std::uint32_t value) noexcept;
    void subtract(std::uint32_t value) noexcept;
    void absolute() noexcept;
    [[nodiscard]] std::uint16_t status_word() const noexcept;
    void load_status(std::uint16_t value) noexcept;
};

const char *status_message(Status status) noexcept;

}  // namespace h3000::tms32010

#endif  // H3000_TMS32010_CORE_HPP
