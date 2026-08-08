#ifndef H3000_PHYSICAL_BUS_HPP
#define H3000_PHYSICAL_BUS_HPP

#include "h3000_frequency_synth.hpp"
#include "tms32010/tms32010_core.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace h3000::hardware {

inline constexpr std::uint16_t kPelFirqStatusMask = 0x0002U;
inline constexpr std::uint16_t kFlagStatusMask = 0x7721U;

enum class BusFault {
    ok,
    invalid_configuration,
    invalid_context,
    cycle_regression,
    unknown_mailbox,
    unknown_host_address,
    unknown_host_data,
    unknown_status_latch,
    external_status_conflict,
    external_io_fault,
    delay_address_fault,
    unknown_delay_word,
    delay_write_pending,
    unsupported_control,
};

// Expansion-memory identity is intentionally a caller-selected boundary.
// The strict default preserves every observed 13-bit raw page as a distinct
// software-visible page and traps when the preallocated pool is exhausted.
// The realtime preview may instead model the documented base 64K words plus
// a power-of-two circular expansion window: raw page zero remains the onboard
// page, while the observed bit-12 expansion window 0x1000..0x1FFF folds onto
// the fitted expansion capacity. Other raw identities still trap.
enum class DelayPagePolicy : std::uint8_t {
    strict_sparse,
    base_plus_circular_expansion,
};

enum class ControlAction : std::uint8_t {
    write_delay_page = 0,
    write_fsyn = 1,
    unknown_q2 = 2,
    unknown_q3 = 3,
    write_flags = 4,
    reset_fasthand = 5,
    set_pel_firq = 6,
    unknown_q7 = 7,
};

struct DACWrite {
    std::uint64_t cycle = 0;
    int pel = 0;
    int port = 0;
    std::uint16_t data_address = 0;
    std::uint16_t value = 0;
};

struct ControlWrite {
    std::uint64_t cycle = 0;
    int pel = 0;
    ControlAction action = ControlAction::write_delay_page;
    std::uint16_t value = 0;
};

class ExternalIO {
public:
    virtual ~ExternalIO() = default;

    // Return only status bits not owned by U83 or the U216 PEL-FIRQ latch.
    virtual bool read_status(
        std::uint64_t cycle,
        int pel,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept = 0;

    virtual bool read_adc(
        std::uint64_t cycle,
        int pel,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept = 0;

    virtual bool write_fsyn(const ControlWrite &event) noexcept = 0;
    virtual void write_dac(const DACWrite &event) noexcept = 0;
};

// Digital PA0--PA7 model shared by all three PELs. It contains no inferred
// analogue transfer function: status and ADC samples enter through ExternalIO,
// while DAC writes leave as raw 16-bit codes.
class PhysicalBus final : public tms32010::PortBus {
public:
    explicit PhysicalBus(
        std::size_t delay_pages = 1,
        DelayPagePolicy delay_page_policy =
            DelayPagePolicy::strict_sparse);

    void set_external_io(ExternalIO *external) noexcept;
    void reset(bool clear_delay_contents = false) noexcept;
    // Safe-point operation for changing algorithms. It forgets sparse raw-page
    // identities as well as device state, so pages touched by an old program
    // cannot exhaust the fixed resident-page pool after repeated recalls.
    void reset_delay_mapping(bool clear_delay_contents = false) noexcept;
    void clear_delay(std::uint16_t value = 0) noexcept;

    bool initialize_mailboxes(
        const std::array<std::uint16_t, 3> &values) noexcept;
    void invalidate_mailboxes() noexcept;
    void publish_host_transport(
        std::uint16_t address,
        std::uint16_t data) noexcept;
    void invalidate_host_transport() noexcept;

    void initialize_flags(
        std::uint8_t known_mask,
        std::uint8_t value_mask) noexcept;
    void set_flag(std::uint8_t index, bool value) noexcept;
    void initialize_pel_firq(bool pending) noexcept;
    void initialize_frequency_synths(
        std::uint16_t left_divide_word,
        std::uint16_t right_divide_word) noexcept;
    void acknowledge_pel_firq() noexcept;
    void host_fasthand_access(bool ba0) noexcept;

    // Apply a host-observed PA write before the PEL scheduler starts. This
    // preserves ordered control/address effects without inventing a 6809-to-
    // TMS cycle ratio. PA4 commits immediately at this safe point.
    bool apply_host_safe_point_write(
        std::uint8_t port,
        std::uint16_t value) noexcept;

    bool read(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept override;
    bool write(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address,
        std::uint16_t value) noexcept override;

    [[nodiscard]] BusFault last_fault() const noexcept { return last_fault_; }
    [[nodiscard]] std::uint64_t transaction_count() const noexcept {
        return transactions_;
    }
    [[nodiscard]] std::size_t delay_pages() const noexcept {
        return delay_pages_;
    }
    [[nodiscard]] std::size_t mapped_delay_pages() const noexcept {
        return mapped_delay_pages_;
    }
    [[nodiscard]] DelayPagePolicy delay_page_policy() const noexcept {
        return delay_page_policy_;
    }
    [[nodiscard]] std::uint16_t delay_page() const noexcept {
        return delay_page_;
    }
    [[nodiscard]] std::uint16_t delay_address() const noexcept {
        return delay_address_;
    }
    [[nodiscard]] bool pel_firq_pending() const noexcept {
        return pel_firq_pending_;
    }
    [[nodiscard]] bool fasthand() const noexcept { return fasthand_; }
    [[nodiscard]] const FrequencySynthBank &frequency_synths() const noexcept {
        return frequency_synths_;
    }
    [[nodiscard]] std::uint8_t flag_values() const noexcept {
        return flag_values_;
    }
    [[nodiscard]] std::uint8_t flag_known() const noexcept {
        return flag_known_;
    }
    [[nodiscard]] const std::array<std::uint16_t, 3> &mailboxes() const noexcept {
        return mailboxes_;
    }
    [[nodiscard]] std::uint8_t mailbox_known() const noexcept {
        return mailbox_known_;
    }
    [[nodiscard]] const DACWrite &last_left_dac() const noexcept {
        return last_left_dac_;
    }
    [[nodiscard]] const DACWrite &last_right_dac() const noexcept {
        return last_right_dac_;
    }
    [[nodiscard]] std::uint64_t left_dac_writes() const noexcept {
        return left_dac_writes_;
    }
    [[nodiscard]] std::uint64_t right_dac_writes() const noexcept {
        return right_dac_writes_;
    }
    [[nodiscard]] const ControlWrite &last_control_write() const noexcept {
        return last_control_write_;
    }

    bool read_delay_word(
        std::uint16_t page,
        std::uint16_t address,
        std::uint16_t &value) const noexcept;
    bool write_delay_word(
        std::uint16_t page,
        std::uint16_t address,
        std::uint16_t value) noexcept;

private:
    static constexpr std::array<std::uint16_t, 8> kFlagStatusBits{
        0x0400U,
        0x0001U,
        0x0200U,
        0x0100U,
        0x2000U,
        0x0020U,
        0x4000U,
        0x1000U,
    };

    ExternalIO *external_ = nullptr;
    std::size_t delay_pages_ = 0;
    std::vector<std::uint16_t> delay_words_;
    std::vector<std::uint8_t> delay_known_;
    std::vector<std::uint8_t> delay_slot_mapped_;
    std::array<std::int16_t, 0x2000> delay_page_slots_{};
    std::size_t mapped_delay_pages_ = 0;
    DelayPagePolicy delay_page_policy_ = DelayPagePolicy::strict_sparse;
    std::uint16_t delay_page_ = 0;
    std::uint16_t delay_address_ = 0;
    bool delay_pending_ = false;
    std::uint16_t delay_pending_value_ = 0;
    std::uint64_t delay_commit_cycle_ = 0;

    std::array<std::uint16_t, 3> mailboxes_{};
    std::uint8_t mailbox_known_ = 0;
    std::uint16_t host_address_ = 0;
    std::uint16_t host_data_ = 0;
    bool host_address_known_ = false;
    bool host_data_known_ = false;
    std::uint8_t flag_values_ = 0;
    std::uint8_t flag_known_ = 0;
    bool pel_firq_pending_ = false;
    bool pel_firq_known_ = false;
    bool fasthand_ = false;
    FrequencySynthBank frequency_synths_{};

    bool timeline_known_ = false;
    std::uint64_t last_cycle_ = 0;
    std::uint64_t transactions_ = 0;
    BusFault last_fault_ = BusFault::ok;
    DACWrite last_left_dac_{};
    DACWrite last_right_dac_{};
    std::uint64_t left_dac_writes_ = 0;
    std::uint64_t right_dac_writes_ = 0;
    ControlWrite last_control_write_{};
    bool last_write_known_ = false;
    std::uint64_t last_write_cycle_ = 0;
    int last_write_port_ = -1;
    std::uint16_t last_write_data_address_ = 0;
    std::uint16_t last_write_value_ = 0;
    std::uint8_t last_write_pel_mask_ = 0;

    bool fail(BusFault fault) noexcept;
    bool validate_context(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address) noexcept;
    bool advance_to(std::uint64_t cycle) noexcept;
    bool ensure_delay_page(std::uint16_t page, std::size_t &slot) noexcept;
    bool delay_slot_for_read(
        std::uint16_t page,
        std::size_t &slot) const noexcept;
    bool delay_index(std::size_t &index) noexcept;
    bool write_control(
        std::uint64_t cycle,
        int pel,
        std::uint16_t value) noexcept;
    bool read_status(
        std::uint64_t cycle,
        int pel,
        std::uint16_t data_address,
        std::uint16_t &value) noexcept;
    [[nodiscard]] bool coalesce_identical_write(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address,
        std::uint16_t value) noexcept;
    void remember_write(
        std::uint64_t cycle,
        int pel,
        int port,
        std::uint16_t data_address,
        std::uint16_t value) noexcept;
};

const char *bus_fault_message(BusFault fault) noexcept;

}  // namespace h3000::hardware

#endif  // H3000_PHYSICAL_BUS_HPP
