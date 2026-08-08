#ifndef H3000_ROM_ALGORITHM_LOADER_HPP
#define H3000_ROM_ALGORITHM_LOADER_HPP

#include "runtime_rom.hpp"
#include "tms32010/tms32010_core.hpp"

#include <array>
#include <cstdint>

namespace h3000::algorithm {

enum class LoadStatus {
    ok,
    invalid_argument,
    algorithm_not_found,
    incomplete_load_plan,
    invalid_boot_prom,
    microcode_not_found,
    invalid_microcode,
    core_load_fault,
};

// Writable TMS32010 Program RAM has no ROM-derived power-on contents. Strict
// reverse-engineering paths leave uncovered words unknown so a first fetch or
// TBLR traps. The realtime app can instead request a deterministic device
// model before applying the exact ordered ROM overlays.
enum class WritableProgramInit : std::uint8_t {
    trap_uninitialized,
    deterministic_zero,
};

struct BootPublication {
    std::uint32_t image_index = UINT32_MAX;
    std::uint16_t host_address = 0;
    std::uint16_t host_data = 0;
    std::uint16_t target = 0;
    int selected_pel = -1;
};

// Applies the exact ordered FD30 load plan recovered from the user-provided
// ROMs. The post-load register/data state is the decoded behavior of the
// recovered 32-word boot PROM: no boot PROM bytes are compiled into the app.
class ROMAlgorithmLoader {
public:
    ROMAlgorithmLoader() noexcept;

    LoadStatus load(
        const runtime_rom::Image &image,
        std::uint32_t algorithm_id,
        tms32010::PortBus *ports,
        bool cold_data = true,
        WritableProgramInit writable_program_init =
            WritableProgramInit::trap_uninitialized) noexcept;

    [[nodiscard]] std::array<tms32010::Core, 3> &cores() noexcept {
        return cores_;
    }
    [[nodiscard]] const std::array<tms32010::Core, 3> &cores() const noexcept {
        return cores_;
    }
    [[nodiscard]] const runtime_rom::AlgorithmInfo *algorithm() const noexcept {
        return algorithm_;
    }
    [[nodiscard]] const BootPublication &last_publication() const noexcept {
        return last_publication_;
    }
    [[nodiscard]] LoadStatus last_status() const noexcept {
        return last_status_;
    }
    [[nodiscard]] int fault_pel() const noexcept { return fault_pel_; }
    [[nodiscard]] tms32010::Status core_status() const noexcept {
        return core_status_;
    }

private:
    std::array<tms32010::Core, 3> cores_{};
    const runtime_rom::AlgorithmInfo *algorithm_ = nullptr;
    BootPublication last_publication_{};
    LoadStatus last_status_ = LoadStatus::ok;
    int fault_pel_ = -1;
    tms32010::Status core_status_ = tms32010::Status::ok;

    LoadStatus fail(
        LoadStatus status,
        int pel = -1,
        tms32010::Status core_status = tms32010::Status::ok) noexcept;
};

const char *load_status_message(LoadStatus status) noexcept;

}  // namespace h3000::algorithm

#endif  // H3000_ROM_ALGORITHM_LOADER_HPP
