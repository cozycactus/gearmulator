#include "rom_algorithm_loader.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace h3000::algorithm {
namespace {

constexpr std::uint16_t kProgramRamStart = 0x0800U;
constexpr std::uint16_t kProgramRamEnd = 0x0FFFU;
constexpr std::size_t kBootPROMMirrorWords = kProgramRamStart;

const runtime_rom::AlgorithmInfo *find_algorithm(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id) noexcept {
    const auto found = std::lower_bound(
        image.algorithms.begin(),
        image.algorithms.end(),
        algorithm_id,
        [](const runtime_rom::AlgorithmInfo &candidate, std::uint32_t id) {
            return candidate.id < id;
        });
    return found != image.algorithms.end() && found->id == algorithm_id
        ? &*found
        : nullptr;
}

std::uint32_t boot_accumulator(
    int pel,
    int selected_pel,
    std::uint16_t host_address) noexcept {
    if (pel == selected_pel) {
        // Matching boot code executes ZALS HostAddress before TBLW.
        return host_address;
    }
    // Non-matching code retains (HostAddress & $F000) - (selector << 12).
    const std::uint32_t page = host_address & 0xF000U;
    const std::uint32_t selector = static_cast<std::uint32_t>(pel + 1) << 12U;
    return page - selector;
}

}  // namespace

ROMAlgorithmLoader::ROMAlgorithmLoader() noexcept {
    for (std::size_t pel = 0; pel < cores_.size(); ++pel) {
        cores_[pel].configure(static_cast<int>(pel), nullptr);
    }
}

LoadStatus ROMAlgorithmLoader::fail(
    LoadStatus status,
    int pel,
    tms32010::Status core_status) noexcept {
    last_status_ = status;
    fault_pel_ = pel;
    core_status_ = core_status;
    return status;
}

LoadStatus ROMAlgorithmLoader::load(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    tms32010::PortBus *ports,
    bool cold_data,
    WritableProgramInit writable_program_init) noexcept {
    algorithm_ = nullptr;
    last_publication_ = {};
    fault_pel_ = -1;
    core_status_ = tms32010::Status::ok;
    if (ports == nullptr ||
        (writable_program_init != WritableProgramInit::trap_uninitialized &&
         writable_program_init != WritableProgramInit::deterministic_zero)) {
        return fail(LoadStatus::invalid_argument);
    }
    const auto *selected = find_algorithm(image, algorithm_id);
    if (selected == nullptr) {
        return fail(LoadStatus::algorithm_not_found);
    }
    if (selected->microcode_loads.size() < 3U) {
        return fail(LoadStatus::incomplete_load_plan);
    }

    std::array<bool, 3> pel_loaded{};
    for (std::size_t pel = 0; pel < cores_.size(); ++pel) {
        cores_[pel].configure(static_cast<int>(pel), ports);
        cores_[pel].clear_program();
        if (image.has_pel_boot_proms()) {
            std::array<std::uint16_t, kBootPROMMirrorWords> mirror{};
            const auto &prom = image.pel_boot_proms[pel];
            for (std::size_t address = 0; address < mirror.size(); ++address) {
                mirror[address] = prom[address % prom.size()];
            }
            const auto loaded = cores_[pel].load_program(0U, mirror.data(), mirror.size(), true);
            const auto protected_status = loaded == tms32010::Status::ok
                ? cores_[pel].set_program_read_only(0U, mirror.size())
                : loaded;
            if (protected_status != tms32010::Status::ok) {
                return fail(
                    LoadStatus::invalid_boot_prom,
                    static_cast<int>(pel),
                    protected_status);
            }
        }
        if (writable_program_init ==
            WritableProgramInit::deterministic_zero) {
            std::array<std::uint16_t,
                       kProgramRamEnd - kProgramRamStart + 1U>
                writable_program{};
            const auto initialized = cores_[pel].load_program(kProgramRamStart, writable_program.data(), writable_program.size(), true);
            if (initialized != tms32010::Status::ok) {
                return fail(
                    LoadStatus::core_load_fault,
                    static_cast<int>(pel),
                    initialized);
            }
        }
    }

    for (const auto &load : selected->microcode_loads) {
        if (load.pel >= cores_.size()) {
            return fail(LoadStatus::incomplete_load_plan);
        }
        const auto *microcode = image.microcode_image(load.image_index);
        if (microcode == nullptr) {
            return fail(LoadStatus::microcode_not_found, static_cast<int>(load.pel));
        }
        if (microcode->record_id != load.record_id ||
            microcode->subtype != load.subtype ||
            microcode->origin < kProgramRamStart ||
            microcode->origin > kProgramRamEnd || microcode->words.empty() ||
            microcode->words.size() != microcode->word_count ||
            microcode->words.size() >
                static_cast<std::size_t>(kProgramRamEnd - microcode->origin + 1U)) {
            return fail(LoadStatus::invalid_microcode, static_cast<int>(load.pel));
        }
        auto &core = cores_[load.pel];
        const auto core_result = core.load_program(
            microcode->origin,
            microcode->words.data(),
            microcode->words.size(),
            true);
        if (core_result != tms32010::Status::ok) {
            return fail(
                LoadStatus::core_load_fault,
                static_cast<int>(load.pel),
                core_result);
        }
        pel_loaded[load.pel] = true;

        const std::size_t final_offset = microcode->words.size() - 1U;
        const auto target = static_cast<std::uint16_t>(
            static_cast<std::size_t>(microcode->origin) + final_offset);
        const auto selected_pel = static_cast<int>(load.pel);
        last_publication_ = {
            load.image_index,
            static_cast<std::uint16_t>(
                (static_cast<unsigned>(selected_pel + 1) << 12U) | target),
            microcode->words.back(),
            target,
            selected_pel,
        };
    }
    if (std::find(pel_loaded.begin(), pel_loaded.end(), false) !=
        pel_loaded.end()) {
        return fail(LoadStatus::incomplete_load_plan);
    }

    for (std::size_t pel = 0; pel < cores_.size(); ++pel) {
        std::array<std::uint16_t, tms32010::kDataWords> data{};
        if (!cold_data) {
            data = cores_[pel].data();
        }
        data[0] = static_cast<std::uint16_t>(pel + 1U);
        data[1] = last_publication_.host_address;
        data[2] = last_publication_.host_data;
        tms32010::State state{};
        state.pc = kProgramRamStart;
        state.acc = boot_accumulator(
            static_cast<int>(pel),
            last_publication_.selected_pel,
            last_publication_.host_address);
        state.intm = true;
        // The recovered boot PROM proves a two-local-cycle difference at its
        // wait point, but the board-wide reset/release/BIO sampling phase is
        // still unmeasured.  Do not turn that reset-local observation into an
        // absolute payload timeline here; explicit signal policies own it.
        cores_[pel].reset(state, data);
    }

    algorithm_ = selected;
    last_status_ = LoadStatus::ok;
    return LoadStatus::ok;
}

const char *load_status_message(LoadStatus status) noexcept {
    switch (status) {
    case LoadStatus::ok: return "ok";
    case LoadStatus::invalid_argument: return "invalid loader argument";
    case LoadStatus::algorithm_not_found: return "algorithm id not found";
    case LoadStatus::incomplete_load_plan: return "algorithm load plan does not cover all three PELs";
    case LoadStatus::invalid_boot_prom: return "PEL boot PROM profile is invalid";
    case LoadStatus::microcode_not_found: return "load plan references a missing microcode image";
    case LoadStatus::invalid_microcode: return "microcode origin/payload/provenance is invalid";
    case LoadStatus::core_load_fault: return "TMS32010 program load failed";
    }
    return "unknown ROM algorithm loader status";
}

}  // namespace h3000::algorithm
