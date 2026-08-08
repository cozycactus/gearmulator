#ifndef H3000_HOST_ACTIVATION_RESOLVER_HPP
#define H3000_HOST_ACTIVATION_RESOLVER_HPP

#include "rom/runtime_rom.hpp"

#include <cstdint>
#include <limits>

namespace h3000::activation {

inline constexpr std::uint32_t kDefaultAlgorithmCatalog =
    std::numeric_limits<std::uint32_t>::max();

enum class ResolveStatus {
    ok,
    algorithm_not_found,
    catalog_not_found,
    catalog_algorithm_mismatch,
    algorithm_header_not_found,
    algorithm_header_conflict,
    host_module_not_found,
    host_module_conflict,
    invalid_load_plan,
};

struct ResolvedInputs {
    const runtime_rom::AlgorithmInfo *algorithm = nullptr;
    const runtime_rom::CatalogProgram *catalog_program = nullptr;
    const runtime_rom::RuntimeRecord *catalog_record = nullptr;
    const runtime_rom::RuntimeRecord *host_module = nullptr;

    [[nodiscard]] const std::vector<std::uint8_t> *catalog_body() const noexcept {
        if (catalog_program != nullptr) {
            return &catalog_program->body;
        }
        return catalog_record == nullptr ? nullptr : &catalog_record->body;
    }
};

ResolveStatus resolve_activation_inputs(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    std::uint32_t catalog_index,
    ResolvedInputs &result) noexcept;

const char *resolve_status_message(ResolveStatus status) noexcept;

}  // namespace h3000::activation

#endif  // H3000_HOST_ACTIVATION_RESOLVER_HPP
