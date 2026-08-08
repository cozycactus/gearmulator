#include "host_activation_resolver.hpp"

#include <algorithm>
#include <array>
#include <cstddef>

namespace h3000::activation {
namespace {

const runtime_rom::AlgorithmInfo *find_algorithm(
    const runtime_rom::Image &image,
    std::uint32_t id) noexcept {
    const auto found = std::lower_bound(
        image.algorithms.begin(),
        image.algorithms.end(),
        id,
        [](const runtime_rom::AlgorithmInfo &algorithm, std::uint32_t value) {
            return algorithm.id < value;
        });
    return found != image.algorithms.end() && found->id == id ? &*found : nullptr;
}

ResolveStatus unique_record(
    const runtime_rom::Image &image,
    std::uint32_t record_id,
    std::uint32_t subtype,
    bool require_header,
    const runtime_rom::RuntimeRecord *&result,
    ResolveStatus missing,
    ResolveStatus conflict) noexcept {
    result = nullptr;
    for (const auto &record : image.records) {
        if (record.record_id != record_id || record.subtype != subtype ||
            record.pel_microcode ||
            (require_header &&
             (record.body.size() < 2U || record.body[1] != 1U))) {
            continue;
        }
        if (result == nullptr) {
            result = &record;
        } else if (result->body != record.body) {
            result = nullptr;
            return conflict;
        }
    }
    return result == nullptr ? missing : ResolveStatus::ok;
}

}  // namespace

ResolveStatus resolve_activation_inputs(
    const runtime_rom::Image &image,
    std::uint32_t algorithm_id,
    std::uint32_t catalog_index,
    ResolvedInputs &result) noexcept {
    result = {};
    const auto *algorithm = find_algorithm(image, algorithm_id);
    if (algorithm == nullptr) {
        return ResolveStatus::algorithm_not_found;
    }
    if (algorithm->microcode_loads.size() < 3U) {
        return ResolveStatus::invalid_load_plan;
    }
    std::array<std::uint32_t, 3> pel_loads{};
    for (const auto &load : algorithm->microcode_loads) {
        if (load.pel >= pel_loads.size()) {
            return ResolveStatus::invalid_load_plan;
        }
        ++pel_loads[load.pel];
    }
    if (pel_loads[0] != 1U || pel_loads[1] != 1U || pel_loads[2] == 0U) {
        return ResolveStatus::invalid_load_plan;
    }

    const runtime_rom::RuntimeRecord *header = nullptr;
    auto status = unique_record(
        image,
        algorithm->id,
        0U,
        true,
        header,
        ResolveStatus::algorithm_header_not_found,
        ResolveStatus::algorithm_header_conflict);
    if (status != ResolveStatus::ok) {
        return status;
    }
    if (header->body[0] != algorithm->family_id) {
        return ResolveStatus::algorithm_header_conflict;
    }

    const runtime_rom::CatalogProgram *catalog = nullptr;
    if (catalog_index != kDefaultAlgorithmCatalog) {
        if (catalog_index >= image.catalog_programs.size()) {
            return ResolveStatus::catalog_not_found;
        }
        catalog = &image.catalog_programs[catalog_index];
        if (catalog->algorithm_id != algorithm->family_id ||
            catalog->body.size() < 2U || catalog->body[0] != algorithm->family_id ||
            catalog->body[1] != 1U) {
            return ResolveStatus::catalog_algorithm_mismatch;
        }
    }

    const runtime_rom::RuntimeRecord *host = nullptr;
    status = unique_record(
        image,
        algorithm->id,
        1U,
        false,
        host,
        ResolveStatus::host_module_not_found,
        ResolveStatus::host_module_conflict);
    if (status == ResolveStatus::host_module_not_found &&
        algorithm->family_id != algorithm->id) {
        status = unique_record(
            image,
            algorithm->family_id,
            1U,
            false,
            host,
            ResolveStatus::host_module_not_found,
            ResolveStatus::host_module_conflict);
    }
    if (status != ResolveStatus::ok) {
        return status;
    }

    result.algorithm = algorithm;
    result.catalog_program = catalog;
    result.catalog_record = catalog == nullptr ? header : nullptr;
    result.host_module = host;
    return ResolveStatus::ok;
}

const char *resolve_status_message(ResolveStatus status) noexcept {
    switch (status) {
    case ResolveStatus::ok: return "ok";
    case ResolveStatus::algorithm_not_found: return "algorithm not found";
    case ResolveStatus::catalog_not_found: return "catalog program not found";
    case ResolveStatus::catalog_algorithm_mismatch: return "catalog/algorithm mismatch";
    case ResolveStatus::algorithm_header_not_found: return "algorithm header not found";
    case ResolveStatus::algorithm_header_conflict: return "conflicting algorithm headers";
    case ResolveStatus::host_module_not_found: return "host module not found";
    case ResolveStatus::host_module_conflict: return "conflicting host modules";
    case ResolveStatus::invalid_load_plan: return "invalid PEL load plan";
    }
    return "unknown activation resolve status";
}

}  // namespace h3000::activation
