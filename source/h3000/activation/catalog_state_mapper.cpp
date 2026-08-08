#include "catalog_state_mapper.hpp"

namespace h3000::activation {
namespace {

constexpr std::uint16_t kSelectorBase = 0x10U;

std::size_t width_bytes(CatalogWidth width) noexcept {
    return width == CatalogWidth::big_endian_word ? 2U : 1U;
}

CatalogMapStatus validate_selector(
    std::span<const std::uint8_t> catalog_body,
    std::uint16_t selector,
    CatalogWidth width,
    std::size_t &offset) noexcept {
    if (width != CatalogWidth::unsigned_byte &&
        width != CatalogWidth::signed_byte &&
        width != CatalogWidth::big_endian_word) {
        return CatalogMapStatus::invalid_argument;
    }
    if (selector < kSelectorBase) {
        return CatalogMapStatus::selector_below_base;
    }
    offset = static_cast<std::size_t>(selector - kSelectorBase);
    const std::size_t bytes = width_bytes(width);
    if (offset > catalog_body.size() ||
        bytes > catalog_body.size() - offset) {
        return CatalogMapStatus::catalog_range;
    }
    return CatalogMapStatus::ok;
}

}  // namespace

CatalogMapStatus read_catalog_value(
    std::span<const std::uint8_t> catalog_body,
    std::uint16_t selector,
    CatalogWidth width,
    std::uint16_t &value) noexcept {
    std::size_t offset = 0;
    const auto status = validate_selector(catalog_body, selector, width, offset);
    if (status != CatalogMapStatus::ok) {
        return status;
    }
    if (width != CatalogWidth::big_endian_word) {
        const std::uint8_t byte = catalog_body[offset];
        value = width == CatalogWidth::unsigned_byte || (byte & 0x80U) == 0U
            ? static_cast<std::uint16_t>(byte)
            : static_cast<std::uint16_t>(0xFF00U | byte);
        return CatalogMapStatus::ok;
    }
    value = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(catalog_body[offset]) << 8U) |
        catalog_body[offset + 1U]);
    return CatalogMapStatus::ok;
}

CatalogMapResult map_catalog_initializer(
    std::span<const std::uint8_t> catalog_body,
    std::span<const std::uint8_t> inline_list,
    CatalogWidth width) {
    CatalogMapResult result;
    if (catalog_body.empty() ||
        (width != CatalogWidth::unsigned_byte &&
         width != CatalogWidth::signed_byte &&
         width != CatalogWidth::big_endian_word)) {
        result.status = CatalogMapStatus::invalid_argument;
        return result;
    }

    std::size_t cursor = 0;
    while (cursor < inline_list.size()) {
        const std::uint8_t selector = inline_list[cursor++];
        if (selector == 0U) {
            result.bytes_consumed = cursor;
            result.status = CatalogMapStatus::ok;
            return result;
        }
        if (cursor >= inline_list.size()) {
            result.bytes_consumed = cursor;
            result.status = CatalogMapStatus::unterminated_inline_list;
            return result;
        }
        const std::uint8_t destination_low = inline_list[cursor++];
        std::uint16_t value = 0;
        const auto status = read_catalog_value(
            catalog_body,
            selector,
            width,
            value);
        if (status != CatalogMapStatus::ok) {
            result.bytes_consumed = cursor;
            result.status = status;
            return result;
        }
        result.writes.push_back(CatalogWrite{
            selector,
            static_cast<std::size_t>(selector - kSelectorBase),
            static_cast<std::uint16_t>(0x7000U | destination_low),
            value,
            width,
        });
    }
    result.bytes_consumed = cursor;
    result.status = CatalogMapStatus::unterminated_inline_list;
    return result;
}

const char *catalog_map_status_message(CatalogMapStatus status) noexcept {
    switch (status) {
    case CatalogMapStatus::ok: return "ok";
    case CatalogMapStatus::invalid_argument: return "invalid catalog mapping argument";
    case CatalogMapStatus::selector_below_base: return "catalog selector below $10";
    case CatalogMapStatus::catalog_range: return "catalog selector outside body";
    case CatalogMapStatus::unterminated_inline_list: return "unterminated inline catalog list";
    }
    return "unknown catalog mapping status";
}

}  // namespace h3000::activation
