#ifndef H3000_CATALOG_STATE_MAPPER_HPP
#define H3000_CATALOG_STATE_MAPPER_HPP

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace h3000::activation {

enum class CatalogWidth : std::uint8_t {
    unsigned_byte,
    signed_byte,
    big_endian_word,
};

enum class CatalogMapStatus {
    ok,
    invalid_argument,
    selector_below_base,
    catalog_range,
    unterminated_inline_list,
};

struct CatalogWrite {
    std::uint8_t selector = 0;
    std::size_t catalog_offset = 0;
    std::uint16_t destination = 0;
    std::uint16_t value = 0;
    CatalogWidth width = CatalogWidth::signed_byte;
};

struct CatalogMapResult {
    CatalogMapStatus status = CatalogMapStatus::invalid_argument;
    std::size_t bytes_consumed = 0;
    std::vector<CatalogWrite> writes;
};

// FE04/FE06/FE08 consume inline (selector, destination-low) pairs until a
// single zero selector. Selectors address the caller-supplied catalog body
// relative to $10; destinations are processor SRAM words at $7000|low.
CatalogMapResult map_catalog_initializer(
    std::span<const std::uint8_t> catalog_body,
    std::span<const std::uint8_t> inline_list,
    CatalogWidth width);

// Direct FC7C/FC7E catalog getters. FC7C uses unsigned_byte and returns its
// value in the low eight bits; FE04 uses the distinct signed_byte mode.
CatalogMapStatus read_catalog_value(
    std::span<const std::uint8_t> catalog_body,
    std::uint16_t selector,
    CatalogWidth width,
    std::uint16_t &value) noexcept;

const char *catalog_map_status_message(CatalogMapStatus status) noexcept;

}  // namespace h3000::activation

#endif  // H3000_CATALOG_STATE_MAPPER_HPP
