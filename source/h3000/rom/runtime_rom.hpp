#ifndef H3000_RUNTIME_ROM_HPP
#define H3000_RUNTIME_ROM_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace h3000::runtime_rom {

inline constexpr std::size_t kPelBootPROMWords = 32U;
using PelBootPROM = std::array<std::uint16_t, kPelBootPROMWords>;

enum class AlgorithmCapability : std::uint32_t {
    unresolved = 1,
    activation_required = 2,
    playable = 3,
};

struct AlgorithmMicrocodeLoad {
    std::uint32_t pel = 0;
    std::uint32_t record_id = 0;
    std::uint32_t subtype = 0;
    std::uint32_t image_index = UINT32_MAX;
};

struct AlgorithmInfo {
    std::uint32_t id = 0;
    std::uint32_t family_id = 0;
    std::string name;
    std::string source_rom;
    std::uint32_t source_offset = 0;
    std::string body_sha256;
    std::uint32_t header_record_count = 0;
    AlgorithmCapability capability = AlgorithmCapability::unresolved;
    std::vector<AlgorithmMicrocodeLoad> microcode_loads;
};

struct RawProgramRecord {
    std::uint32_t number = 0;
    std::uint32_t algorithm_id = 0;
    std::string name;
    std::string source_rom;
    std::uint32_t source_offset = 0;
    std::string body_sha256;
    std::uint32_t record_id = 0;
    std::uint32_t subtype = 0;
    // Runtime-only bytes copied from the caller-supplied ROM. They are needed
    // by the host activation interpreter and are never exposed as a compiled
    // preset table or serialized by the public inventory API.
    std::vector<std::uint8_t> body;
};

struct CatalogProgram {
    std::uint32_t number = 0;
    std::uint32_t algorithm_id = 0;
    std::string algorithm_name;
    std::string name;
    std::string source_rom;
    std::uint32_t source_offset = 0;
    std::string body_sha256;
    std::uint32_t playable_preset = UINT32_MAX;
    std::vector<std::uint8_t> body;
};

struct MicrocodeRecord {
    std::uint32_t record_id = 0;
    std::uint32_t subtype = 0;
    std::uint32_t source_offset = 0;
    std::uint32_t word_count = 0;
    std::uint32_t image_index = UINT32_MAX;
    std::string source_rom;
    std::string payload_sha256;
};

struct MicrocodeImage {
    std::uint32_t record_id = 0;
    std::uint32_t subtype = 0;
    std::uint32_t source_offset = 0;
    std::uint16_t origin = 0;
    std::uint32_t word_count = 0;
    std::uint32_t occurrence_count = 0;
    std::string source_rom;
    std::string payload_sha256;
    std::vector<std::uint16_t> words;
};

struct RuntimeRecord {
    std::uint32_t rom_slot = 0;
    std::uint32_t physical_bank = 0;
    std::uint32_t logical_offset = 0;
    std::uint32_t raw_body_offset = 0;
    std::uint16_t body_cpu_address = 0;
    std::uint32_t record_id = 0;
    std::uint32_t subtype = 0;
    std::uint32_t flags = 0;
    bool pel_microcode = false;
    std::vector<std::uint8_t> body;
};

struct PresetState {
    std::string key;
    std::string display_name;
    std::string source_rom;
    std::uint32_t source_offset = 0;
    std::string body_sha256;
    std::array<std::uint16_t, 12> pel0_minus{};
    std::array<std::uint16_t, 12> pel0_plus{};
    std::uint16_t pel0_d40 = 0;
    std::array<std::uint16_t, 12> pel1_coeff{};
    std::array<std::uint16_t, 3> pel1_control{};
    std::array<std::uint16_t, 4> pel2_bias{};
    std::array<std::uint16_t, 12> pel2_taps{};
    std::uint16_t pel2_d40 = 0;
};

struct Image {
    // Optional exact caller-owned Upgrade ROM1 system image. It is present
    // when parse_upgrade_rom_set() is used and absent for the legacy
    // catalog-only ROM2-ROM5 parser.
    std::vector<std::uint8_t> system_rom;
    // Exact caller-owned Upgrade ROM2-ROM5 images retained only in this
    // in-memory runtime object. Native host activation needs the non-catalog
    // modules and their original bank placement.
    std::array<std::vector<std::uint8_t>, 4> upgrade_roms;
    // Optional exact caller-owned canonical PEL boot PROM images. The H3000
    // board mirrors each 32-word device through Program Space $000-$7FF.
    // These are populated only by parse_upgrade_rom_bundle(); no boot payload
    // is compiled into the runtime.
    std::array<PelBootPROM, 3> pel_boot_proms{};
    bool pel_boot_proms_available = false;
    std::array<std::vector<std::uint16_t>, 3> programs;
    std::array<std::uint16_t, 3> entries{};
    std::vector<PresetState> presets;
    std::vector<AlgorithmInfo> algorithms;
    std::vector<RawProgramRecord> raw_programs;
    std::vector<CatalogProgram> catalog_programs;
    std::vector<MicrocodeRecord> microcode_records;
    std::vector<MicrocodeImage> microcode_images;
    std::vector<RuntimeRecord> records;
    std::string catalog_sha256;

    const MicrocodeImage *microcode_image(std::uint32_t index) const noexcept {
        return index < microcode_images.size() ? &microcode_images[index] : nullptr;
    }
    [[nodiscard]] bool has_pel_boot_proms() const noexcept {
        return pel_boot_proms_available;
    }
};

struct Bytes {
    const std::uint8_t *data = nullptr;
    std::size_t size = 0;
};

enum class ParseError {
    none,
    invalid_format,
    identity_mismatch,
    out_of_memory,
};

struct ParseResult {
    std::unique_ptr<Image> image;
    ParseError error = ParseError::none;
    std::uint32_t error_slot = UINT32_MAX;
};

/*
 * Parse the known H3500 Upgrade ROM2-ROM5 set as one transaction. No ROM
 * bytes or ROM-derived program/preset tables are compiled into this target.
 */
ParseResult parse_upgrade_profile(const std::array<Bytes, 4> &roms) noexcept;

/*
 * Parse the complete user-supplied Upgrade ROM1-ROM5 set. ROM1 supplies the
 * 6809 system ABI required by algorithm activation; ROM2-ROM5 supply all
 * catalog, host-module, and PEL records.
 */
ParseResult parse_upgrade_rom_set(const std::array<Bytes, 5> &roms) noexcept;

/*
 * Parse one atomic user-supplied execution bundle: Upgrade ROM1-ROM5 plus the
 * three canonical 64-byte PEL1/PEL2/PEL3 boot PROM images. The boot images are
 * validated by their decoded loader routine and physical selectors, not by
 * embedded firmware bytes or hashes. Boot parse error slots are 5, 6 and 7.
 */
ParseResult parse_upgrade_rom_bundle(
    const std::array<Bytes, 5> &roms,
    const std::array<Bytes, 3> &pel_boot_proms) noexcept;

}  // namespace h3000::runtime_rom

#endif  // H3000_RUNTIME_ROM_HPP
