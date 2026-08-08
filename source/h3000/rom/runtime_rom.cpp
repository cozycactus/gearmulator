#include "runtime_rom.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace h3000::runtime_rom {
namespace {

constexpr std::size_t kPhysicalRomBytes = 0x40000;
constexpr std::size_t kSystemRomBytes = 0x10000;
constexpr std::size_t kBankBytes = 0x4000;
constexpr std::size_t kLogicalBankBytes = kBankBytes - 8;
constexpr std::uint16_t kProgramLoadWord = 0x0800;
constexpr std::uint32_t kExpectedCatalogRecords = 52;
constexpr std::uint32_t kExpectedUniquePresets = 44;
constexpr std::uint32_t kExpectedAlgorithmHeaderRecords = 35;
constexpr std::uint32_t kExpectedAlgorithms = 23;
constexpr std::uint32_t kExpectedRawPrograms = 774;
constexpr std::uint32_t kExpectedResolvedPrograms = 758;
constexpr std::uint32_t kExpectedDuplicateProgramNumbers = 16;
constexpr std::uint32_t kExpectedMicrocodeRecords = 74;
constexpr std::uint32_t kExpectedMicrocodeImages = 52;
constexpr std::uint32_t kExpectedRuntimeRecords = 937;
constexpr std::uint32_t kExpectedPlayableCatalogPrograms = 50;
constexpr std::string_view kExpectedResolvedCatalogSha256 =
    "89ec5cc010b58385a024dd9539a7c5630f8d85ca231b5ac56bf5599353aef657";
constexpr std::string_view kExpectedSystemRomSha256 =
    "ae29a4a17b5923b91970ab9da912bb83788dab67d45e5cb284c426ec971a35bd";

constexpr std::array<std::uint8_t, 8> kBankPreamble{
    0xAA, 0x55, 0x00, 0x08, 0xF9, 0x00, 0x00, 0x00,
};

struct ProfileSlot {
    const char *filename;
    const char *sha256;
    std::size_t logical_banks;
};

constexpr std::array<ProfileSlot, 4> kProfileSlots{{
    {
        "H3000-Upgrade_ROM2.BIN",
        "6ca64e76adcb23aa102590fb0249f29e7d1d1d05be24019b31cae4dc1557e459",
        6,
    },
    {
        "H3000-Upgrade_ROM3.BIN",
        "95aef9fecc6cd6bbb853aad9d80c72c03936d568e064203cacaa909230247642",
        16,
    },
    {
        "H3000-Upgrade_ROM4.BIN",
        "3926e9c527c4006ce0ff432c5679aae7f331f9106c0be006cea06b37b3708d51",
        15,
    },
    {
        "H3000-Upgrade_ROM5.BIN",
        "04a58c1bb8f2acc9ee31908d986828bc72e45857dbe7adae5d5899248ff90fec",
        3,
    },
}};

constexpr std::array<std::uint16_t, 12> kConstantWords{
    0x002F, 0x000D, 0x0005, 0x0001, 0x0017, 0x0011,
    0x0025, 0x0029, 0x000B, 0x0007, 0x001F, 0x0013,
};

struct ParseFailure {
    ParseError error;
    std::uint32_t slot;
};

[[noreturn]] void fail(ParseError error, std::uint32_t slot = UINT32_MAX) {
    throw ParseFailure{error, slot};
}

std::uint32_t rotate_right(std::uint32_t value, unsigned amount) noexcept {
    return std::rotr(value, static_cast<int>(amount));
}

class Sha256 {
public:
    static std::array<std::uint8_t, 32> digest(
        std::span<const std::uint8_t> bytes) noexcept {
        Sha256 state;
        std::size_t offset = 0;
        while (bytes.size() - offset >= 64) {
            state.transform(bytes.data() + offset);
            offset += 64;
        }

        std::array<std::uint8_t, 128> tail{};
        const std::size_t remaining = bytes.size() - offset;
        if (remaining != 0) {
            std::memcpy(tail.data(), bytes.data() + offset, remaining);
        }
        tail[remaining] = 0x80;
        const std::size_t blocks = remaining < 56 ? 1 : 2;
        const std::uint64_t bit_length =
            static_cast<std::uint64_t>(bytes.size()) * 8U;
        const std::size_t length_offset = blocks * 64U - 8U;
        for (std::size_t byte = 0; byte < 8; ++byte) {
            tail[length_offset + byte] = static_cast<std::uint8_t>(
                bit_length >> (56U - static_cast<unsigned>(byte) * 8U));
        }
        for (std::size_t block = 0; block < blocks; ++block) {
            state.transform(tail.data() + block * 64U);
        }

        std::array<std::uint8_t, 32> result{};
        for (std::size_t word = 0; word < state.hash_.size(); ++word) {
            for (std::size_t byte = 0; byte < 4; ++byte) {
                result[word * 4U + byte] = static_cast<std::uint8_t>(
                    state.hash_[word] >>
                    (24U - static_cast<unsigned>(byte) * 8U));
            }
        }
        return result;
    }

private:
    void transform(const std::uint8_t *block) noexcept {
        std::array<std::uint32_t, 64> words{};
        for (std::size_t index = 0; index < 16; ++index) {
            const std::size_t byte = index * 4U;
            words[index] =
                (static_cast<std::uint32_t>(block[byte]) << 24U) |
                (static_cast<std::uint32_t>(block[byte + 1U]) << 16U) |
                (static_cast<std::uint32_t>(block[byte + 2U]) << 8U) |
                static_cast<std::uint32_t>(block[byte + 3U]);
        }
        for (std::size_t index = 16; index < words.size(); ++index) {
            const std::uint32_t s0 =
                rotate_right(words[index - 15U], 7) ^
                rotate_right(words[index - 15U], 18) ^
                (words[index - 15U] >> 3U);
            const std::uint32_t s1 =
                rotate_right(words[index - 2U], 17) ^
                rotate_right(words[index - 2U], 19) ^
                (words[index - 2U] >> 10U);
            words[index] = words[index - 16U] + s0 + words[index - 7U] + s1;
        }

        std::uint32_t a = hash_[0];
        std::uint32_t b = hash_[1];
        std::uint32_t c = hash_[2];
        std::uint32_t d = hash_[3];
        std::uint32_t e = hash_[4];
        std::uint32_t f = hash_[5];
        std::uint32_t g = hash_[6];
        std::uint32_t h = hash_[7];
        for (std::size_t index = 0; index < words.size(); ++index) {
            const std::uint32_t sum1 =
                rotate_right(e, 6) ^ rotate_right(e, 11) ^ rotate_right(e, 25);
            const std::uint32_t choose = (e & f) ^ (~e & g);
            const std::uint32_t temporary1 =
                h + sum1 + choose + kRoundConstants[index] + words[index];
            const std::uint32_t sum0 =
                rotate_right(a, 2) ^ rotate_right(a, 13) ^ rotate_right(a, 22);
            const std::uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temporary2 = sum0 + majority;
            h = g;
            g = f;
            f = e;
            e = d + temporary1;
            d = c;
            c = b;
            b = a;
            a = temporary1 + temporary2;
        }
        hash_[0] += a;
        hash_[1] += b;
        hash_[2] += c;
        hash_[3] += d;
        hash_[4] += e;
        hash_[5] += f;
        hash_[6] += g;
        hash_[7] += h;
    }

    std::array<std::uint32_t, 8> hash_{
        0x6A09E667U, 0xBB67AE85U, 0x3C6EF372U, 0xA54FF53AU,
        0x510E527FU, 0x9B05688CU, 0x1F83D9ABU, 0x5BE0CD19U,
    };

    static constexpr std::array<std::uint32_t, 64> kRoundConstants{
        0x428A2F98U, 0x71374491U, 0xB5C0FBCFU, 0xE9B5DBA5U,
        0x3956C25BU, 0x59F111F1U, 0x923F82A4U, 0xAB1C5ED5U,
        0xD807AA98U, 0x12835B01U, 0x243185BEU, 0x550C7DC3U,
        0x72BE5D74U, 0x80DEB1FEU, 0x9BDC06A7U, 0xC19BF174U,
        0xE49B69C1U, 0xEFBE4786U, 0x0FC19DC6U, 0x240CA1CCU,
        0x2DE92C6FU, 0x4A7484AAU, 0x5CB0A9DCU, 0x76F988DAU,
        0x983E5152U, 0xA831C66DU, 0xB00327C8U, 0xBF597FC7U,
        0xC6E00BF3U, 0xD5A79147U, 0x06CA6351U, 0x14292967U,
        0x27B70A85U, 0x2E1B2138U, 0x4D2C6DFCU, 0x53380D13U,
        0x650A7354U, 0x766A0ABBU, 0x81C2C92EU, 0x92722C85U,
        0xA2BFE8A1U, 0xA81A664BU, 0xC24B8B70U, 0xC76C51A3U,
        0xD192E819U, 0xD6990624U, 0xF40E3585U, 0x106AA070U,
        0x19A4C116U, 0x1E376C08U, 0x2748774CU, 0x34B0BCB5U,
        0x391C0CB3U, 0x4ED8AA4AU, 0x5B9CCA4FU, 0x682E6FF3U,
        0x748F82EEU, 0x78A5636FU, 0x84C87814U, 0x8CC70208U,
        0x90BEFFFAU, 0xA4506CEBU, 0xBEF9A3F7U, 0xC67178F2U,
    };
};

std::string hex_sha256(std::span<const std::uint8_t> bytes) {
    constexpr char digits[] = "0123456789abcdef";
    const auto digest = Sha256::digest(bytes);
    std::string result(64, '0');
    for (std::size_t index = 0; index < digest.size(); ++index) {
        result[index * 2U] = digits[digest[index] >> 4U];
        result[index * 2U + 1U] = digits[digest[index] & 0x0FU];
    }
    return result;
}

std::uint16_t big_endian_word(const std::uint8_t *bytes) noexcept {
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(bytes[0]) << 8U) |
        static_cast<std::uint16_t>(bytes[1]));
}

struct RecordView {
    std::uint32_t offset;
    std::uint32_t physical_bank;
    std::uint32_t raw_body_offset;
    std::uint16_t body_cpu_address;
    std::uint8_t id;
    std::uint8_t subtype;
    std::uint8_t flags;
    std::span<const std::uint8_t> body;
};

struct ParsedRom {
    std::vector<std::uint8_t> logical;
    std::vector<std::uint32_t> physical_banks;
    std::vector<RecordView> records;
};

ParsedRom parse_physical_rom(Bytes raw, std::uint32_t slot) {
    if (raw.data == nullptr || raw.size != kPhysicalRomBytes) {
        fail(ParseError::invalid_format, slot);
    }
    const std::span<const std::uint8_t> physical(raw.data, raw.size);
    if (hex_sha256(physical) != kProfileSlots[slot].sha256) {
        fail(ParseError::identity_mismatch, slot);
    }

    std::size_t effective_size = raw.size;
    if (raw.size > 0x20000U &&
        std::equal(raw.data, raw.data + raw.size / 2U, raw.data + raw.size / 2U)) {
        effective_size = raw.size / 2U;
    }
    if (effective_size == 0 || effective_size % kBankBytes != 0) {
        fail(ParseError::invalid_format, slot);
    }

    ParsedRom result;
    result.logical.reserve(kProfileSlots[slot].logical_banks * kLogicalBankBytes);
    std::size_t banks = 0;
    for (std::size_t offset = 0; offset < effective_size; offset += kBankBytes) {
        if (!std::equal(
                kBankPreamble.begin(),
                kBankPreamble.end(),
                raw.data + offset)) {
            continue;
        }
        result.logical.insert(
            result.logical.end(),
            raw.data + offset + kBankPreamble.size(),
            raw.data + offset + kBankBytes);
        result.physical_banks.push_back(static_cast<std::uint32_t>(
            offset / kBankBytes));
        ++banks;
    }
    if (banks != kProfileSlots[slot].logical_banks) {
        fail(ParseError::invalid_format, slot);
    }

    std::size_t offset = 0;
    while (offset + 8U <= result.logical.size()) {
        const std::uint8_t id = result.logical[offset];
        const std::uint8_t subtype = result.logical[offset + 1U];
        const std::uint16_t length = big_endian_word(result.logical.data() + offset + 2U);
        const bool malformed =
            (id == 0xFFU && subtype == 0xFFU) || length < 8U ||
            static_cast<std::size_t>(length) > result.logical.size() - offset;
        if (malformed) {
            offset = (offset / kLogicalBankBytes + 1U) * kLogicalBankBytes;
            continue;
        }
        const std::size_t body_logical_offset = offset + 8U;
        const std::size_t logical_bank = body_logical_offset / kLogicalBankBytes;
        if (logical_bank >= result.physical_banks.size()) {
            fail(ParseError::invalid_format, slot);
        }
        const std::size_t body_within_bank =
            body_logical_offset % kLogicalBankBytes;
        const std::size_t body_cpu_address =
            kBankPreamble.size() + body_within_bank;
        const std::size_t raw_body_offset =
            static_cast<std::size_t>(result.physical_banks[logical_bank]) *
                kBankBytes +
            body_cpu_address;
        if (body_cpu_address > std::numeric_limits<std::uint16_t>::max() ||
            raw_body_offset > std::numeric_limits<std::uint32_t>::max()) {
            fail(ParseError::invalid_format, slot);
        }
        result.records.push_back(RecordView{
            static_cast<std::uint32_t>(offset),
            result.physical_banks[logical_bank],
            static_cast<std::uint32_t>(raw_body_offset),
            static_cast<std::uint16_t>(body_cpu_address),
            id,
            subtype,
            result.logical[offset + 4U],
            std::span<const std::uint8_t>(
                result.logical.data() + offset + 8U,
                static_cast<std::size_t>(length) - 8U),
        });
        offset += length;
    }
    if (result.records.empty()) {
        fail(ParseError::invalid_format, slot);
    }
    return result;
}

std::vector<RuntimeRecord> derive_runtime_records(
    const std::array<ParsedRom, 4> &roms) {
    std::vector<RuntimeRecord> result;
    result.reserve(kExpectedRuntimeRecords);
    for (std::size_t slot = 0; slot < roms.size(); ++slot) {
        for (const RecordView &record : roms[slot].records) {
            result.push_back(RuntimeRecord{
                static_cast<std::uint32_t>(slot + 2U),
                record.physical_bank,
                record.offset,
                record.raw_body_offset,
                record.body_cpu_address,
                record.id,
                record.subtype,
                record.flags,
                record.body.size() >= 4U &&
                    (record.body.size() - 2U) % 2U == 0U &&
                    big_endian_word(record.body.data()) == kProgramLoadWord,
                std::vector<std::uint8_t>(record.body.begin(), record.body.end()),
            });
        }
    }
    if (result.size() != kExpectedRuntimeRecords) {
        fail(ParseError::invalid_format);
    }
    return result;
}

const RecordView &required_record(
    const ParsedRom &rom,
    std::uint32_t offset,
    std::uint8_t id,
    std::uint8_t subtype,
    std::uint32_t slot) {
    const auto found = std::find_if(
        rom.records.begin(),
        rom.records.end(),
        [=](const RecordView &record) {
            return record.offset == offset && record.id == id &&
                record.subtype == subtype;
        });
    if (found == rom.records.end()) {
        fail(ParseError::invalid_format, slot);
    }
    return *found;
}

std::vector<std::uint16_t> extract_program(
    const RecordView &record,
    std::size_t expected_words,
    std::uint32_t slot) {
    if (record.body.size() != 2U + expected_words * 2U ||
        big_endian_word(record.body.data()) != kProgramLoadWord) {
        fail(ParseError::invalid_format, slot);
    }
    std::vector<std::uint16_t> result;
    result.reserve(expected_words);
    for (std::size_t offset = 2; offset < record.body.size(); offset += 2) {
        result.push_back(big_endian_word(record.body.data() + offset));
    }
    return result;
}

std::uint16_t derive_steady_entry(
    const std::vector<std::uint16_t> &program,
    std::size_t pel,
    std::uint32_t slot) {
    const std::uint16_t handshake = pel < 2U ? 0x4503U : 0x4504U;
    std::array<std::size_t, 2> matches{};
    std::size_t match_count = 0;
    for (std::size_t index = 0; index + 2U < program.size(); ++index) {
        if (program[index] == handshake && program[index + 1U] == 0x6881U &&
            program[index + 2U] == (pel < 2U ? 0x6603U : 0x6604U)) {
            if (match_count >= matches.size()) {
                fail(ParseError::invalid_format, slot);
            }
            matches[match_count++] = index;
        }
    }
    if (match_count != matches.size() ||
        matches[1] > std::numeric_limits<std::uint16_t>::max() - kProgramLoadWord) {
        fail(ParseError::invalid_format, slot);
    }
    return static_cast<std::uint16_t>(kProgramLoadWord + matches[1]);
}

bool is_algorithm_id(std::uint8_t value) noexcept {
    return (value >= 100U && value <= 112U) ||
        (value >= 114U && value <= 123U);
}

bool is_named_algorithm_body(std::span<const std::uint8_t> body) noexcept {
    return body.size() >= 17U && is_algorithm_id(body[0]) && body[1] == 1U;
}

bool is_algorithm_header(const RecordView &record) noexcept {
    return record.subtype == 0U && is_algorithm_id(record.id) &&
        is_named_algorithm_body(record.body);
}

bool is_pel_microcode(std::span<const std::uint8_t> body) noexcept {
    return body.size() >= 4U && (body.size() - 2U) % 2U == 0U &&
        big_endian_word(body.data()) == kProgramLoadWord;
}

AlgorithmCapability algorithm_capability(std::uint32_t algorithm_id) noexcept {
    return algorithm_id == 108U
        ? AlgorithmCapability::playable
        : AlgorithmCapability::activation_required;
}

struct ProgramWinner {
    std::uint32_t number;
    std::uint32_t source_offset;
};

/*
 * ROM3 contains two overlapping expansion catalogs. The synthetic superset
 * profile resolves those collisions using the recovered table precedence,
 * never by physical order. All offsets below are logical container offsets.
 */
constexpr std::array<ProgramWinner, kExpectedDuplicateProgramNumbers>
    kProgramWinners{{
        {269U, 0x3D41DU},
        {289U, 0x36247U},
        {290U, 0x3C217U},
        {366U, 0x33F98U},
        {370U, 0x349EBU},
        {373U, 0x352D1U},
        {380U, 0x351C8U},
        {384U, 0x326D2U},
        {385U, 0x35837U},
        {397U, 0x385E4U},
        {399U, 0x35AC2U},
        {418U, 0x31EAFU},
        {496U, 0x30A36U},
        {499U, 0x304F0U},
        {987U, 0x31633U},
        {988U, 0x3170CU},
    }};

constexpr std::uint32_t kMidiplexOffset = 0x309B3U;

struct AlgorithmLoadSpec {
    std::uint8_t algorithm_id;
    std::uint8_t pel;
    std::uint8_t record_id;
    std::uint8_t subtype;
};

/*
 * Ordered load plans recovered from each algorithm's 6809 activation path.
 * PEL numbers are zero-based here. Algorithms with a common PEL2 base retain
 * both loads in execution order, so overlays are not flattened or inferred.
 */
constexpr std::array<AlgorithmLoadSpec, 75> kAlgorithmLoadPlan{{
    {100U, 0U, 0x04U, 0x10U},
    {100U, 1U, 0x04U, 0x11U},
    {100U, 2U, 0x00U, 0x12U},
    {100U, 2U, 0x03U, 0x12U},
    {101U, 0U, 0x04U, 0x10U},
    {101U, 1U, 0x04U, 0x11U},
    {101U, 2U, 0x00U, 0x12U},
    {101U, 2U, 0x04U, 0x12U},
    {102U, 0U, 0x04U, 0x10U},
    {102U, 1U, 0x04U, 0x11U},
    {102U, 2U, 0x00U, 0x12U},
    {102U, 2U, 0x04U, 0x12U},
    {103U, 0U, 0x04U, 0x10U},
    {103U, 1U, 0x04U, 0x11U},
    {103U, 2U, 0x00U, 0x12U},
    {103U, 2U, 0x02U, 0x12U},
    {104U, 0U, 0x04U, 0x10U},
    {104U, 1U, 0x04U, 0x11U},
    {104U, 2U, 0x08U, 0x12U},
    {105U, 0U, 0x14U, 0x10U},
    {105U, 1U, 0x14U, 0x11U},
    {105U, 2U, 0x14U, 0x12U},
    {106U, 0U, 0x1EU, 0x10U},
    {106U, 1U, 0x1EU, 0x11U},
    {106U, 2U, 0x1EU, 0x12U},
    {107U, 0U, 0x28U, 0x10U},
    {107U, 1U, 0x28U, 0x11U},
    {107U, 2U, 0x28U, 0x12U},
    {108U, 0U, 0x01U, 0x10U},
    {108U, 1U, 0x01U, 0x11U},
    {108U, 2U, 0x01U, 0x12U},
    {109U, 0U, 0x14U, 0x10U},
    {109U, 1U, 0x14U, 0x11U},
    {109U, 2U, 0x14U, 0x12U},
    {110U, 0U, 0x14U, 0x10U},
    {110U, 1U, 0x14U, 0x11U},
    {110U, 2U, 0x14U, 0x12U},
    {111U, 0U, 0x6FU, 0x10U},
    {111U, 1U, 0x6FU, 0x11U},
    {111U, 2U, 0x00U, 0x12U},
    {111U, 2U, 0x6FU, 0x12U},
    {112U, 0U, 0x70U, 0x10U},
    {112U, 1U, 0x70U, 0x11U},
    {112U, 2U, 0x00U, 0x12U},
    {112U, 2U, 0x70U, 0x12U},
    {114U, 0U, 0x72U, 0x10U},
    {114U, 1U, 0x72U, 0x11U},
    {114U, 2U, 0x72U, 0x12U},
    {115U, 0U, 0x73U, 0x10U},
    {115U, 1U, 0x73U, 0x11U},
    {115U, 2U, 0x73U, 0x12U},
    {116U, 0U, 0x74U, 0x10U},
    {116U, 1U, 0x74U, 0x11U},
    {116U, 2U, 0x74U, 0x12U},
    {117U, 0U, 0x75U, 0x10U},
    {117U, 1U, 0x75U, 0x11U},
    {117U, 2U, 0x75U, 0x12U},
    {118U, 0U, 0x76U, 0x10U},
    {118U, 1U, 0x76U, 0x11U},
    {118U, 2U, 0x76U, 0x12U},
    {119U, 0U, 0x77U, 0x10U},
    {119U, 1U, 0x77U, 0x11U},
    {119U, 2U, 0x77U, 0x12U},
    {120U, 0U, 0x78U, 0x10U},
    {120U, 1U, 0x78U, 0x11U},
    {120U, 2U, 0x78U, 0x12U},
    {121U, 0U, 0x78U, 0x10U},
    {121U, 1U, 0x78U, 0x11U},
    {121U, 2U, 0x78U, 0x12U},
    {122U, 0U, 0x7AU, 0x10U},
    {122U, 1U, 0x7AU, 0x11U},
    {122U, 2U, 0x7AU, 0x12U},
    {123U, 0U, 0x7AU, 0x13U},
    {123U, 1U, 0x7AU, 0x14U},
    {123U, 2U, 0x7AU, 0x15U},
}};

std::uint32_t public_program_number(
    std::uint32_t slot,
    const RecordView &record) {
    // ROM3 stores public program 798 in a 200-series physical record.
    if (slot == 1U && record.offset == kMidiplexOffset &&
        record.id == 200U && record.subtype == 198U) {
        return 798U;
    }
    switch (record.id) {
        case 200U:
            return 200U + record.subtype;
        case 201U:
            return 400U + record.subtype;
        case 202U:
            return 600U + record.subtype;
        case 203U:
            return 800U + record.subtype;
        default:
            if (slot == 1U && record.subtype == 0U &&
                record.id >= 150U && record.id <= 199U) {
                return record.id;
            }
            fail(ParseError::invalid_format, slot);
    }
}

struct CatalogRecord {
    int number;
    std::string name;
    std::string_view source_rom;
    std::uint32_t source_offset;
    std::uint8_t record_id;
    std::uint8_t subtype;
    std::span<const std::uint8_t> body;
    std::string body_sha256;
};

bool is_ultra_tap_body(std::span<const std::uint8_t> body) noexcept {
    return body.size() >= 0x90U && body[0] == 108U && body[1] == 1U;
}

int preset_number(
    std::uint32_t slot,
    std::uint8_t record_id,
    std::uint8_t subtype) {
    int base = -1;
    switch (slot) {
        case 0:
            base = record_id == 200U ? 200 : (record_id == 202U ? 600 : -1);
            break;
        case 1:
            if (record_id == 200U) {
                base = 200;
            } else if (record_id == 201U) {
                base = 400;
            } else if (record_id == 202U) {
                base = 600;
            }
            break;
        case 2:
            base = record_id == 201U ? 400 : (record_id == 202U ? 600 : -1);
            break;
        case 3:
            base = record_id == 200U ? 200 : -1;
            break;
        default:
            break;
    }
    if (base >= 0) {
        return base + subtype;
    }
    if (slot == 1U && subtype == 0U) {
        return record_id;
    }
    fail(ParseError::invalid_format, slot);
}

std::string catalog_name(std::span<const std::uint8_t> body) {
    std::string result(
        reinterpret_cast<const char *>(body.data() + 2U),
        reinterpret_cast<const char *>(body.data() + 17U));
    while (!result.empty() && (result.back() == ' ' || result.back() == '\0')) {
        result.pop_back();
    }
    return result;
}

std::vector<AlgorithmInfo> derive_algorithm_inventory(
    const std::array<ParsedRom, 4> &roms) {
    std::vector<AlgorithmInfo> result;
    std::uint32_t header_records = 0;
    for (std::uint32_t slot = 0; slot < roms.size(); ++slot) {
        for (const RecordView &record : roms[slot].records) {
            if (!is_algorithm_header(record)) {
                continue;
            }
            ++header_records;
            const std::uint32_t id = record.id;
            const std::uint32_t family_id = record.body[0];
            const std::string name = catalog_name(record.body);
            const std::string digest = hex_sha256(record.body);
            const auto found = std::find_if(
                result.begin(),
                result.end(),
                [id](const AlgorithmInfo &algorithm) {
                    return algorithm.id == id;
                });
            if (found == result.end()) {
                result.push_back(AlgorithmInfo{
                    id,
                    family_id,
                    name,
                    kProfileSlots[slot].filename,
                    record.offset,
                    digest,
                    1U,
                    algorithm_capability(id),
                    {},
                });
                continue;
            }
            if (found->family_id != family_id || found->name != name ||
                found->body_sha256 != digest) {
                fail(ParseError::invalid_format, slot);
            }
            ++found->header_record_count;
        }
    }
    std::sort(
        result.begin(),
        result.end(),
        [](const AlgorithmInfo &left, const AlgorithmInfo &right) {
            return left.id < right.id;
        });
    if (header_records != kExpectedAlgorithmHeaderRecords ||
        result.size() != kExpectedAlgorithms) {
        fail(ParseError::invalid_format);
    }
    std::uint32_t expected_id = 100U;
    for (const AlgorithmInfo &algorithm : result) {
        if (expected_id == 113U) {
            ++expected_id;
        }
        if (algorithm.id != expected_id) {
            fail(ParseError::invalid_format);
        }
        ++expected_id;
    }
    return result;
}

struct DecodedMicrocode {
    std::uint16_t origin;
    std::vector<std::uint16_t> words;
    std::string payload_sha256;
};

DecodedMicrocode decode_microcode(
    std::span<const std::uint8_t> body,
    std::uint32_t slot) {
    if (!is_pel_microcode(body)) {
        fail(ParseError::invalid_format, slot);
    }
    DecodedMicrocode result{big_endian_word(body.data()), {}, {}};
    result.words.reserve((body.size() - 2U) / 2U);
    std::vector<std::uint8_t> serialized;
    serialized.reserve(body.size() - 2U);
    for (std::size_t offset = 2U; offset < body.size(); offset += 2U) {
        const std::uint16_t word = big_endian_word(body.data() + offset);
        result.words.push_back(word);
        serialized.push_back(static_cast<std::uint8_t>(word >> 8U));
        serialized.push_back(static_cast<std::uint8_t>(word & 0xFFU));
    }
    if (!std::equal(serialized.begin(), serialized.end(), body.begin() + 2U)) {
        fail(ParseError::invalid_format, slot);
    }
    result.payload_sha256 = hex_sha256(serialized);
    if (result.payload_sha256 != hex_sha256(body.subspan(2U))) {
        fail(ParseError::invalid_format, slot);
    }
    return result;
}

void derive_microcode_inventory(
    const std::array<ParsedRom, 4> &roms,
    std::vector<MicrocodeRecord> &records,
    std::vector<MicrocodeImage> &images) {
    for (std::uint32_t slot = 0; slot < roms.size(); ++slot) {
        for (const RecordView &record : roms[slot].records) {
            if (!is_pel_microcode(record.body)) {
                continue;
            }
            DecodedMicrocode decoded = decode_microcode(record.body, slot);
            const std::uint32_t word_count =
                static_cast<std::uint32_t>(decoded.words.size());
            const auto found = std::find_if(
                images.begin(),
                images.end(),
                [&](const MicrocodeImage &image) {
                    return image.payload_sha256 == decoded.payload_sha256;
                });
            std::uint32_t image_index = 0;
            if (found == images.end()) {
                image_index = static_cast<std::uint32_t>(images.size());
                images.push_back(MicrocodeImage{
                    record.id,
                    record.subtype,
                    record.offset,
                    decoded.origin,
                    word_count,
                    1U,
                    kProfileSlots[slot].filename,
                    decoded.payload_sha256,
                    std::move(decoded.words),
                });
            } else {
                if (found->origin != decoded.origin ||
                    found->word_count != word_count ||
                    found->words != decoded.words) {
                    fail(ParseError::invalid_format, slot);
                }
                ++found->occurrence_count;
                image_index = static_cast<std::uint32_t>(
                    std::distance(images.begin(), found));
            }
            records.push_back(MicrocodeRecord{
                record.id,
                record.subtype,
                record.offset,
                word_count,
                image_index,
                kProfileSlots[slot].filename,
                decoded.payload_sha256,
            });
        }
    }
    if (records.size() != kExpectedMicrocodeRecords ||
        images.size() != kExpectedMicrocodeImages) {
        fail(ParseError::invalid_format);
    }
}

void link_algorithm_microcode(
    std::vector<AlgorithmInfo> &algorithms,
    const std::vector<MicrocodeImage> &images) {
    std::vector<bool> referenced(images.size(), false);
    for (const AlgorithmLoadSpec &spec : kAlgorithmLoadPlan) {
        const auto algorithm = std::find_if(
            algorithms.begin(),
            algorithms.end(),
            [&](const AlgorithmInfo &candidate) {
                return candidate.id == spec.algorithm_id;
            });
        const auto image = std::find_if(
            images.begin(),
            images.end(),
            [&](const MicrocodeImage &candidate) {
                return candidate.record_id == spec.record_id &&
                    candidate.subtype == spec.subtype;
            });
        if (algorithm == algorithms.end() || image == images.end() ||
            spec.pel >= 3U) {
            fail(ParseError::invalid_format);
        }
        const std::uint32_t image_index = static_cast<std::uint32_t>(
            std::distance(images.begin(), image));
        algorithm->microcode_loads.push_back(AlgorithmMicrocodeLoad{
            spec.pel,
            spec.record_id,
            spec.subtype,
            image_index,
        });
        referenced[image_index] = true;
    }
    if (std::find(referenced.begin(), referenced.end(), false) !=
        referenced.end()) {
        fail(ParseError::invalid_format);
    }
    for (const AlgorithmInfo &algorithm : algorithms) {
        std::array<std::uint32_t, 3> pel_loads{};
        for (const AlgorithmMicrocodeLoad &load : algorithm.microcode_loads) {
            ++pel_loads[load.pel];
        }
        if (pel_loads[0] != 1U || pel_loads[1] != 1U ||
            pel_loads[2] < 1U || pel_loads[2] > 2U) {
            fail(ParseError::invalid_format);
        }
    }
}

const AlgorithmInfo &required_algorithm(
    const std::vector<AlgorithmInfo> &algorithms,
    std::uint32_t id) {
    const auto found = std::lower_bound(
        algorithms.begin(),
        algorithms.end(),
        id,
        [](const AlgorithmInfo &algorithm, std::uint32_t value) {
            return algorithm.id < value;
        });
    if (found == algorithms.end() || found->id != id) {
        fail(ParseError::invalid_format);
    }
    return *found;
}

std::vector<RawProgramRecord> derive_raw_program_inventory(
    const std::array<ParsedRom, 4> &roms) {
    std::vector<RawProgramRecord> result;
    for (std::uint32_t slot = 0; slot < roms.size(); ++slot) {
        for (const RecordView &record : roms[slot].records) {
            if (!is_named_algorithm_body(record.body) ||
                is_algorithm_header(record)) {
                continue;
            }
            const std::uint32_t number = public_program_number(slot, record);
            if (number > 999U) {
                fail(ParseError::invalid_format, slot);
            }
            result.push_back(RawProgramRecord{
                number,
                record.body[0],
                catalog_name(record.body),
                kProfileSlots[slot].filename,
                record.offset,
                hex_sha256(record.body),
                record.id,
                record.subtype,
                std::vector<std::uint8_t>(record.body.begin(), record.body.end()),
            });
        }
    }
    if (result.size() != kExpectedRawPrograms) {
        fail(ParseError::invalid_format);
    }
    const auto midiplex = std::find_if(
        result.begin(),
        result.end(),
        [](const RawProgramRecord &record) {
            return record.source_rom == kProfileSlots[1].filename &&
                record.source_offset == kMidiplexOffset;
        });
    if (midiplex == result.end() || midiplex->number != 798U ||
        midiplex->name != "MIDIPLEX" || midiplex->record_id != 200U ||
        midiplex->subtype != 198U) {
        fail(ParseError::invalid_format, 1U);
    }
    return result;
}

const ProgramWinner *program_winner(std::uint32_t number) noexcept {
    const auto found = std::find_if(
        kProgramWinners.begin(),
        kProgramWinners.end(),
        [number](const ProgramWinner &winner) {
            return winner.number == number;
        });
    return found == kProgramWinners.end() ? nullptr : &*found;
}

std::vector<CatalogProgram> resolve_program_catalog(
    const std::vector<RawProgramRecord> &raw_programs,
    const std::vector<AlgorithmInfo> &algorithms,
    std::string &catalog_sha256) {
    std::vector<std::size_t> ordered;
    ordered.reserve(raw_programs.size());
    for (std::size_t index = 0; index < raw_programs.size(); ++index) {
        ordered.push_back(index);
    }
    std::sort(
        ordered.begin(),
        ordered.end(),
        [&](std::size_t left_index, std::size_t right_index) {
            const RawProgramRecord &left = raw_programs[left_index];
            const RawProgramRecord &right = raw_programs[right_index];
            if (left.number != right.number) {
                return left.number < right.number;
            }
            if (left.source_rom != right.source_rom) {
                return left.source_rom < right.source_rom;
            }
            return left.source_offset < right.source_offset;
        });

    std::vector<CatalogProgram> result;
    result.reserve(kExpectedResolvedPrograms);
    std::size_t begin = 0;
    std::uint32_t duplicate_numbers = 0;
    while (begin < ordered.size()) {
        std::size_t end = begin + 1U;
        while (end < ordered.size() &&
               raw_programs[ordered[end]].number ==
                   raw_programs[ordered[begin]].number) {
            ++end;
        }
        const RawProgramRecord *selected = &raw_programs[ordered[begin]];
        if (end - begin != 1U) {
            ++duplicate_numbers;
            const ProgramWinner *winner = program_winner(selected->number);
            if (end - begin != 2U || winner == nullptr) {
                fail(ParseError::invalid_format);
            }
            selected = nullptr;
            for (std::size_t index = begin; index < end; ++index) {
                const RawProgramRecord &candidate = raw_programs[ordered[index]];
                if (candidate.source_rom == kProfileSlots[1].filename &&
                    candidate.source_offset == winner->source_offset) {
                    selected = &candidate;
                    break;
                }
            }
            if (selected == nullptr) {
                fail(ParseError::invalid_format, 1U);
            }
        } else if (program_winner(selected->number) != nullptr) {
            fail(ParseError::invalid_format);
        }
        const AlgorithmInfo &algorithm =
            required_algorithm(algorithms, selected->algorithm_id);
        result.push_back(CatalogProgram{
            selected->number,
            selected->algorithm_id,
            algorithm.name,
            selected->name,
            selected->source_rom,
            selected->source_offset,
            selected->body_sha256,
            UINT32_MAX,
            selected->body,
        });
        begin = end;
    }
    if (duplicate_numbers != kExpectedDuplicateProgramNumbers ||
        result.size() != kExpectedResolvedPrograms) {
        fail(ParseError::invalid_format);
    }

    std::string manifest;
    manifest.reserve(result.size() * 24U);
    for (const CatalogProgram &program : result) {
        manifest += std::to_string(program.number);
        manifest.push_back('\t');
        manifest += program.name;
        manifest.push_back('\n');
    }
    catalog_sha256 = hex_sha256(std::span<const std::uint8_t>(
        reinterpret_cast<const std::uint8_t *>(manifest.data()),
        manifest.size()));
    if (catalog_sha256 != kExpectedResolvedCatalogSha256) {
        fail(ParseError::invalid_format);
    }
    return result;
}

void link_playable_catalog_programs(
    std::vector<CatalogProgram> &catalog_programs,
    const std::vector<PresetState> &presets) {
    if (presets.size() < 2U) {
        fail(ParseError::invalid_format);
    }
    std::uint32_t playable = 0;
    for (CatalogProgram &program : catalog_programs) {
        if (program.algorithm_id != 108U) {
            continue;
        }
        const auto found = std::find_if(
            presets.begin() + 1,
            presets.end(),
            [&](const PresetState &preset) {
                return preset.body_sha256 == program.body_sha256;
            });
        if (found == presets.end()) {
            fail(ParseError::invalid_format);
        }
        program.playable_preset = static_cast<std::uint32_t>(
            std::distance(presets.begin(), found));
        ++playable;
    }
    if (playable != kExpectedPlayableCatalogPrograms) {
        fail(ParseError::invalid_format);
    }
}

bool byte_string_less(const std::string &left, const std::string &right) noexcept {
    return std::lexicographical_compare(
        left.begin(),
        left.end(),
        right.begin(),
        right.end(),
        [](char lhs, char rhs) {
            return static_cast<unsigned char>(lhs) < static_cast<unsigned char>(rhs);
        });
}

bool provenance_less(const CatalogRecord &left, const CatalogRecord &right) noexcept {
    if (left.number != right.number) {
        return left.number < right.number;
    }
    if (left.source_rom != right.source_rom) {
        return left.source_rom < right.source_rom;
    }
    return left.source_offset < right.source_offset;
}

bool catalog_sort_less(const CatalogRecord *left, const CatalogRecord *right) noexcept {
    if (left->number != right->number) {
        return left->number < right->number;
    }
    if (left->name != right->name) {
        return byte_string_less(left->name, right->name);
    }
    if (left->source_rom != right->source_rom) {
        return left->source_rom < right->source_rom;
    }
    if (left->source_offset != right->source_offset) {
        return left->source_offset < right->source_offset;
    }
    return left->body_sha256 < right->body_sha256;
}

std::uint16_t raw_word(std::int64_t value) noexcept {
    return static_cast<std::uint16_t>(value);
}

int signed_word(std::uint16_t value) noexcept {
    return static_cast<int>(std::bit_cast<std::int16_t>(value));
}

std::uint16_t low_multiply(std::uint16_t left, std::uint16_t right) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint32_t>(left) * static_cast<std::uint32_t>(right));
}

std::uint16_t q15_multiply(std::uint16_t left, std::uint16_t right) noexcept {
    const std::int64_t left_signed = signed_word(left);
    const std::int64_t right_signed = signed_word(right);
    std::int64_t magnitude =
        (left_signed < 0 ? -left_signed : left_signed) *
        (right_signed < 0 ? -right_signed : right_signed);
    std::int64_t quotient = magnitude / 0x8000;
    if (magnitude % 0x8000 >= 0x4000) {
        ++quotient;
    }
    if ((left_signed < 0) != (right_signed < 0)) {
        quotient = -quotient;
    }
    return raw_word(quotient);
}

std::uint16_t clamp_word(std::uint16_t value, int minimum, int maximum) noexcept {
    return raw_word(std::clamp(signed_word(value), minimum, maximum));
}

std::uint16_t scale_word(std::uint16_t control) noexcept {
    return raw_word(
        static_cast<std::uint32_t>(low_multiply(control, 0x0147U)) +
        static_cast<std::uint32_t>(q15_multiply(control, 0x55C1U)));
}

std::uint16_t staging_word(std::uint16_t value, std::uint16_t constant) noexcept {
    return raw_word(
        static_cast<std::uint32_t>(low_multiply(value, 4U)) +
        static_cast<std::uint32_t>(q15_multiply(value, 0x347AU)) + constant);
}

std::uint16_t published_word(
    std::uint16_t value,
    std::uint16_t constant,
    std::uint16_t scale) noexcept {
    return raw_word(
        static_cast<std::uint32_t>(q15_multiply(staging_word(value, constant), scale)) +
        1U);
}

std::uint16_t catalog_word(
    std::span<const std::uint8_t> body,
    std::uint8_t selector) noexcept {
    const std::size_t offset = static_cast<std::size_t>(selector - 0x10U);
    return big_endian_word(body.data() + offset);
}

std::uint16_t catalog_signed_byte(
    std::span<const std::uint8_t> body,
    std::uint8_t selector) noexcept {
    const std::uint8_t value = body[static_cast<std::size_t>(selector - 0x10U)];
    return value >= 0x80U
        ? static_cast<std::uint16_t>(0xFF00U | value)
        : value;
}

std::uint16_t byte_swap_word(std::uint16_t value) noexcept {
    return static_cast<std::uint16_t>((value << 8U) | (value >> 8U));
}

std::array<std::uint16_t, 2> pel0_pair(
    std::uint16_t value,
    std::uint16_t companion,
    std::uint16_t scale) noexcept {
    const std::uint16_t base = low_multiply(value, 11U);
    const std::uint16_t term =
        q15_multiply(low_multiply(value, companion), scale);
    return {
        raw_word(static_cast<std::int64_t>(base) - term),
        raw_word(static_cast<std::uint32_t>(base) + term),
    };
}

std::array<std::uint16_t, 12> pel1_coefficients(std::uint16_t control) noexcept {
    std::array<std::uint16_t, 12> result{};
    const std::uint16_t amplitude = low_multiply(control, 0x0140U);
    const std::uint16_t opposite = raw_word(-static_cast<std::int64_t>(amplitude));
    const std::uint16_t complement = raw_word(
        0x7FFF - static_cast<std::int64_t>(q15_multiply(amplitude, amplitude)));
    std::fill_n(result.begin(), 4, amplitude);
    std::fill_n(result.begin() + 4, 4, opposite);
    std::fill_n(result.begin() + 8, 4, complement);
    return result;
}

std::string three_digit_number(int number) {
    std::string result = std::to_string(number);
    if (result.size() < 3U) {
        result.insert(result.begin(), 3U - result.size(), '0');
    }
    return result;
}

std::string slug(const std::string &value) {
    std::string result;
    bool pending_dash = false;
    for (char character : value) {
        const auto byte = static_cast<unsigned char>(character);
        char lowered = static_cast<char>(byte);
        if (byte >= 'A' && byte <= 'Z') {
            lowered = static_cast<char>(byte + ('a' - 'A'));
        }
        const bool accepted =
            (lowered >= 'a' && lowered <= 'z') ||
            (lowered >= '0' && lowered <= '9');
        if (accepted) {
            if (pending_dash && !result.empty()) {
                result.push_back('-');
            }
            result.push_back(lowered);
            pending_dash = false;
        } else {
            pending_dash = true;
        }
    }
    return result.empty() ? "preset" : result;
}

PresetState derive_state(
    std::span<const std::uint8_t> body,
    std::string key,
    std::string display_name,
    std::string source_rom,
    std::uint32_t source_offset,
    std::string body_sha256) {
    if (!is_ultra_tap_body(body)) {
        fail(ParseError::invalid_format);
    }

    PresetState state;
    state.key = std::move(key);
    state.display_name = std::move(display_name);
    state.source_rom = std::move(source_rom);
    state.source_offset = source_offset;
    state.body_sha256 = std::move(body_sha256);

    const std::uint16_t master = clamp_word(catalog_word(body, 0x47U), 1, 100);
    const std::uint16_t tap_scale = scale_word(master);
    for (std::size_t index = 0; index < state.pel2_taps.size(); ++index) {
        const std::uint8_t selector = static_cast<std::uint8_t>(0x5AU + index * 2U);
        state.pel2_taps[index] = published_word(
            byte_swap_word(catalog_word(body, selector)),
            kConstantWords[index],
            tap_scale);
    }
    for (std::size_t index = 0; index < state.pel2_bias.size(); ++index) {
        const std::uint8_t selector = static_cast<std::uint8_t>(0x96U + index * 2U);
        state.pel2_bias[index] = staging_word(
            byte_swap_word(catalog_word(body, selector)),
            kConstantWords[index]);
    }

    const std::uint16_t width = clamp_word(catalog_word(body, 0x49U), -100, 100);
    const std::uint16_t width_scale = scale_word(width);
    for (std::size_t index = 0; index < state.pel0_minus.size(); ++index) {
        const std::uint8_t selector = static_cast<std::uint8_t>(0x72U + index * 2U);
        const auto pair = pel0_pair(
            catalog_word(body, selector),
            catalog_signed_byte(body, static_cast<std::uint8_t>(0x8AU + index)),
            width_scale);
        state.pel0_minus[index] = pair[0];
        state.pel0_plus[index] = pair[1];
    }
    const std::uint16_t feedback_tap =
        clamp_word(catalog_word(body, 0x9EU), 1, 12);
    state.pel0_d40 = raw_word(signed_word(feedback_tap) + 9);

    const std::uint16_t coefficient_control =
        clamp_word(catalog_word(body, 0x45U), 0, 100);
    state.pel1_coeff = pel1_coefficients(coefficient_control);
    const std::uint16_t d42_control =
        clamp_word(catalog_word(body, 0x41U), -100, 99);
    const std::uint16_t d42 = scale_word(d42_control);
    const int mode = signed_word(
        clamp_word(catalog_signed_byte(body, 0x59U), -1, 0));
    state.pel1_control = mode != 0
        ? std::array<std::uint16_t, 3>{0x0000U, 0x7FFFU, d42}
        : std::array<std::uint16_t, 3>{0x4000U, 0x4000U, d42};
    state.pel2_d40 = 0x7FFFU;
    return state;
}

std::vector<PresetState> derive_catalog(
    const std::array<ParsedRom, 4> &roms) {
    struct HeaderAlias {
        std::uint32_t slot;
        std::uint32_t offset;
        std::span<const std::uint8_t> body;
    };
    std::vector<HeaderAlias> headers;
    std::vector<CatalogRecord> records;
    for (std::uint32_t slot = 0; slot < roms.size(); ++slot) {
        for (const RecordView &record : roms[slot].records) {
            if (!is_ultra_tap_body(record.body)) {
                continue;
            }
            if (record.id == 108U && record.subtype == 0U) {
                headers.push_back(HeaderAlias{slot, record.offset, record.body});
                continue;
            }
            records.push_back(CatalogRecord{
                preset_number(slot, record.id, record.subtype),
                catalog_name(record.body),
                kProfileSlots[slot].filename,
                record.offset,
                record.id,
                record.subtype,
                record.body,
                hex_sha256(record.body),
            });
        }
    }

    if (headers.size() != 2U || headers[0].slot != 0U ||
        headers[0].offset != 0x0BFE8U || headers[1].slot != 2U ||
        headers[1].offset != 0x27FB0U ||
        !std::equal(
            headers[0].body.begin(),
            headers[0].body.end(),
            headers[1].body.begin(),
            headers[1].body.end())) {
        fail(ParseError::invalid_format);
    }
    if (records.size() != kExpectedCatalogRecords) {
        fail(ParseError::invalid_format);
    }

    struct Group {
        std::string body_sha256;
        std::size_t canonical_index;
    };
    std::vector<Group> groups;
    for (std::size_t index = 0; index < records.size(); ++index) {
        const auto found = std::find_if(
            groups.begin(),
            groups.end(),
            [&](const Group &group) {
                return group.body_sha256 == records[index].body_sha256;
            });
        if (found == groups.end()) {
            groups.push_back(Group{records[index].body_sha256, index});
        } else if (provenance_less(records[index], records[found->canonical_index])) {
            found->canonical_index = index;
        }
    }
    if (groups.size() != kExpectedUniquePresets) {
        fail(ParseError::invalid_format);
    }

    std::vector<const CatalogRecord *> canonical;
    canonical.reserve(groups.size());
    for (const Group &group : groups) {
        canonical.push_back(&records[group.canonical_index]);
    }
    std::sort(canonical.begin(), canonical.end(), catalog_sort_less);

    std::vector<PresetState> result;
    result.reserve(1U + canonical.size());
    const std::string default_sha = hex_sha256(headers[0].body);
    result.push_back(derive_state(
        headers[0].body,
        "catalog-default",
        "ULTRA-TAP \xE2\x80\x94 Catalog Default",
        kProfileSlots[0].filename,
        headers[0].offset,
        default_sha));
    for (const CatalogRecord *record : canonical) {
        const std::string number = three_digit_number(record->number);
        result.push_back(derive_state(
            record->body,
            "preset-" + number + "-" + slug(record->name) + "-" +
                record->body_sha256.substr(0, 8),
            number + " " + record->name,
            std::string(record->source_rom),
            record->source_offset,
            record->body_sha256));
    }
    return result;
}

std::unique_ptr<Image> parse_profile(const std::array<Bytes, 4> &raw_roms) {
    std::array<ParsedRom, 4> roms;
    for (std::uint32_t slot = 0; slot < roms.size(); ++slot) {
        roms[slot] = parse_physical_rom(raw_roms[slot], slot);
    }

    auto image = std::make_unique<Image>();
    for (std::size_t slot = 0; slot < raw_roms.size(); ++slot) {
        image->upgrade_roms[slot].assign(
            raw_roms[slot].data,
            raw_roms[slot].data + raw_roms[slot].size);
    }
    image->records = derive_runtime_records(roms);
    image->algorithms = derive_algorithm_inventory(roms);
    image->raw_programs = derive_raw_program_inventory(roms);
    image->catalog_programs = resolve_program_catalog(
        image->raw_programs,
        image->algorithms,
        image->catalog_sha256);
    derive_microcode_inventory(
        roms,
        image->microcode_records,
        image->microcode_images);
    link_algorithm_microcode(image->algorithms, image->microcode_images);

    const ParsedRom &rom2 = roms[0];
    constexpr std::array<std::uint32_t, 3> offsets{0x02ADEU, 0x02CA0U, 0x02E68U};
    constexpr std::array<std::uint8_t, 3> subtypes{0x10U, 0x11U, 0x12U};
    constexpr std::array<std::size_t, 3> program_words{220U, 223U, 193U};
    for (std::size_t pel = 0; pel < image->programs.size(); ++pel) {
        image->programs[pel] = extract_program(
            required_record(rom2, offsets[pel], 1U, subtypes[pel], 0U),
            program_words[pel],
            0U);
        image->entries[pel] = derive_steady_entry(image->programs[pel], pel, 0U);
    }
    image->presets = derive_catalog(roms);
    if (image->presets.size() != 1U + kExpectedUniquePresets) {
        fail(ParseError::invalid_format);
    }
    link_playable_catalog_programs(image->catalog_programs, image->presets);
    return image;
}

bool boot_branch(
    const PelBootPROM &words,
    std::size_t opcode,
    std::uint16_t target) noexcept {
    return opcode + 1U < words.size() &&
        static_cast<std::uint8_t>(words[opcode] >> 8U) == 0xF9U &&
        static_cast<std::uint8_t>(words[opcode]) == 0U &&
        words[opcode + 1U] == target;
}

bool boot_instruction(
    const PelBootPROM &words,
    std::size_t address,
    std::uint8_t opcode,
    std::uint8_t operand) noexcept {
    return address < words.size() &&
        static_cast<std::uint8_t>(words[address] >> 8U) == opcode &&
        static_cast<std::uint8_t>(words[address]) == operand;
}

bool legal_boot_routine(
    const PelBootPROM &words,
    std::uint8_t selector) noexcept {
    // Decode the recovered hardware loader as individual operations instead
    // of embedding a firmware byte array or hash. The shape proves reset and
    // interrupt branches, physical selector capture, PA5/PA6 compare/consume,
    // match-only TBLW, BIO wait, and the upper-RAM $0800 entry.
    if (!boot_branch(words, 0U, 0x0004U) ||
        !boot_branch(words, 2U, 0x0802U) ||
        !boot_instruction(words, 4U, 0x7EU, selector) ||
        !boot_instruction(words, 5U, 0x50U, 0x00U) ||
        !boot_instruction(words, 6U, 0x7EU, 0x0FU) ||
        !boot_instruction(words, 7U, 0x50U, 0x02U) ||
        !boot_instruction(words, 8U, 0x2CU, 0x02U) ||
        !boot_instruction(words, 9U, 0x45U, 0x01U) ||
        !boot_instruction(words, 10U, 0x79U, 0x01U) ||
        !boot_instruction(words, 11U, 0x1CU, 0x00U) ||
        !boot_instruction(words, 12U, 0xFFU, 0x00U) ||
        words[13] != 0x0011U ||
        !boot_instruction(words, 14U, 0x46U, 0x02U) ||
        !boot_branch(words, 15U, 0x0014U) ||
        !boot_instruction(words, 17U, 0x66U, 0x01U) ||
        !boot_instruction(words, 18U, 0x46U, 0x02U) ||
        !boot_instruction(words, 19U, 0x7DU, 0x02U) ||
        !boot_instruction(words, 20U, 0xF6U, 0x00U) ||
        words[21] != 0x0014U ||
        !boot_branch(words, 22U, 0x0800U)) {
        return false;
    }
    return std::all_of(
        words.begin() + 24U,
        words.end(),
        [](std::uint16_t word) { return word == 0x7F80U; });
}

std::array<PelBootPROM, 3> decode_pel_boot_proms(
    const std::array<Bytes, 3> &inputs) {
    std::array<PelBootPROM, 3> result{};
    for (std::size_t pel = 0; pel < inputs.size(); ++pel) {
        const auto &input = inputs[pel];
        if (input.data == nullptr ||
            input.size != kPelBootPROMWords * sizeof(std::uint16_t)) {
            fail(ParseError::invalid_format, static_cast<std::uint32_t>(5U + pel));
        }
        for (std::size_t word = 0; word < kPelBootPROMWords; ++word) {
            const std::size_t offset = word * 2U;
            result[pel][word] = static_cast<std::uint16_t>(
                (static_cast<std::uint16_t>(input.data[offset]) << 8U) |
                input.data[offset + 1U]);
        }
        if (!legal_boot_routine(
                result[pel],
                static_cast<std::uint8_t>(pel + 1U))) {
            fail(ParseError::invalid_format, static_cast<std::uint32_t>(5U + pel));
        }
    }

    // The recovered physical devices differ only in the selector immediate at
    // word $04. Preserve that cross-device contract independently of the
    // per-image control-flow decoder above.
    for (std::size_t pel = 1U; pel < result.size(); ++pel) {
        for (std::size_t word = 0; word < kPelBootPROMWords; ++word) {
            if (word != 4U && result[pel][word] != result[0][word]) {
                fail(
                    ParseError::invalid_format,
                    static_cast<std::uint32_t>(5U + pel));
            }
        }
    }
    return result;
}

std::unique_ptr<Image> parse_complete_rom_set(
    const std::array<Bytes, 5> &roms) {
    if (roms[0].data == nullptr || roms[0].size != kSystemRomBytes) {
        fail(ParseError::invalid_format, 0U);
    }
    const std::span<const std::uint8_t> system_rom(
        roms[0].data,
        roms[0].size);
    if (hex_sha256(system_rom) != kExpectedSystemRomSha256) {
        fail(ParseError::identity_mismatch, 0U);
    }
    const std::array<Bytes, 4> expansion{
        roms[1], roms[2], roms[3], roms[4],
    };
    std::unique_ptr<Image> image;
    try {
        image = parse_profile(expansion);
    } catch (const ParseFailure &failure) {
        const std::uint32_t shifted = failure.slot == UINT32_MAX
            ? UINT32_MAX
            : failure.slot + 1U;
        fail(failure.error, shifted);
    }
    image->system_rom.assign(system_rom.begin(), system_rom.end());
    return image;
}

}  // namespace

ParseResult parse_upgrade_profile(const std::array<Bytes, 4> &roms) noexcept {
    try {
        return ParseResult{parse_profile(roms), ParseError::none, UINT32_MAX};
    } catch (const ParseFailure &failure) {
        return ParseResult{nullptr, failure.error, failure.slot};
    } catch (const std::bad_alloc &) {
        return ParseResult{nullptr, ParseError::out_of_memory, UINT32_MAX};
    } catch (...) {
        return ParseResult{nullptr, ParseError::invalid_format, UINT32_MAX};
    }
}

ParseResult parse_upgrade_rom_set(const std::array<Bytes, 5> &roms) noexcept {
    try {
        return ParseResult{
            parse_complete_rom_set(roms),
            ParseError::none,
            UINT32_MAX};
    } catch (const ParseFailure &failure) {
        return ParseResult{nullptr, failure.error, failure.slot};
    } catch (const std::bad_alloc &) {
        return ParseResult{nullptr, ParseError::out_of_memory, UINT32_MAX};
    } catch (...) {
        return ParseResult{nullptr, ParseError::invalid_format, UINT32_MAX};
    }
}

ParseResult parse_upgrade_rom_bundle(
    const std::array<Bytes, 5> &roms,
    const std::array<Bytes, 3> &pel_boot_proms) noexcept {
    try {
        auto image = parse_complete_rom_set(roms);
        image->pel_boot_proms = decode_pel_boot_proms(pel_boot_proms);
        image->pel_boot_proms_available = true;
        return ParseResult{std::move(image), ParseError::none, UINT32_MAX};
    } catch (const ParseFailure &failure) {
        return ParseResult{nullptr, failure.error, failure.slot};
    } catch (const std::bad_alloc &) {
        return ParseResult{nullptr, ParseError::out_of_memory, UINT32_MAX};
    } catch (...) {
        return ParseResult{nullptr, ParseError::invalid_format, UINT32_MAX};
    }
}

}  // namespace h3000::runtime_rom
