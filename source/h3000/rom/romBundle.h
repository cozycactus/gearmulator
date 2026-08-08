#pragma once

#include "rom/runtime_rom.hpp"

#include "baseLib/filesystem.h"

#include <array>
#include <string>
#include <vector>

namespace h3000
{
	// Loads an H3000 Upgrade ROM1-ROM5 + 3x PEL boot PROM bundle from a directory.
	// Expected filenames (case-insensitive match by substring):
	//   ROM1/system, ROM2..ROM5/upgrade banks, PEL1/PEL2/PEL3 or BOOT1..3 PROM images.
	struct RomBundlePaths
	{
		std::array<std::string, 5> upgradeRoms{};
		std::array<std::string, 3> pelBootProms{};
	};

	inline bool readFileBytes(const std::string& _path, std::vector<uint8_t>& _out)
	{
		return baseLib::filesystem::readFile(_out, _path);
	}

	inline runtime_rom::ParseResult parseBundleFiles(
		const std::array<std::vector<uint8_t>, 5>& _upgradeRoms,
		const std::array<std::vector<uint8_t>, 3>& _pelBootProms)
	{
		std::array<runtime_rom::Bytes, 5> romBytes{};
		std::array<runtime_rom::Bytes, 3> bootBytes{};
		for (size_t i = 0; i < 5; ++i)
			romBytes[i] = {_upgradeRoms[i].data(), _upgradeRoms[i].size()};
		for (size_t i = 0; i < 3; ++i)
			bootBytes[i] = {_pelBootProms[i].data(), _pelBootProms[i].size()};
		return runtime_rom::parse_upgrade_rom_bundle(romBytes, bootBytes);
	}
}
