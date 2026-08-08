#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace h3Lib
{
	struct UpgradeRomSet
	{
		std::array<std::vector<uint8_t>, 5> roms{};
		std::array<std::string, 5> names{};
		bool valid = false;
	};

	// Locate H3000-Upgrade_ROM1.BIN .. ROM5.BIN via synthLib::RomLoader search paths
	// (plugin module dir, cwd, Application Support .../roms/). Optional override:
	// environment variable H3000_ROM_DIR.
	class RomLoader
	{
	public:
		static UpgradeRomSet findUpgradeRomSet();
		static bool loadFile(const std::string& _path, std::vector<uint8_t>& _dst);
	};
}
