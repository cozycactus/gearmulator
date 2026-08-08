#include "romLoader.h"

#include "synthLib/os.h"
#include "synthLib/romLoader.h"

#include "baseLib/filesystem.h"

#include <cstdlib>

namespace h3Lib
{
	namespace
	{
		constexpr size_t kRom1Bytes = 65536;
		constexpr size_t kRomNBytes = 262144;

		std::string fileNameForSlot(const size_t _slot)
		{
			return "H3000-Upgrade_ROM" + std::to_string(_slot + 1) + ".BIN";
		}

		bool sizeOk(const size_t _slot, const size_t _size)
		{
			return _slot == 0 ? _size == kRom1Bytes : _size == kRomNBytes;
		}

		bool tryLoadNamed(const std::string& _dir, UpgradeRomSet& _out)
		{
			const auto root = baseLib::filesystem::validatePath(_dir);
			for (size_t i = 0; i < 5; ++i)
			{
				const auto path = root + fileNameForSlot(i);
				std::vector<uint8_t> data;
				if (!RomLoader::loadFile(path, data) || !sizeOk(i, data.size()))
					return false;
				_out.roms[i] = std::move(data);
				_out.names[i] = path;
			}
			_out.valid = true;
			return true;
		}
	}

	bool RomLoader::loadFile(const std::string& _path, std::vector<uint8_t>& _dst)
	{
		_dst.clear();
		FILE* h = baseLib::filesystem::openFile(_path, "rb");
		if (!h)
			return false;
		if (fseek(h, 0, SEEK_END) != 0)
		{
			fclose(h);
			return false;
		}
		const auto size = ftell(h);
		if (size <= 0)
		{
			fclose(h);
			return false;
		}
		if (fseek(h, 0, SEEK_SET) != 0)
		{
			fclose(h);
			return false;
		}
		_dst.resize(static_cast<size_t>(size));
		const auto read = fread(_dst.data(), 1, _dst.size(), h);
		fclose(h);
		if (read != _dst.size())
		{
			_dst.clear();
			return false;
		}
		return true;
	}

	UpgradeRomSet RomLoader::findUpgradeRomSet()
	{
		UpgradeRomSet out{};

		if (const char* env = std::getenv("H3000_ROM_DIR"))
		{
			if (env[0] && tryLoadNamed(env, out))
				return out;
		}

		// Prefer an exact name match in known search roots.
		std::vector<std::string> roots = {
			synthLib::getModulePath(true),
			synthLib::getModulePath(false),
			baseLib::filesystem::getCurrentDirectory()
		};

		// Also scan RomLoader .BIN hits and map by basename.
		const auto bins = synthLib::RomLoader::findFiles(".bin", kRom1Bytes, kRomNBytes);
		for (const auto& path : bins)
		{
			const auto name = baseLib::filesystem::getFilenameWithoutPath(path);
			for (size_t i = 0; i < 5; ++i)
			{
				if (name == fileNameForSlot(i) && out.roms[i].empty())
				{
					std::vector<uint8_t> data;
					if (loadFile(path, data) && sizeOk(i, data.size()))
					{
						out.roms[i] = std::move(data);
						out.names[i] = path;
					}
				}
			}
		}

		bool complete = true;
		for (size_t i = 0; i < 5; ++i)
		{
			if (out.roms[i].empty())
			{
				complete = false;
				break;
			}
		}
		if (complete)
		{
			out.valid = true;
			return out;
		}

		for (const auto& root : roots)
		{
			UpgradeRomSet candidate{};
			if (tryLoadNamed(root, candidate))
				return candidate;
		}

		return {};
	}
}
