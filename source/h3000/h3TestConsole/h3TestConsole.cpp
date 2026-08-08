#include "universal/universal_program_runtime.hpp"
#include "rom/runtime_rom.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace
{
	std::vector<uint8_t> readFile(const std::string& _path)
	{
		std::ifstream in(_path, std::ios::binary);
		if (!in)
			return {};
		return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
	}

	bool readWavStereo16(const std::string& _path, std::vector<std::pair<int16_t, int16_t>>& _frames, uint32_t& _rate)
	{
		std::ifstream in(_path, std::ios::binary);
		if (!in)
			return false;

		char riff[12];
		in.read(riff, 12);
		while (in)
		{
			char id[4];
			uint32_t size = 0;
			in.read(id, 4);
			in.read(reinterpret_cast<char*>(&size), 4);
			if (!in)
				break;

			if (std::string(id, 4) == "fmt ")
			{
				uint16_t format = 0;
				uint16_t channels = 0;
				uint16_t bits = 0;
				uint32_t rate = 0;
				in.read(reinterpret_cast<char*>(&format), 2);
				in.read(reinterpret_cast<char*>(&channels), 2);
				in.read(reinterpret_cast<char*>(&rate), 4);
				in.ignore(6);
				in.read(reinterpret_cast<char*>(&bits), 2);
				if (size > 16)
					in.ignore(static_cast<std::streamsize>(size - 16));
				_rate = rate;
				if (format != 1 || channels != 2 || bits != 16)
					return false;
			}
			else if (std::string(id, 4) == "data")
			{
				_frames.resize(size / 4);
				for (auto& frame : _frames)
				{
					in.read(reinterpret_cast<char*>(&frame.first), 2);
					in.read(reinterpret_cast<char*>(&frame.second), 2);
				}
				return true;
			}
			else
			{
				in.ignore(static_cast<std::streamsize>(size));
			}
		}
		return false;
	}

	bool writeWavStereo16(const std::string& _path, const std::vector<std::pair<int16_t, int16_t>>& _frames, uint32_t _rate)
	{
		std::ofstream out(_path, std::ios::binary);
		if (!out)
			return false;

		const uint32_t dataBytes = static_cast<uint32_t>(_frames.size() * 4u);
		const uint32_t chunkSize = 36u + dataBytes;
		const uint16_t audioFormat = 1;
		const uint16_t channels = 2;
		const uint16_t bits = 16;
		const uint32_t byteRate = _rate * channels * (bits / 8);
		const uint16_t blockAlign = channels * (bits / 8);

		out.write("RIFF", 4);
		out.write(reinterpret_cast<const char*>(&chunkSize), 4);
		out.write("WAVE", 4);
		out.write("fmt ", 4);
		const uint32_t fmtSize = 16;
		out.write(reinterpret_cast<const char*>(&fmtSize), 4);
		out.write(reinterpret_cast<const char*>(&audioFormat), 2);
		out.write(reinterpret_cast<const char*>(&channels), 2);
		out.write(reinterpret_cast<const char*>(&_rate), 4);
		out.write(reinterpret_cast<const char*>(&byteRate), 4);
		out.write(reinterpret_cast<const char*>(&blockAlign), 2);
		out.write(reinterpret_cast<const char*>(&bits), 2);
		out.write("data", 4);
		out.write(reinterpret_cast<const char*>(&dataBytes), 4);

		for (const auto& fr : _frames)
		{
			out.write(reinterpret_cast<const char*>(&fr.first), 2);
			out.write(reinterpret_cast<const char*>(&fr.second), 2);
		}
		return static_cast<bool>(out);
	}

	void makeSineInput(std::vector<std::pair<int16_t, int16_t>>& _frames, size_t _count, uint32_t _rate)
	{
		_frames.resize(_count);
		constexpr double freq = 440.0;
		constexpr double amp = 0.25;
		for (size_t i = 0; i < _count; ++i)
		{
			const double t = static_cast<double>(i) / static_cast<double>(_rate);
			const auto s = static_cast<int16_t>(std::lround(std::sin(2.0 * 3.14159265358979323846 * freq * t) * amp * 32767.0));
			_frames[i] = {s, s};
		}
	}
}

int main(int _argc, char** _argv)
{
	const std::string romDir = _argc > 1 ? _argv[1] : "/Users/ruslanmigirov/Downloads/Eventide_H3000";
	const std::string outWav = _argc > 2 ? _argv[2] : "h3000_first_sound.wav";
	const uint32_t algorithmId = _argc > 3 ? static_cast<uint32_t>(std::stoul(_argv[3])) : 108u;
	const std::string inputWav = _argc > 4 ? _argv[4] : "";
	const size_t defaultFrames = 44100u;

	std::array<std::vector<uint8_t>, 5> storage{};
	std::array<h3000::runtime_rom::Bytes, 5> bytes{};
	for (size_t i = 0; i < 5; ++i)
	{
		const auto path = romDir + "/H3000-Upgrade_ROM" + std::to_string(i + 1) + ".BIN";
		storage[i] = readFile(path);
		if (storage[i].empty())
		{
			std::cerr << "failed to read " << path << "\n";
			return 1;
		}
		bytes[i] = {storage[i].data(), storage[i].size()};
	}

	auto parsed = h3000::runtime_rom::parse_upgrade_rom_set(bytes);
	if (!parsed.image)
	{
		std::cerr << "ROM parse failed, error=" << static_cast<int>(parsed.error) << "\n";
		return 2;
	}

	h3000::universal::ProgramRuntime runtime(*parsed.image);
	const auto select = runtime.select_algorithm_default(algorithmId);
	if (select != h3000::universal::RuntimeStatus::ok)
	{
		std::cerr << "select_algorithm_default failed: "
			<< h3000::universal::runtime_status_message(select)
			<< " activation=" << h3000::activation::native_host_status_message(runtime.activation_status())
			<< " transport=" << h3000::realtime::rom_host_transport_replay_status_message(runtime.transport_status())
			<< " host-service=" << h3000::activation::runtime_host_service_status_message(runtime.host_service_status())
			<< " machine=" << h3000::realtime::machine_status_message(runtime.machine_status())
			<< "\n";
		return 3;
	}

	std::vector<std::pair<int16_t, int16_t>> inputFrames;
	uint32_t rate = 44100u;
	if (!inputWav.empty())
	{
		if (!readWavStereo16(inputWav, inputFrames, rate))
		{
			std::cerr << "failed to read input wav " << inputWav << "\n";
			return 4;
		}
	}
	else
	{
		const auto preview = romDir + "/output/audio/ultratap_preview_input.wav";
		if (!readWavStereo16(preview, inputFrames, rate))
			makeSineInput(inputFrames, defaultFrames, rate);
	}

	std::vector<std::pair<int16_t, int16_t>> frames;
	frames.reserve(inputFrames.size());

	int32_t peak = 0;
	size_t firstNonZero = inputFrames.size();

	for (size_t i = 0; i < inputFrames.size(); ++i)
	{
		h3000::realtime::RawStereoFrame input{
			static_cast<uint16_t>(inputFrames[i].first),
			static_cast<uint16_t>(inputFrames[i].second)
		};
		h3000::realtime::RawStereoFrame output{};
		const auto st = runtime.process_sample_period(input, output);
		if (st != h3000::realtime::MachineStatus::ok)
		{
			std::cerr << "process_sample_period failed at frame " << i
				<< " status=" << h3000::realtime::machine_status_message(st) << "\n";
			return 6;
		}

		const auto l = static_cast<int16_t>(output.left);
		const auto r = static_cast<int16_t>(output.right);
		frames.emplace_back(l, r);
		peak = std::max(peak, std::max(std::abs(static_cast<int>(l)), std::abs(static_cast<int>(r))));
		if ((l != 0 || r != 0) && firstNonZero == inputFrames.size())
			firstNonZero = i;
	}

	if (!writeWavStereo16(outWav, frames, rate))
	{
		std::cerr << "failed to write " << outWav << "\n";
		return 7;
	}

	std::cout << "algorithm=" << algorithmId
		<< " frames=" << frames.size()
		<< " peak=" << peak
		<< " first_nonzero=" << (firstNonZero == frames.size() ? -1 : static_cast<long>(firstNonZero))
		<< " out=" << outWav << "\n";

	return peak > 0 ? 0 : 8;
}
