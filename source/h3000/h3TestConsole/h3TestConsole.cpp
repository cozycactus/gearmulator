#include "universal/universal_program_runtime.hpp"
#include "rom/runtime_rom.hpp"

#include <algorithm>
#include <array>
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

	int16_t codeToPcm(uint16_t _code)
	{
		// H3000 DAC codes are offset-binary around 0x8000 in some paths, but the
		// recovered renderer publishes raw latch words that the C API treats as
		// unsigned-to-signed cast for preview WAVs.
		return static_cast<int16_t>(_code);
	}
}

int main(int _argc, char** _argv)
{
	const std::string romDir = _argc > 1 ? _argv[1] : "/Users/ruslanmigirov/Downloads/Eventide_H3000";
	const std::string outWav = _argc > 2 ? _argv[2] : "h3000_first_sound.wav";
	const uint32_t algorithmId = _argc > 3 ? static_cast<uint32_t>(std::stoul(_argv[3])) : 108u;
	const size_t frameCount = _argc > 4 ? static_cast<size_t>(std::stoul(_argv[4])) : 44100u;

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

	std::vector<std::pair<int16_t, int16_t>> frames;
	frames.reserve(frameCount);

	int32_t peak = 0;
	size_t firstNonZero = frameCount;

	for (size_t i = 0; i < frameCount; ++i)
	{
		// Continuous mid-level input so delay/tap programs have energy to process.
		h3000::realtime::RawStereoFrame input{0x2800, 0x2800};
		if (i == 100u)
		{
			input.left = 0x7000;
			input.right = 0x7000;
		}

		h3000::realtime::RawStereoFrame output{};
		const auto st = runtime.process_sample_period(input, output);
		if (st != h3000::realtime::MachineStatus::ok)
		{
			std::cerr << "process_sample_period failed at frame " << i
				<< " status=" << h3000::realtime::machine_status_message(st) << "\n";
			return 6;
		}

		const auto l = codeToPcm(output.left);
		const auto r = codeToPcm(output.right);
		frames.emplace_back(l, r);
		peak = std::max(peak, std::max(std::abs(static_cast<int>(l)), std::abs(static_cast<int>(r))));
		if ((l != 0 || r != 0) && firstNonZero == frameCount)
			firstNonZero = i;
	}

	if (!writeWavStereo16(outWav, frames, 44100u))
	{
		std::cerr << "failed to write " << outWav << "\n";
		return 7;
	}

	std::cout << "algorithm=" << algorithmId
		<< " frames=" << frameCount
		<< " peak=" << peak
		<< " first_nonzero=" << (firstNonZero == frameCount ? -1 : static_cast<long>(firstNonZero))
		<< " out=" << outWav << "\n";

	return peak > 0 ? 0 : 8;
}
