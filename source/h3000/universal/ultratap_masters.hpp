#ifndef H3000_ULTRATAP_MASTERS_HPP
#define H3000_ULTRATAP_MASTERS_HPP

#include "tms32010/tms32010_core.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>

namespace h3000::universal {

// Ultra-Tap (algorithm 108) master controls from the Eventide combined manual
// (#0/#1 Mix, #2 Length, #3 Diffusor, #4 Width, #49 Feedback). Values are
// published into the Stage AO PEL Data RAM cells using the recovered Upgrade
// host arithmetic from H3000_ID108_HOST_STATE.md — not by re-entering FD2E.
enum class UltraTapMaster : std::uint8_t {
	leftMix = 0,
	rightMix,
	length,
	diffusor,
	width,
	feedback,
};

struct UltraTapMasterState {
	std::int16_t leftMix = 50;
	std::int16_t rightMix = 50;
	std::int16_t length = 100;
	std::int16_t diffusor = 100;
	std::int16_t width = 30;
	std::int16_t feedback = 0;
};

namespace ultratap_detail {

inline std::uint16_t rawWord(std::int64_t value) noexcept
{
	return static_cast<std::uint16_t>(value);
}

inline int signedWord(std::uint16_t value) noexcept
{
	return static_cast<int>(std::bit_cast<std::int16_t>(value));
}

inline std::uint16_t lowMultiply(std::uint16_t left, std::uint16_t right) noexcept
{
	return static_cast<std::uint16_t>(
		static_cast<std::uint32_t>(left) * static_cast<std::uint32_t>(right));
}

inline std::uint16_t q15Multiply(std::uint16_t left, std::uint16_t right) noexcept
{
	const std::int64_t leftSigned = signedWord(left);
	const std::int64_t rightSigned = signedWord(right);
	std::int64_t magnitude =
		(leftSigned < 0 ? -leftSigned : leftSigned) *
		(rightSigned < 0 ? -rightSigned : rightSigned);
	std::int64_t quotient = magnitude / 0x8000;
	if (magnitude % 0x8000 >= 0x4000)
		++quotient;
	if ((leftSigned < 0) != (rightSigned < 0))
		quotient = -quotient;
	return rawWord(quotient);
}

inline std::uint16_t scaleWord(std::uint16_t control) noexcept
{
	return rawWord(
		static_cast<std::uint32_t>(lowMultiply(control, 0x0147U)) +
		static_cast<std::uint32_t>(q15Multiply(control, 0x55C1U)));
}

inline std::uint16_t clampControl(int value, int minimum, int maximum) noexcept
{
	return rawWord(std::clamp(value, minimum, maximum));
}

// Staging words such that qmul(staging, S(100))+1 reproduces the locked
// Upgrade Stage AO factory taps (Length = 100%).
inline constexpr std::array<std::uint16_t, 12> kUpgradeTapStaging{
	0x01E8U, 0x01C6U, 0x01BEU, 0x0373U, 0x0480U, 0x08E3U,
	0x11C9U, 0x2371U, 0x469AU, 0x8D26U, 0x1A5CU, 0xCB99U};

// Cold Upgrade Width publisher bases (H3000_ID108_HOST_STATE.md §3).
inline constexpr std::array<std::uint16_t, 12> kUpgradeWidthA{
	0x0100U, 0x0200U, 0x0400U, 0x0800U, 0x0050U, 0xFF60U,
	0x00F0U, 0xFEC0U, 0x0190U, 0xFE20U, 0x0230U, 0xFD80U};
inline constexpr std::array<std::uint16_t, 12> kUpgradeWidthB{
	0x0002U, 0xFFD0U, 0xFFFCU, 0xFFE0U, 0x0003U, 0x0070U,
	0xFFFCU, 0x0040U, 0xFFF5U, 0xFFF7U, 0xFFF9U, 0xFFFBU};

inline std::uint16_t mixWord(int percent) noexcept
{
	const auto clamped = std::clamp(percent, 0, 100);
	// Stereo cold path hardcodes $4000 for the 50% factory mix.
	if (clamped == 50)
		return 0x4000U;
	return scaleWord(static_cast<std::uint16_t>(clamped));
}

inline void writeCell(tms32010::Core &core, std::uint16_t address, std::uint16_t value) noexcept
{
	if (address < core.data().size())
		core.data()[address] = value;
}

inline std::uint16_t scaleWordSmooth(float control, float minimum, float maximum) noexcept
{
	const float clamped = std::clamp(control, minimum, maximum);
	const int lo = static_cast<int>(std::floor(clamped));
	const int hi = static_cast<int>(std::ceil(clamped));
	const auto scaleLo = scaleWord(rawWord(lo));
	if (lo == hi)
		return scaleLo;
	const auto scaleHi = scaleWord(rawWord(hi));
	const float frac = clamped - static_cast<float>(lo);
	const auto loSigned = static_cast<float>(signedWord(scaleLo));
	const auto hiSigned = static_cast<float>(signedWord(scaleHi));
	return rawWord(static_cast<std::int64_t>(std::lround(loSigned + (hiSigned - loSigned) * frac)));
}

inline void computeLengthTaps(float length, std::array<std::uint16_t, 12> &taps) noexcept
{
	const auto scale = scaleWordSmooth(length, 1.0f, 100.0f);
	for (std::size_t i = 0; i < kUpgradeTapStaging.size(); ++i)
	{
		taps[i] = rawWord(
			static_cast<std::uint32_t>(q15Multiply(kUpgradeTapStaging[i], scale)) + 1U);
	}
}

inline void publishLength(std::array<tms32010::Core, 3> &cores, int length) noexcept
{
	std::array<std::uint16_t, 12> taps{};
	computeLengthTaps(static_cast<float>(length), taps);
	for (std::size_t i = 0; i < taps.size(); ++i)
		writeCell(cores[2], static_cast<std::uint16_t>(0x1EU + i), taps[i]);
}

inline void publishLengthTaps(
	std::array<tms32010::Core, 3> &cores,
	const std::array<std::uint16_t, 12> &taps) noexcept
{
	for (std::size_t i = 0; i < taps.size(); ++i)
		writeCell(cores[2], static_cast<std::uint16_t>(0x1EU + i), taps[i]);
}

inline void publishDiffusor(std::array<tms32010::Core, 3> &cores, int diffusor) noexcept
{
	const auto amplitude = lowMultiply(clampControl(diffusor, 0, 100), 0x0140U);
	const auto opposite = rawWord(-static_cast<std::int64_t>(amplitude));
	const auto complement = rawWord(
		0x7FFF - static_cast<std::int64_t>(q15Multiply(amplitude, amplitude)));
	for (std::uint16_t i = 0; i < 4; ++i)
	{
		writeCell(cores[1], static_cast<std::uint16_t>(0x12U + i), amplitude);
		writeCell(cores[1], static_cast<std::uint16_t>(0x16U + i), opposite);
		writeCell(cores[1], static_cast<std::uint16_t>(0x1AU + i), complement);
	}
}

inline void publishWidth(std::array<tms32010::Core, 3> &cores, int width) noexcept
{
	const auto scale = scaleWord(clampControl(width, -100, 100));
	for (std::size_t i = 0; i < kUpgradeWidthA.size(); ++i)
	{
		const auto base = lowMultiply(kUpgradeWidthA[i], 11U);
		const auto term = q15Multiply(lowMultiply(kUpgradeWidthA[i], kUpgradeWidthB[i]), scale);
		writeCell(cores[0], static_cast<std::uint16_t>(0x1EU + i),
			rawWord(static_cast<std::int64_t>(base) - term));
		writeCell(cores[0], static_cast<std::uint16_t>(0x32U + i),
			rawWord(static_cast<std::uint32_t>(base) + term));
	}
}

inline void publishFeedback(std::array<tms32010::Core, 3> &cores, int feedback) noexcept
{
	writeCell(cores[1], 0x42U, scaleWord(clampControl(feedback, -100, 99)));
}

inline void publishMix(
	std::array<tms32010::Core, 3> &cores,
	int leftMix,
	int rightMix) noexcept
{
	const auto left = mixWord(leftMix);
	const auto right = mixWord(rightMix);
	writeCell(cores[1], 0x40U, left);
	writeCell(cores[1], 0x41U, right);
	// Recurrent handoff seeds T from D40; keep it coherent after live edits.
	cores[1].state().t = left;
}

}  // namespace ultratap_detail

inline bool applyUltraTapMaster(
	std::array<tms32010::Core, 3> &cores,
	UltraTapMasterState &state,
	UltraTapMaster master,
	int value) noexcept
{
	using namespace ultratap_detail;
	switch (master)
	{
	case UltraTapMaster::leftMix:
		state.leftMix = static_cast<std::int16_t>(std::clamp(value, 0, 100));
		publishMix(cores, state.leftMix, state.rightMix);
		return true;
	case UltraTapMaster::rightMix:
		state.rightMix = static_cast<std::int16_t>(std::clamp(value, 0, 100));
		publishMix(cores, state.leftMix, state.rightMix);
		return true;
	case UltraTapMaster::length:
		state.length = static_cast<std::int16_t>(std::clamp(value, 1, 100));
		publishLength(cores, state.length);
		return true;
	case UltraTapMaster::diffusor:
		state.diffusor = static_cast<std::int16_t>(std::clamp(value, 0, 100));
		publishDiffusor(cores, state.diffusor);
		return true;
	case UltraTapMaster::width:
		state.width = static_cast<std::int16_t>(std::clamp(value, -100, 100));
		publishWidth(cores, state.width);
		return true;
	case UltraTapMaster::feedback:
		state.feedback = static_cast<std::int16_t>(std::clamp(value, -100, 99));
		publishFeedback(cores, state.feedback);
		return true;
	}
	return false;
}

inline void publishAllUltraTapMasters(
	std::array<tms32010::Core, 3> &cores,
	const UltraTapMasterState &state) noexcept
{
	using namespace ultratap_detail;
	publishMix(cores, state.leftMix, state.rightMix);
	publishLength(cores, state.length);
	publishDiffusor(cores, state.diffusor);
	publishWidth(cores, state.width);
	publishFeedback(cores, state.feedback);
}

}  // namespace h3000::universal

#endif  // H3000_ULTRATAP_MASTERS_HPP
