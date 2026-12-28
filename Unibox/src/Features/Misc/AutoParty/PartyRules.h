#pragma once
#include <algorithm>
#include <charconv>
#include <cstdint>
#include <string_view>
#include <vector>

namespace PartyRules
{
	inline std::vector<uint32_t> ParseHosts(std::string_view sText)
	{
		std::vector<uint32_t> vHosts;
		constexpr std::string_view sSeparators = ", \t\r\n";
		while (!sText.empty() && vHosts.size() < 64)
		{
			const size_t uStart = sText.find_first_not_of(sSeparators);
			if (uStart == std::string_view::npos) break;
			sText.remove_prefix(uStart);
			const size_t uEnd = sText.find_first_of(sSeparators);
			const auto sToken = sText.substr(0, uEnd);
			uint32_t uId = 0;
			const auto tResult = std::from_chars(sToken.data(), sToken.data() + sToken.size(), uId);
			if (tResult.ec == std::errc{} && tResult.ptr == sToken.data() + sToken.size() && uId
				&& std::find(vHosts.begin(), vHosts.end(), uId) == vHosts.end())
				vHosts.push_back(uId);
			if (uEnd == std::string_view::npos) break;
			sText.remove_prefix(uEnd);
		}
		return vHosts;
	}

	inline bool Contains(const std::vector<uint32_t>& vIds, uint32_t uId)
	{
		return uId && std::find(vIds.begin(), vIds.end(), uId) != vIds.end();
	}

	inline constexpr uint64_t SteamId(uint32_t uId) { return 0x0110000100000000ull | uId; }
	inline constexpr bool IsPeer(uint64_t uSteamId, uint32_t uSelf)
	{
		return static_cast<uint32_t>(uSteamId) && static_cast<uint32_t>(uSteamId) != uSelf
			&& (uSteamId & 0xFFFFFFFF00000000ull) == 0x0110000100000000ull;
	}
	inline int Maximum(int iConfigured) { return std::clamp(iConfigured, 1, 6); }
	inline bool IsFull(int iMembers, int iMaximum) { return iMembers >= Maximum(iMaximum); }
}
