#pragma once
#include "../../../SDK/SDK.h"
#include <chrono>
#include <future>
#include <unordered_map>
#include "SteamFriendLinks.h"

class CAutoParty
{
	std::string m_sHostText;
	std::vector<uint32_t> m_vHosts;
	size_t m_uNextHost = 0;
	std::chrono::steady_clock::time_point m_tLastRun{};
	struct IpcPeer
	{
		SteamFriendLinks::Link link;
		bool party = false, added = false;
		std::chrono::steady_clock::time_point retry{};
	};
	std::unordered_map<uint32_t, IpcPeer> m_mIpcPeers;
	std::future<SteamFriendLinks::Result> m_tFriendJob;
	std::string m_sFriendLink, m_sRegistryFile;
	uint32_t m_uFriendSelf = 0;
	std::chrono::steady_clock::time_point m_tIpcService{}, m_tFriendAttempt{}, m_tFriendCreated{};
	void ServiceIpc();
	void RemoveRegistryFile();
	std::vector<uint32_t> PartyAccounts() const;
	void RefreshHosts();
	void SetJoinMode(int iMode);
	bool Kick(uint64_t uSteamId, const char* szReason);

public:
	void Run();
	void Shutdown();
	bool AllowPartyWith(uint64_t uSteamId);
	bool AllowInvite(uint64_t uSteamId);
};

ADD_FEATURE(CAutoParty, AutoParty);
