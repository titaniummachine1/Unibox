#include "AutoParty.h"
#include "PartyRules.h"
#include "../../Players/PlayerUtils.h"
#include "../NamedPipe/NamedPipe.h"
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <charconv>

using namespace Vars::Misc::AutoParty;

void CAutoParty::RemoveRegistryFile()
{
	std::error_code error;
	if (!m_sRegistryFile.empty())
	{
		std::filesystem::remove(m_sRegistryFile, error);
		std::filesystem::remove(m_sRegistryFile + ".tmp", error);
	}
	m_sRegistryFile.clear();
}

std::vector<uint32_t> CAutoParty::PartyAccounts() const
{
	std::vector<uint32_t> accounts;
	for (const auto& [id, peer] : m_mIpcPeers)
		if (peer.party) accounts.push_back(id);
	return accounts;
}

void CAutoParty::ServiceIpc()
{
	using Clock = std::chrono::steady_clock;
	const uint32_t self = I::SteamUser && I::SteamUser->BLoggedOn() ? I::SteamUser->GetSteamID().GetAccountID() : 0;
	const bool active = Enabled.Value && !G::Unload && self && (AutoFriendIpc.Value || IpcParty.Value);
	if (m_tFriendJob.valid() && m_tFriendJob.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
	{
		const auto result = m_tFriendJob.get();
		if (active && AutoFriendIpc.Value && result.self == self && m_uFriendSelf == self)
		{
			if (!result.localLink.empty()) { m_sFriendLink = result.localLink; m_tFriendCreated = Clock::now(); }
			if (const auto it = m_mIpcPeers.find(result.added); it != m_mIpcPeers.end()) it->second.added = true;
			if (!result.error.empty())
			{
				m_tFriendAttempt = Clock::now() + std::chrono::minutes(5);
				if (Vars::Misc::AutoParty::Log.Value) SDK::Output("AutoParty", result.error.c_str(), WARNING_COLOR, OUTPUT_CONSOLE);
			}
		}
	}
	if (!active || m_uFriendSelf != self)
	{
		RemoveRegistryFile();
		m_mIpcPeers.clear();
		m_sFriendLink.clear();
		m_tIpcService = m_tFriendAttempt = {};
		m_uFriendSelf = self;
		if (!active) return;
	}
	const auto now = Clock::now();
	if (now < m_tIpcService) return;
	m_tIpcService = now + std::chrono::seconds(10);
	try
	{
		// Same-user opt-in discovery while no Uniboxik panel/relay exists. Do not share publicly.
		const auto directory = FriendLinkDirectory.Value.empty() ? std::filesystem::temp_directory_path() / "unibox-autoparty" : std::filesystem::path(FriendLinkDirectory.Value);
		std::filesystem::create_directories(directory);
		const auto file = directory / std::format("{}.{}.peer", self, GetCurrentProcessId());
		if (m_sRegistryFile != file.string()) { RemoveRegistryFile(); m_sRegistryFile = file.string(); }
		const auto temporary = std::filesystem::path(file.string() + ".tmp");
		{
			std::ofstream out(temporary, std::ios::trunc);
			out << "1 " << self << ' ' << (IpcParty.Value ? 1 : 0) << ' ' << (AutoFriendIpc.Value && !m_sFriendLink.empty() ? m_sFriendLink : "-") << '\n';
			out.close();
			if (!out) throw std::runtime_error("registry write");
		}
		if (!MoveFileExW(temporary.c_str(), file.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
		{
			std::error_code error;
			std::filesystem::remove(temporary, error);
			throw std::runtime_error("registry replace");
		}
		std::unordered_map<uint32_t, IpcPeer> peers;
		const auto fileNow = std::filesystem::file_time_type::clock::now();
		size_t visited = 0;
		for (const auto& entry : std::filesystem::directory_iterator(directory))
		{
			if (++visited > 1024 || peers.size() == 255) break;
			std::error_code error;
			if (!std::filesystem::is_regular_file(entry.symlink_status(error)) || error || entry.path().extension() != ".peer") continue;
			if (entry.file_size(error) > 512 || error) continue;
			const auto stamp = entry.last_write_time(error);
			if (error) continue; // Peers may remove their record while discovery is scanning.
			const auto age = fileNow - stamp;
			if (age > std::chrono::seconds(90) || age < -std::chrono::seconds(5)) continue;
			std::ifstream in(entry.path());
			uint32_t account = 0;
			std::string version, accountText, party, link, extra;
			if (!(in >> version >> accountText >> party >> link) || in >> extra || version != "1" || (party != "0" && party != "1")) continue;
			const auto parsed = std::from_chars(accountText.data(), accountText.data() + accountText.size(), account);
			if (parsed.ec != std::errc{} || parsed.ptr != accountText.data() + accountText.size() || !account || account == self) continue;
			if (link != "-" && SteamFriendLinks::LinkAccount(link) != account) continue;
			auto& peer = peers[account];
			if (const auto it = m_mIpcPeers.find(account); it != m_mIpcPeers.end()) peer = it->second;
			peer.link = { account, link == "-" ? "" : link };
			peer.party = party == "1";
		}
		m_mIpcPeers.swap(peers);
	}
	catch (...)
	{
		RemoveRegistryFile();
		m_mIpcPeers.clear(); // Never retain peers indefinitely after losing discovery.
		if (Debug.Value) SDK::Output("AutoParty", "Shared bot registry unavailable; check Friend link directory", WARNING_COLOR, OUTPUT_CONSOLE);
		return;
	}
	if (!AutoFriendIpc.Value || m_tFriendJob.valid() || now < m_tFriendAttempt) return;
	const bool create = m_sFriendLink.empty() || now - m_tFriendCreated > std::chrono::minutes(30);
	SteamFriendLinks::Link redeem;
	if (!create)
	{
		auto selected = m_mIpcPeers.end();
		for (auto it = m_mIpcPeers.begin(); it != m_mIpcPeers.end(); ++it)
		{
			auto& peer = it->second;
			if (peer.added || peer.link.url.empty() || now < peer.retry) continue;
			if (selected == m_mIpcPeers.end() || peer.retry < selected->second.retry) selected = it;
		}
		if (selected == m_mIpcPeers.end()) return;
		selected->second.retry = now + std::chrono::minutes(5);
		redeem = selected->second.link;
	}
	m_tFriendAttempt = now + std::chrono::seconds(30);
	try { m_tFriendJob = std::async(std::launch::async, SteamFriendLinks::Exchange, self, create, redeem); }
	catch (...) { m_tFriendAttempt = now + std::chrono::minutes(5); }
}

void CAutoParty::Shutdown()
{
	if (m_tFriendJob.valid()) { m_tFriendJob.wait(); m_tFriendJob = {}; }
	RemoveRegistryFile();
	m_mIpcPeers.clear();
	m_sFriendLink.clear();
	m_uFriendSelf = 0;
}

void CAutoParty::RefreshHosts()
{
	if (m_sHostText == Hosts.Value) return;
	m_sHostText = Hosts.Value;
	m_vHosts = PartyRules::ParseHosts(m_sHostText);
	m_uNextHost = 0;
}

void CAutoParty::SetJoinMode(int iMode)
{
	auto pMode = H::ConVars.FindVar("tf_party_join_request_mode");
	if (!pMode || pMode->GetInt() == iMode) return;
	I::EngineClient->ClientCmd_Unrestricted(iMode == 2 ? "tf_party_join_request_mode 2" : "tf_party_join_request_mode 0");
	if (Debug.Value) SDK::Output("AutoParty", iMode == 2 ? "Locking party" : "Unlocking party", INFO_COLOR, OUTPUT_CONSOLE);
}

bool CAutoParty::Kick(uint64_t uSteamId, const char* szReason)
{
	if (!S::CTFPartyClient_KickPlayer() || !I::TFPartyClient->KickPlayer(uSteamId)) return false;
	const auto sMessage = std::format("Removing account {} from party: {}", static_cast<uint32_t>(uSteamId), szReason);
	if (Vars::Misc::AutoParty::Log.Value) SDK::Output("AutoParty", sMessage.c_str(), INFO_COLOR, OUTPUT_CONSOLE);
	if (MessageKicks.Value) I::TFPartyClient->SendPartyChat(sMessage.c_str());
	return true;
}

bool CAutoParty::AllowPartyWith(uint64_t uSteamId)
{
	if (G::Unload || !Enabled.Value || !I::SteamUser) return false;
	const uint32_t uSelf = I::SteamUser->GetSteamID().GetAccountID();
	if (!I::SteamUser->BLoggedOn() || !uSelf || !PartyRules::IsPeer(uSteamId, uSelf)) return false;
	const uint32_t uAccount = static_cast<uint32_t>(uSteamId);
	if (IpcParty.Value)
	{
		if (const auto it = m_mIpcPeers.find(uAccount); it != m_mIpcPeers.end() && it->second.party) return true;
	}
	if (!AllowKnownPeers.Value) return false;
	RefreshHosts();
	if (PartyRules::Contains(m_vHosts, uAccount)) return true;
#ifdef TEXTMODE
	return AllowPipePeers.Value && F::NamedPipe.IsLocalBot(uAccount);
#else
	return false;
#endif
}

bool CAutoParty::AllowInvite(uint64_t uSteamId)
{
	if (!AllowPartyWith(uSteamId) || !I::TFPartyClient) return false;
	const auto pParty = I::TFPartyClient->GetParty();
	if (!pParty) return !PartyRules::IsFull(1, MaxSize.Value);
	const int iMembers = static_cast<int>(pParty->GetNumMembers());
	return I::TFPartyClient->BIsLocalPlayerLeader() && iMembers >= 1 && iMembers <= 6
		&& !PartyRules::IsFull(iMembers, MaxSize.Value);
}

void CAutoParty::Run()
{
	ServiceIpc();
	if (!Enabled.Value || G::Unload)
	{
		m_tLastRun = {};
		return;
	}
	if (!I::EngineClient || !I::TFPartyClient || !I::SteamUser || !I::SteamUser->BLoggedOn()) return;
	const auto tNow = std::chrono::steady_clock::now();
	if (m_tLastRun != std::chrono::steady_clock::time_point{}
		&& tNow - m_tLastRun < std::chrono::seconds(std::clamp(Interval.Value, 5, 3600))) return;
	m_tLastRun = tNow;
	RefreshHosts();

	const uint32_t uSelf = I::SteamUser->GetSteamID().GetAccountID();
	if (!uSelf) return;
	auto vHosts = m_vHosts;
	if (vHosts.empty() && IpcParty.Value)
		vHosts.push_back(SteamFriendLinks::GroupHost(PartyAccounts(), uSelf, MaxSize.Value));
	if (vHosts.empty()) return; // Explicit hosts, or an opted-in local bot group, are required.
	const bool bHost = PartyRules::Contains(vHosts, uSelf);
	const auto pParty = I::TFPartyClient->GetParty();
	const int iMembers = pParty ? static_cast<int>(pParty->GetNumMembers()) : 1;
	if (iMembers < 1 || iMembers > 6) return;
	const bool bLeader = !pParty || I::TFPartyClient->BIsLocalPlayerLeader();
	const int iMaximum = PartyRules::Maximum(MaxSize.Value);

	if (iMembers == 1 && !bHost)
	{
		// One host request per interval, rotating through the configured list.
		if (!S::CTFPartyClient_BRequestJoinPlayer()) return;
		for (size_t i = 0; i < vHosts.size(); ++i)
		{
			const uint32_t uHost = vHosts[m_uNextHost++ % vHosts.size()];
			if (uHost == uSelf) continue;
			I::TFPartyClient->BRequestJoinPlayer(PartyRules::SteamId(uHost), false);
			break;
		}
		return;
	}
	if (AutoLeave.Value && pParty && iMembers > 1)
	{
		int iOffline = 0;
		for (int i = 0; i < iMembers; ++i)
		{
			bool bOnline = false;
			if (!I::TFPartyClient->ReadMemberOnline(i, bOnline)) return;
			if (!bOnline) ++iOffline;
		}
		if (iOffline)
		{
			if (Vars::Misc::AutoParty::Log.Value)
				SDK::Output("AutoParty", std::format("Leaving party: {}/{} members offline", iOffline, iMembers).c_str(), INFO_COLOR, OUTPUT_CONSOLE);
			I::EngineClient->ClientCmd_Unrestricted("tf_party_leave");
			if (bLeader && AutoUnlock.Value) SetJoinMode(0);
			return;
		}
	}
	if (bHost && !bLeader)
	{
		if (Vars::Misc::AutoParty::Log.Value) SDK::Output("AutoParty", "Designated host leaving a party it does not lead", INFO_COLOR, OUTPUT_CONSOLE);
		I::EngineClient->ClientCmd_Unrestricted("tf_party_leave");
		if (AutoUnlock.Value) SetJoinMode(0);
		return;
	}
	if (!bHost)
	{
		if (AutoLock.Value) SetJoinMode(2);
		return;
	}

	if (PartyRules::IsFull(iMembers, iMaximum))
	{
		if (AutoLock.Value) SetJoinMode(2);
	}
	else if (AutoUnlock.Value) SetJoinMode(0);
	if (!pParty) return;

	// Snapshot first; GC updates can change the member list after a kick is sent.
	std::vector<uint64_t> vPeers;
	for (int i = 0; i < iMembers; ++i)
	{
		CSteamID tMember;
		if (!pParty->GetMember(&tMember, i)) return;
		const uint64_t uId = tMember.ConvertToUint64();
		if (PartyRules::IsPeer(uId, uSelf) && std::find(vPeers.begin(), vPeers.end(), uId) == vPeers.end())
			vPeers.push_back(uId);
	}
	const int iRageTag = KickRage.Value ? F::PlayerUtils.GetTag("RAGE") : -1;
	if (iRageTag >= 0)
	{
		bool bKicked = false;
		for (const auto uId : vPeers)
			if (F::PlayerUtils.HasTag(static_cast<uint32_t>(uId), iRageTag))
				bKicked |= Kick(uId, "RAGE tag");
		if (bKicked) return; // Do not trim extra members using a now-stale count.
	}
	int iExcess = iMembers - iMaximum;
	for (auto it = vPeers.rbegin(); it != vPeers.rend() && iExcess > 0; ++it)
		if (Kick(*it, "party size limit")) --iExcess;
}
