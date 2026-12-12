#pragma once
#include "../../../SDK/SDK.h"
#include <cstdio>
#include <cstring>
#include <deque>
#include <format>
#include <string>
#include <vector>
#include <filesystem>

class CCombatTelemetry
{
public:
	struct TickSnap_t
	{
		int m_iTickCount = 0;
		float m_flCurTime = 0.f;
		int m_iCmdNum = 0;
		int m_iSequenceNum = 0;
		int m_iCmdTickCount = 0;
		int m_iTickBase = 0;
		int m_iShiftedTicks = 0;
		int m_iShiftedGoal = 0;
		int m_iChoked = 0;
		bool m_bWarp = false;
		bool m_bSendPacket = false;
		bool m_bPSilent = false;
		int m_iAttacking = 0;
		int m_iButtons = 0;
		Vec3 m_vLocalPos = {};
		Vec3 m_vLocalVel = {};
		Vec3 m_vCmdView = {};
		Vec3 m_vEngineView = {};
		bool m_bInCharge = false;
		float m_flChargeMeter = 0.f;
		float m_flSmackTime = -1.f;
		int m_iChargeState = 0;
		bool m_bWarpCommit = false;
		int m_iWarpStep = 0;
		bool m_bTrickCommit = false;
		int m_iTrickLeft = 0;
		int m_iTrickBonus = 0;
		int m_iTargetEnt = -1;
		Vec3 m_vTargetPos = {};
		float m_flTargetYaw = 0.f;
		float m_flTargetDist = 0.f;
	};

private:
	static constexpr size_t kPreTicks = 66;
	static constexpr int kPostTicks = 66;

	std::deque<TickSnap_t> m_vRing;
	std::vector<std::string> m_vSessionLines;
	bool m_bCapturing = false;
	int m_iPostRemain = 0;
	int m_iSessionId = 0;
	char m_szSessionTag[64] = {};

	static constexpr const char* kDiskPath = "C:\\gitProjects\\amalgam-unibox\\output\\combat_telemetry.jsonl";
	static constexpr const char* kDiskTmpPath = "C:\\gitProjects\\amalgam-unibox\\output\\combat_telemetry.jsonl.tmp";
	static constexpr size_t kDiskTrimAt = 8u << 20;
	static constexpr size_t kDiskKeep = 4u << 20;

	static size_t& DiskBytes()
	{
		static size_t s_uBytes = 0;
		static bool s_bInit = false;
		if (!s_bInit)
		{
			s_bInit = true;
			std::error_code ec;
			const auto sz = std::filesystem::file_size(kDiskPath, ec);
			s_uBytes = ec ? 0 : static_cast<size_t>(sz);
		}
		return s_uBytes;
	}

	// Cap the telemetry file at ~1 MB: once past the cap, drop the oldest
	// lines and keep only the newest ~512 KB (rewritten via a temp file).
	// Without this the RC hold's per-tick sessions grew the file unbounded
	// and every post-mortem grep got slower.
	static void TrimDiskIfNeeded()
	{
		if (DiskBytes() <= kDiskTrimAt)
			return;
		FILE* pIn = nullptr;
		if (fopen_s(&pIn, kDiskPath, "rb") != 0 || !pIn)
		{
			DiskBytes() = 0;
			return;
		}
		bool bTrimmed = false;
		// Seek from the REAL file size, never the in-memory counter: any
		// desync (fallback-path writes also increment it, external
		// truncation) lands the seek past EOF, reads an empty tail, and
		// the rewrite then wipes the newest logs with the oldest.
		std::error_code ecSz;
		const size_t uRealSize = static_cast<size_t>(std::filesystem::file_size(kDiskPath, ecSz));
		if (ecSz || uRealSize <= kDiskKeep)
		{
			DiskBytes() = ecSz ? 0 : uRealSize;
			fclose(pIn);
			return;
		}
		if (fseek(pIn, static_cast<long>(uRealSize - kDiskKeep), SEEK_SET) == 0)
		{
			int c = fgetc(pIn);
			while (c != EOF && c != '\n')
				c = fgetc(pIn);
			std::string sTail;
			char buf[8192];
			size_t n = 0;
			while ((n = fread(buf, 1, sizeof(buf), pIn)) > 0)
				sTail.append(buf, n);
			fclose(pIn);
			FILE* pOut = nullptr;
			if (fopen_s(&pOut, kDiskTmpPath, "wb") == 0 && pOut)
			{
				fwrite(sTail.data(), 1, sTail.size(), pOut);
				fclose(pOut);
				std::error_code ec;
				std::filesystem::remove(kDiskPath, ec);
				std::filesystem::rename(kDiskTmpPath, kDiskPath, ec);
				if (!ec)
				{
					DiskBytes() = sTail.size();
					bTrimmed = true;
				}
			}
		}
		else
			fclose(pIn);
		if (!bTrimmed)
			DiskBytes() = uRealSize;   // resync: counter lied, trust the file
	}

	static void AppendLineToDisk(const char* szLine)
	{
		FILE* pFile = nullptr;
		if (fopen_s(&pFile, kDiskPath, "ab") != 0 || !pFile)
		{
			if (fopen_s(&pFile, "combat_telemetry.jsonl", "ab") != 0 || !pFile)
				return;
		}
		const size_t uLen = strlen(szLine);
		fwrite(szLine, 1, uLen, pFile);
		fputc('\n', pFile);
		fclose(pFile);
		DiskBytes() += uLen + 1;
		TrimDiskIfNeeded();
	}

	static std::string FormatSnap(int iSession, const TickSnap_t& t)
	{
		return std::format(
			"{{\"sid\":{},\"kind\":\"tick\",\"tc\":{},\"ct\":{:.4f},\"cmd\":{},\"seq\":{},\"ctc\":{},\"tb\":{},\"shift\":{},\"goal\":{},\"choke\":{},\"warp\":{},\"send\":{},\"psil\":{},\"atk\":{},\"btn\":{},\"pos\":[{:.2f},{:.2f},{:.2f}],\"vel\":[{:.1f},{:.1f},{:.1f}],\"cang\":[{:.2f},{:.2f}],\"eang\":[{:.2f},{:.2f}],\"chg\":{},\"meter\":{:.1f},\"smack\":{:.4f},\"cst\":{},\"wcom\":{},\"wstep\":{},\"tcom\":{},\"tleft\":{},\"tbon\":{},\"tent\":{},\"tpos\":[{:.2f},{:.2f},{:.2f}],\"tyaw\":{:.2f},\"tdist\":{:.2f}}}",
			iSession, t.m_iTickCount, t.m_flCurTime, t.m_iCmdNum, t.m_iSequenceNum, t.m_iCmdTickCount,
			t.m_iTickBase, t.m_iShiftedTicks, t.m_iShiftedGoal, t.m_iChoked,
			t.m_bWarp ? 1 : 0, t.m_bSendPacket ? 1 : 0, t.m_bPSilent ? 1 : 0, t.m_iAttacking, t.m_iButtons,
			t.m_vLocalPos.x, t.m_vLocalPos.y, t.m_vLocalPos.z,
			t.m_vLocalVel.x, t.m_vLocalVel.y, t.m_vLocalVel.z,
			t.m_vCmdView.x, t.m_vCmdView.y, t.m_vEngineView.x, t.m_vEngineView.y,
			t.m_bInCharge ? 1 : 0, t.m_flChargeMeter, t.m_flSmackTime, t.m_iChargeState,
			t.m_bWarpCommit ? 1 : 0, t.m_iWarpStep, t.m_bTrickCommit ? 1 : 0, t.m_iTrickLeft, t.m_iTrickBonus,
			t.m_iTargetEnt, t.m_vTargetPos.x, t.m_vTargetPos.y, t.m_vTargetPos.z, t.m_flTargetYaw, t.m_flTargetDist
		);
	}

	void Flush()
	{
		if (m_vSessionLines.empty())
			return;
		FILE* pFile = nullptr;
		if (fopen_s(&pFile, "C:\\gitProjects\\amalgam-unibox\\output\\combat_telemetry.jsonl", "ab") != 0 || !pFile)
		{
			if (fopen_s(&pFile, "combat_telemetry.jsonl", "ab") != 0 || !pFile)
			{
				m_vSessionLines.clear();
				return;
			}
		}
		for (const auto& s : m_vSessionLines)
		{
			fwrite(s.data(), 1, s.size(), pFile);
			fputc('\n', pFile);
			DiskBytes() += s.size() + 1;
		}
		fclose(pFile);
		TrimDiskIfNeeded();
		m_vSessionLines.clear();
	}

public:
	bool IsCapturing() const { return m_bCapturing; }

	void Trigger(const char* szTag, const std::string& sDetail)
	{
		if (!m_bCapturing)
		{
			m_bCapturing = true;
			m_iSessionId++;
			snprintf(m_szSessionTag, sizeof(m_szSessionTag), "%s", szTag ? szTag : "event");
			m_vSessionLines.clear();
			m_vSessionLines.push_back(std::format("{{\"sid\":{},\"kind\":\"start\",\"tag\":\"{}\",\"pre\":{},\"detail\":{}}}",
				m_iSessionId, m_szSessionTag, m_vRing.size(), sDetail.empty() ? "{}" : sDetail));
			for (const auto& tPre : m_vRing)
				m_vSessionLines.push_back(FormatSnap(m_iSessionId, tPre));
		}
		else
		{
			m_vSessionLines.push_back(std::format("{{\"sid\":{},\"kind\":\"event\",\"tag\":\"{}\",\"tc\":{},\"detail\":{}}}",
				m_iSessionId, szTag ? szTag : "event", I::GlobalVars ? I::GlobalVars->tickcount : 0, sDetail.empty() ? "{}" : sDetail));
		}
		m_iPostRemain = kPostTicks;
	}

	// Immediate disk append even while capturing (session buffer flushes can be
	// lost on unload; abort-path diagnostics must survive).
	void LogEventNow(const char* szTag, const std::string& sDetail)
	{
		const std::string sLine = std::format("{{\"sid\":0,\"kind\":\"event\",\"tag\":\"{}\",\"tc\":{},\"detail\":{}}}",
			szTag ? szTag : "event", I::GlobalVars ? I::GlobalVars->tickcount : 0, sDetail.empty() ? "{}" : sDetail);
		AppendLineToDisk(sLine.c_str());
	}

	void LogEvent(const char* szTag, const std::string& sDetail)
	{
		const std::string sLine = std::format("{{\"sid\":{},\"kind\":\"event\",\"tag\":\"{}\",\"tc\":{},\"detail\":{}}}",
			m_bCapturing ? m_iSessionId : 0, szTag ? szTag : "event", I::GlobalVars ? I::GlobalVars->tickcount : 0, sDetail.empty() ? "{}" : sDetail);
		if (m_bCapturing)
			m_vSessionLines.push_back(sLine);
		else
			AppendLineToDisk(sLine.c_str());
	}

	void RecordTick(const TickSnap_t& tSnap, bool bActiveBurst)
	{
		m_vRing.push_back(tSnap);
		while (m_vRing.size() > kPreTicks)
			m_vRing.pop_front();

		if (!m_bCapturing)
			return;

		m_vSessionLines.push_back(FormatSnap(m_iSessionId, tSnap));
		if (bActiveBurst)
		{
			m_iPostRemain = kPostTicks;
			if (m_vSessionLines.size() > 600)
				Flush();
		}
		else if (--m_iPostRemain <= 0)
		{
			m_vSessionLines.push_back(std::format("{{\"sid\":{},\"kind\":\"end\",\"tag\":\"{}\"}}", m_iSessionId, m_szSessionTag));
			Flush();
			m_bCapturing = false;
		}
	}
};

inline CCombatTelemetry g_CombatTelemetry;
