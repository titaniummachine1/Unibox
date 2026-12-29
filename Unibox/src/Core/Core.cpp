#include "Core.h"

#include "../Features/Players/SteamProfileCache.h"
#include "../Features/Misc/TelemetryBlocker/TelemetryBlocker.h"
#include "../Features/Misc/Radio/Radio.h"
#include "../Features/Misc/AutoTranslate/AutoTranslate.h"

#include "../SDK/SDK.h"
#include "../BytePatches/BytePatches.h"
#include "../Features/Configs/Configs.h"
#include "../Features/ImGui/Menu/Menu.h"
#include "../Features/EnginePrediction/EnginePrediction.h"
#include "../Features/BoneReconst/BoneReconst.h"
#include "../Features/World/World.h"
#ifdef _DEBUG
#include "../Features/Simulation/NeuralPrediction/NeuralPrediction.h"
#endif
#include "../Features/Visuals/Materials/Materials.h"
#ifndef TEXTMODE
#include "../Features/Visuals/SkinChanger/SkinChanger.h"
#endif
#include "../Features/Visuals/Visuals.h"
#include "../Features/Spectate/Spectate.h"
#include "../Features/NavBot/NavEngine.h"
#include "../Features/Misc/AutoParty/AutoParty.h"
#include "../Features/Commands/Commands.h"
#include "../Features/NavBotV2/NavEngineV2.h"
#include "../Features/NavBot/Objectives.h"
#include "../Features/NavBot/WorldTracker.h"
#include "../Features/NavBot/Jobs/NavBotJobs.h"
#ifndef TEXTMODE
#include "../Features/ImGui/Overlay/CaptureOverlay.h"
#include "../Features/ImGui/Render.h"
#include "../Features/Visuals/Chams/D3DMaterials.h"
#include "../Features/Visuals/Glow/Glow.h"
#include "../Features/Visuals/Zelensky/ZelenskyMode.h"
#endif
#include "../SDK/Events/Events.h"
#include "../Utils/Hooks/Hooks.h"
#include "../Utils/Log/Log.h"
#ifdef TEXTMODE
#include "../Features/Misc/NamedPipe/NamedPipe.h"
#endif
#include "../Utils/Hash/FNV1A.h"
#include "../Utils/AmalgamCli.h"
#ifndef TEXTMODE
#include <atomic>
#include <condition_variable>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#endif

#include <Psapi.h>
#include <TlHelp32.h>

static inline std::string GetProcessName(DWORD dwProcessID)
{
	HANDLE hProcess = OpenProcess(PROCESS_QUERY_INFORMATION | PROCESS_VM_READ, FALSE, dwProcessID);
	if (!hProcess)
		return "";

	char buffer[MAX_PATH] = {};
	const bool bGotName = GetModuleBaseName(hProcess, nullptr, buffer, sizeof(buffer) / sizeof(char)) != 0;
	CloseHandle(hProcess);
	return bGotName ? buffer : "";
}

static inline void CheckDXLevel()
{
	auto mat_dxlevel = H::ConVars.FindVar("mat_dxlevel");
	const int iDXLevel = mat_dxlevel ? mat_dxlevel->GetInt() : SDK::GetActiveDXLevel();
	if (iDXLevel < 90)
	{
		const char* sMessage = "You are running with graphics options that unibox does not support. It is recommended for -dxlevel to be at least 90.";
		F::Menu.ShowDeferredNotification("Graphics Warning", sMessage);
		SDK::Output("unibox", sMessage, WARNING_COLOR, OUTPUT_CONSOLE | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_WARNING);
	}
}

void CCore::FailLoad(const char* sMessage, bool bLate)
{
	m_bUnload = true;
	if (bLate)
		m_bFailedLate = true;
	else
		m_bFailed = true;
	if (sMessage)
		AppendFailText(sMessage);
}

void CCore::AppendFailText(const char* sMessage)
{
	if (m_ssFailStream.str().empty())
	{
		m_ssFailStream << "Built @ " __DATE__ ", " __TIME__ ", " __CONFIGURATION__ "\n";
		m_ssFailStream << std::format("Time @ {}, {}\n", SDK::GetDate(), SDK::GetTime());
		m_ssFailStream << "\n";
	}

	m_ssFailStream << std::format("{}\n", sMessage);
	SDK::Output(sMessage, nullptr, ERROR_COLOR, OUTPUT_DEBUG);
}

void CCore::LogFailText()
{
	try
	{
		std::ofstream file;
		file.open(F::Configs.m_sConfigPath + "fail_log.txt", std::ios_base::app);
		file << m_ssFailStream.str() + "\n\n\n";
		file.close();

		m_ssFailStream << "\n";
		m_ssFailStream << "Ctrl + C to copy. \n";
		m_ssFailStream << "Logged to unibox\\fail_log.txt. ";
	}
	catch (...) {}
#ifndef TEXTMODE
	SDK::Output("Failed to load", m_ssFailStream.str().c_str(), {}, OUTPUT_DEBUG, nullptr, MB_OK | MB_ICONERROR);
#endif
}

static bool ModulesLoaded(const char*& sPending)
{
#ifndef TEXTMODE
	if (!SDK::GetTeamFortressWindow())
	{
		sPending = "TF2 window";
		return false;
	}
#endif

	if (!GetModuleHandleA("client.dll"))
	{
		sPending = "client.dll";
		return false;
	}

	static constexpr const char* s_aRequiredModules[] = {
		"engine.dll", "server.dll", "tier0.dll", "vstdlib.dll", "vgui2.dll",
		"vguimatsurface.dll", "materialsystem.dll", "inputsystem.dll", "vphysics.dll", "steamclient64.dll"
	};
	for (const char* sModule : s_aRequiredModules)
	{
		if (!GetModuleHandleA(sModule))
		{
			sPending = sModule;
			return false;
		}
	}
	if (!GetModuleHandleA("shaderapidx9.dll") && !GetModuleHandleA("shaderapivk.dll"))
	{
		sPending = "shaderapidx9.dll / shaderapivk.dll";
		return false;
	}

	static bool bCheckedClientMode = false;
	static uintptr_t uClientMode = 0;
	if (!bCheckedClientMode)
	{
		bCheckedClientMode = true;
		uClientMode = U::Memory.FindSignature("client.dll", "48 8B 0D ? ? ? ? 48 8B 10 48 8B 19 48 8B C8 FF 92");
	}
	if (uClientMode && !*reinterpret_cast<void**>(U::Memory.RelToAbs(uClientMode)))
	{
		sPending = "ClientModeShared";
		return false;
	}

	static bool bCheckedRandomStream = false;
	static uintptr_t uRandomStream = 0;
	if (!bCheckedRandomStream)
	{
		bCheckedRandomStream = true;
		uRandomStream = U::Memory.FindSignature("client.dll", "48 8B 05 ? ? ? ? 48 8B F9 48 8B 30 48 8B 01 FF 90 40 09 00 00");
	}
	if (uRandomStream && !*reinterpret_cast<void**>(U::Memory.RelToAbs(uRandomStream)))
	{
		sPending = "UniformRandomStream";
		return false;
	}

	return true;
}

void CCore::Load()
{
	Log::Initialize(F::Configs.m_sConfigPath);
	SDK::Output("unibox", "Starting (built " __DATE__ ", " __TIME__ ", " __CONFIGURATION__ ")", INFO_COLOR, OUTPUT_DEBUG);
	SDK::CInitTimingScope tTotal("Core.Load total");

	if (FNV1A::Hash32(GetProcessName(GetCurrentProcessId()).c_str()) != FNV1A::Hash32Const("tf_win64.exe"))
	{
		FailLoad("Invalid process");
		return;
	}

#ifdef TEXTMODE
	F::NamedPipe.Initialize();
#endif
#ifndef TEXTMODE
	AmalgamCli::Initialize();
#endif

	{
		SDK::Output("init", "Waiting for TF2 modules and client initialization", INFO_COLOR, OUTPUT_DEBUG);
		SDK::CInitTimingScope tWait("Core.Load wait modules");
		float flTime = 0.f;
		const char* sPending = nullptr;
		while (!ModulesLoaded(sPending))
		{
			Sleep(500);
			flTime += 0.5f;
			if (flTime >= 60.f)
			{
				FailLoad(std::format("Failed to load (timed out waiting for {})", sPending ? sPending : "modules").c_str());
				return;
			}
			if (U::KeyHandler.Down(VK_F11, true))
			{
				FailLoad("Cancelled load");
				return;
			}
		}
	}

	bool bSignaturesInitialized = false;
	{
		SDK::CInitTimingScope tSigs("Core.Load signatures");
		bSignaturesInitialized = U::Signatures.Initialize();
		if (!bSignaturesInitialized)
			SDK::Output("init", "Signature initialization failed", ERROR_COLOR, OUTPUT_DEBUG);
	}
	bool bInterfacesInitialized = false;
	{
		SDK::CInitTimingScope tIfaces("Core.Load interfaces");
		bInterfacesInitialized = U::Interfaces.Initialize();
		if (!bInterfacesInitialized)
			SDK::Output("init", "Interface initialization failed", ERROR_COLOR, OUTPUT_DEBUG);
	}
	if (!bSignaturesInitialized || !bInterfacesInitialized)
	{
		FailLoad();
		return;
	}
	CheckDXLevel();

	SDK::Output("init", std::format("mat_dxlevel {}", SDK::GetActiveDXLevel()).c_str(), INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_DEBUG);

	bool bBytePatchesInitialized = false;
	bool bEventsInitialized = false;
	{
		SDK::CInitTimingScope tPatches("Core.Load bytepatches");
		bBytePatchesInitialized = U::BytePatches.Initialize();
	}
	{
		SDK::CInitTimingScope tEvents("Core.Load events");
		bEventsInitialized = H::Events.Initialize();
	}
	if (!bBytePatchesInitialized || !bEventsInitialized)
	{
		SDK::Output("init", !bBytePatchesInitialized && !bEventsInitialized ? "Byte patch and event initialization failed" : !bBytePatchesInitialized ? "Byte patch initialization failed" : "Event initialization failed", ERROR_COLOR, OUTPUT_DEBUG);
		FailLoad(nullptr, true);
		return;
	}

#ifndef TEXTMODE
	F::Materials.RequestLoad();
#endif
	H::ConVars.Modify(Vars::Misc::Exploits::UnlockCVars.Value);
#ifndef TEXTMODE
	{
		SDK::CInitTimingScope tFonts("Core.Load fonts");
		H::Fonts.Reload();
	}
#endif
	const auto sVisualConfig = F::Configs.m_sCurrentVisuals;
	{
		F::Configs.CreatePresets();
		SDK::CInitTimingScope tConfig("Core.Load config");
		const bool bConfigLoaded = F::Configs.LoadConfig(F::Configs.m_sCurrentConfig, false);
		Log::Info("config", "Loaded config '{}' ({})", F::Configs.m_sCurrentConfig, bConfigLoaded ? "ok" : "failed");
		if (!sVisualConfig.empty())
		{
			const bool bVisualLoaded = F::Configs.LoadVisual(sVisualConfig, false);
			Log::Info("config", "Loaded visual config '{}' ({})", sVisualConfig, bVisualLoaded ? "ok" : "failed");
		}
	}
#ifndef TEXTMODE
	F::Render.SetStartupStage(CRender::StartupStage::Features);
#endif
	F::TelemetryBlocker.Initialize();
#ifdef _DEBUG
	F::NeuralPred.Initialize();
#endif
	if (!F::Radio.Startup())
		SDK::Output("Radio", "Failed to initialize audio output", WARNING_COLOR, OUTPUT_CONSOLE | OUTPUT_DEBUG, ICON_MD_WARNING);
	{
		SDK::CInitTimingScope tHooks("Core.Load hooks");
		if (!U::Hooks.Initialize())
		{
			SDK::Output("init", "Hook initialization failed", ERROR_COLOR, OUTPUT_DEBUG);
			FailLoad(nullptr, true);
			return;
		}
	}
	F::NavEngineV2.InstallEntityProxyHooks();
	I::EngineClient->ClientCmd_Unrestricted("exec catexec");
	if (I::EngineClient->IsInGame() && I::BSPData && I::BSPData->numbrushes > 0 && I::MDLCache && I::MDLCache->m_bConnected)
		F::World.Cache();
	SDK::Output("unibox", std::format("Loaded (dxlevel {})", SDK::GetActiveDXLevel()).c_str(), INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_INFO);
#ifndef TEXTMODE
	F::Render.SetStartupStage(CRender::StartupStage::MenuAssets);
#endif
}

void CCore::Loop()
{
	while (true)
	{
#ifdef TEXTMODE
		if (m_bUnload)
			break;
#else
		const bool bShouldUnload = (U::KeyHandler.Down(VK_F11, true) && SDK::IsGameWindowInFocus()) || m_bUnload;
		if (bShouldUnload)
			break;
#endif
		Sleep(15);
	}
}

CCore::UnloadResult_t CCore::Unload()
{
	SDK::Output("unibox", "Unloading", INFO_COLOR, OUTPUT_DEBUG);
	G::Unload = true;
#ifdef TEXTMODE
	F::NamedPipe.Shutdown();
#endif
#ifndef TEXTMODE
	AmalgamCli::Shutdown();
#endif
	if (m_bFailed)
	{
		CNavEngineV2::UninstallEntityProxyHooks();
		SDK::Output("unibox", "Load failed; releasing module", ERROR_COLOR, OUTPUT_DEBUG);
		LogFailText();
		return UnloadResult_t::Unloaded;
	}

	H::Events.Unload();
	bool bUnloadFailed = false;

#ifndef TEXTMODE
	bool bMaterialsUnloaded = !U::Hooks.IsInitialized() || !F::Materials.m_bLoaded;
	if (!bMaterialsUnloaded)
	{
		F::Materials.RequestUnload();
		for (int i = 0; i < 200 && !F::Materials.IsUnloadComplete(); ++i)
			Sleep(10);
		bMaterialsUnloaded = F::Materials.IsUnloadComplete();
	}
#endif
	if (!U::Hooks.Unload())
	{
		SDK::Output("unibox", "Hook cleanup failed; retaining module", ERROR_COLOR, OUTPUT_DEBUG);
		LogFailText();
		return UnloadResult_t::Retain;
	}
	SDK::ShutdownSteamScreenshotHook();
	F::SteamProfileCache.Shutdown();
	HookActivity::Wait();
	BoneReconst::Shutdown();
	F::Radio.Shutdown();
	F::AutoTranslate.Shutdown();
#ifndef TEXTMODE
	if (!bMaterialsUnloaded)
		F::Materials.UnloadMaterials();
	F::D3DMaterials.Unload();
	F::ZelenskyMode.Unload();
	F::Glow.OnDeviceLost();
	F::SteamProfileCache.ReleaseTextures();
	F::Render.Unload();
	F::SkinChanger.Unload();
	if (!F::CaptureOverlay.Shutdown())
	{
		AppendFailText("CaptureOverlay::Shutdown() timed out");
		bUnloadFailed = true;
	}
#endif
	U::BytePatches.Unload();
	F::NavEngine.Shutdown();
	F::NavEngineV2.Reset();
	F::AutoParty.Shutdown();
	F::Commands.ShutdownSteamFriendAdd();
#ifdef _DEBUG
	F::NeuralPred.Shutdown();
#endif
	F::TelemetryBlocker.Unload();

	if (F::Menu.m_bIsOpen)
		I::MatSystemSurface->SetCursorAlwaysVisible(false);
	if (auto pSwayInterp = H::ConVars.FindVar("cl_wpn_sway_interp"))
		pSwayInterp->SetValue(0.f);
	if (auto pSwayScale = H::ConVars.FindVar("cl_wpn_sway_scale"))
		pSwayScale->SetValue(0.f);
	F::Visuals.RestoreWorldModulation();
	H::Entities.RemovePrecipitation();
	if (auto pLocal = H::Entities.GetLocal())
	{
		if (F::Spectate.HasTarget())
		{
			F::Spectate.NetUpdateStart(pLocal);
			I::EngineClient->SetViewAngles(F::Spectate.m_vOldView);
		}
		if (I::Input->CAM_IsThirdPerson())
		{
			I::Input->CAM_ToFirstPerson();
			pLocal->ThirdPersonSwitch();
		}
	}

	F::EnginePrediction.Unload();
	H::ConVars.Restore();
	if (m_bFailedLate || bUnloadFailed)
	{
		if (!bUnloadFailed)
			CNavEngineV2::UninstallEntityProxyHooks();
		SDK::Output("unibox", bUnloadFailed ? "Unload failed; retaining module" : "Load failed; releasing module", ERROR_COLOR, OUTPUT_DEBUG);
		LogFailText();
		return bUnloadFailed ? UnloadResult_t::Retain : UnloadResult_t::Unloaded;
	}
	CNavEngineV2::UninstallEntityProxyHooks();
	SDK::Output("unibox", "Unloaded", INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_DEBUG);
	return UnloadResult_t::Unloaded;
}

#ifndef TEXTMODE
namespace
{
	constexpr const char* kAmalgamCliPipe = "\\\\.\\pipe\\amalgam_cli";
	enum class CliReqType { Cmd, Pos, State, Shot, NavBench, NavPath, NavNear };
	struct CliReq_t
	{
		uint64_t m_uId = 0;
		CliReqType m_eType = CliReqType::Cmd;
		std::string m_sArg;
		uint64_t m_uMapEpoch = 0;
	};

	std::atomic<bool> g_bCliRunning{ false };
	std::thread g_tCliThread;
	std::mutex g_tCliMutex;
	std::condition_variable g_tCliCv;
	std::deque<CliReq_t> g_vCliQueued;
	std::deque<CliReq_t> g_vCliNavQueued;
	std::deque<CliReq_t> g_vCliShots;
	std::unordered_map<uint64_t, std::string> g_mCliResponses;
	std::unordered_set<uint64_t> g_sCliExpired;
	std::atomic<uint64_t> g_uCliMapEpoch{ 0 };
	uint64_t g_uCliNextId = 1;

	bool IsNavCliType(CliReqType eType)
	{
		return eType == CliReqType::NavBench || eType == CliReqType::NavPath || eType == CliReqType::NavNear;
	}

	void ResolveCli(uint64_t uId, std::string sResult)
	{
		if (!uId)
			return;
		{
			std::lock_guard tLock(g_tCliMutex);
			if (g_sCliExpired.erase(uId))
				return;
			g_mCliResponses[uId] = std::move(sResult);
		}
		g_tCliCv.notify_all();
	}

	uint64_t EnqueueCli(CliReqType eType, std::string sArg, bool bResponse)
	{
		std::lock_guard tLock(g_tCliMutex);
		CliReq_t tReq;
		tReq.m_uId = bResponse ? g_uCliNextId++ : 0;
		tReq.m_eType = eType;
		tReq.m_sArg = std::move(sArg);
		tReq.m_uMapEpoch = g_uCliMapEpoch.load(std::memory_order_acquire);
		const uint64_t uId = tReq.m_uId;
		if (IsNavCliType(eType))
			g_vCliNavQueued.push_back(std::move(tReq));
		else
			g_vCliQueued.push_back(std::move(tReq));
		return uId;
	}

	std::string WaitCli(uint64_t uId, int iTimeoutMs)
	{
		std::unique_lock tLock(g_tCliMutex);
		auto fReady = [&] { return g_mCliResponses.find(uId) != g_mCliResponses.end() || !g_bCliRunning.load(std::memory_order_acquire); };
		if (!g_tCliCv.wait_for(tLock, std::chrono::milliseconds(iTimeoutMs), fReady))
		{
			// Remove a still-queued request so timeouts do not accumulate work.
			bool bRemoved = false;
			auto fErase = [&](std::deque<CliReq_t>& q)
			{
				for (auto it = q.begin(); it != q.end(); ++it)
					if (it->m_uId == uId)
					{
						q.erase(it);
						bRemoved = true;
						break;
					}
			};
			fErase(g_vCliQueued);
			fErase(g_vCliNavQueued);
			fErase(g_vCliShots);
			if (!bRemoved)
				g_sCliExpired.insert(uId);
			g_mCliResponses.erase(uId);
			return "ERR timeout";
		}
		auto it = g_mCliResponses.find(uId);
		if (it == g_mCliResponses.end())
			return "ERR unloading";
		std::string sResult = std::move(it->second);
		g_mCliResponses.erase(it);
		return sResult;
	}

	bool WriteCliBmp(const std::string& sPath, int iW, int iH, const std::vector<unsigned char>& vRgb)
	{
		std::ofstream tFile(sPath, std::ios::binary);
		if (!tFile)
			return false;
		const int iRowSize = (iW * 3 + 3) & ~3;
		BITMAPFILEHEADER tFileHeader{};
		BITMAPINFOHEADER tInfoHeader{};
		tFileHeader.bfType = 0x4D42;
		tFileHeader.bfOffBits = sizeof(tFileHeader) + sizeof(tInfoHeader);
		tFileHeader.bfSize = tFileHeader.bfOffBits + DWORD(iRowSize) * DWORD(iH);
		tInfoHeader.biSize = sizeof(tInfoHeader);
		tInfoHeader.biWidth = iW;
		tInfoHeader.biHeight = iH;
		tInfoHeader.biPlanes = 1;
		tInfoHeader.biBitCount = 24;
		tInfoHeader.biCompression = BI_RGB;
		tInfoHeader.biSizeImage = DWORD(iRowSize) * DWORD(iH);
		tFile.write(reinterpret_cast<const char*>(&tFileHeader), sizeof(tFileHeader));
		tFile.write(reinterpret_cast<const char*>(&tInfoHeader), sizeof(tInfoHeader));
		std::vector<unsigned char> vRow(size_t(iRowSize), 0);
		for (int y = 0; y < iH; ++y)
		{
			const unsigned char* pSrc = vRgb.data() + size_t(iH - 1 - y) * size_t(iW) * 3;
			for (int x = 0; x < iW; ++x)
			{
				vRow[size_t(x) * 3 + 0] = pSrc[size_t(x) * 3 + 2];
				vRow[size_t(x) * 3 + 1] = pSrc[size_t(x) * 3 + 1];
				vRow[size_t(x) * 3 + 2] = pSrc[size_t(x) * 3 + 0];
			}
			tFile.write(reinterpret_cast<const char*>(vRow.data()), iRowSize);
		}
		return tFile.good();
	}

	std::string HandleCliLine(const std::string& sLine)
	{
		const size_t uSpace = sLine.find(' ');
		const std::string sCmd = sLine.substr(0, uSpace);
		const std::string sArg = uSpace == std::string::npos ? std::string() : sLine.substr(uSpace + 1);
		if (sCmd == "ping")
			return "PONG";
		if (sCmd == "cmd")
		{
			if (sArg.empty())
				return "ERR empty cmd";
			EnqueueCli(CliReqType::Cmd, sArg, false);
			return "OK";
		}
		if (sCmd == "pos")
		{
			const uint64_t uId = EnqueueCli(CliReqType::Pos, {}, true);
			return WaitCli(uId, 2000);
		}
		if (sCmd == "navstate")
		{
			const uint64_t uId = EnqueueCli(CliReqType::State, {}, true);
			return WaitCli(uId, 2000);
		}
		if (sCmd == "shot")
		{
			std::string sPath = sArg;
			if (sPath.size() >= 2 && sPath.front() == '"' && sPath.back() == '"')
				sPath = sPath.substr(1, sPath.size() - 2);
			if (sPath.empty())
				return "ERR empty path";
			const uint64_t uId = EnqueueCli(CliReqType::Shot, sPath, true);
			return WaitCli(uId, 8000);
		}
		if (sCmd == "navbench")
		{
			const uint64_t uId = EnqueueCli(CliReqType::NavBench, sArg, true);
			return WaitCli(uId, 30000);
		}
		if (sCmd == "navpath" || sCmd == "navnear")
		{
			const auto type = sCmd == "navpath" ? CliReqType::NavPath : CliReqType::NavNear;
			return WaitCli(EnqueueCli(type, sArg, true), 5000);
		}
		return "ERR unknown command";
	}

	void CliPipeThread()
	{
		while (g_bCliRunning.load(std::memory_order_acquire))
		{
			HANDLE hPipe = CreateNamedPipeA(kAmalgamCliPipe, PIPE_ACCESS_DUPLEX,
				PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT, 1, 4096, 4096, 0, nullptr);
			if (hPipe == INVALID_HANDLE_VALUE)
			{
				Sleep(50);
				continue;
			}
			const BOOL bConnected = ConnectNamedPipe(hPipe, nullptr) ? TRUE : GetLastError() == ERROR_PIPE_CONNECTED;
			if (!g_bCliRunning.load(std::memory_order_acquire))
			{
				CloseHandle(hPipe);
				break;
			}
			if (!bConnected)
			{
				CloseHandle(hPipe);
				continue;
			}
			std::string sBuffer;
			char aChunk[1024];
			while (g_bCliRunning.load(std::memory_order_acquire))
			{
				DWORD uRead = 0;
				if (!ReadFile(hPipe, aChunk, sizeof(aChunk), &uRead, nullptr) || uRead == 0)
					break;
				sBuffer.append(aChunk, uRead);
				size_t uPos = 0;
				while ((uPos = sBuffer.find('\n')) != std::string::npos)
				{
					std::string sLine = sBuffer.substr(0, uPos);
					sBuffer.erase(0, uPos + 1);
					if (!sLine.empty() && sLine.back() == '\r')
						sLine.pop_back();
					if (sLine.empty())
						continue;
					std::string sResponse = HandleCliLine(sLine);
					sResponse.push_back('\n');
					DWORD uWritten = 0;
					WriteFile(hPipe, sResponse.data(), DWORD(sResponse.size()), &uWritten, nullptr);
				}
			}
			FlushFileBuffers(hPipe);
			DisconnectNamedPipe(hPipe);
			CloseHandle(hPipe);
		}
	}
}

void AmalgamCli::Initialize()
{
	if (g_bCliRunning.exchange(true, std::memory_order_acq_rel))
		return;
	g_tCliThread = std::thread(CliPipeThread);
}

void AmalgamCli::Shutdown()
{
	if (!g_bCliRunning.exchange(false, std::memory_order_acq_rel))
		return;
	{
		std::lock_guard tLock(g_tCliMutex);
		auto fReject = [&](std::deque<CliReq_t>& q)
		{
			for (auto& tReq : q)
				if (tReq.m_uId)
					g_mCliResponses[tReq.m_uId] = "ERR unloading";
			q.clear();
		};
		fReject(g_vCliQueued);
		fReject(g_vCliNavQueued);
		fReject(g_vCliShots);
	}
	g_tCliCv.notify_all();
	HANDLE hDummy = CreateFileA(kAmalgamCliPipe, GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
	if (hDummy != INVALID_HANDLE_VALUE)
		CloseHandle(hDummy);
	if (g_tCliThread.joinable())
	{
		const HANDLE hThread = g_tCliThread.native_handle();
		while (WaitForSingleObject(hThread, 50) == WAIT_TIMEOUT)
			CancelSynchronousIo(hThread);
		g_tCliThread.join();
	}
	{
		std::lock_guard tLock(g_tCliMutex);
		g_mCliResponses.clear();
		g_sCliExpired.clear();
		g_uCliMapEpoch.fetch_add(1, std::memory_order_acq_rel);
	}
}

void AmalgamCli::ProcessGameThread()
{
	std::deque<CliReq_t> vBatch;
	{
		std::lock_guard tLock(g_tCliMutex);
		if (g_vCliQueued.empty())
			return;
		vBatch.swap(g_vCliQueued);
	}
	for (auto& tReq : vBatch)
	{
		if (tReq.m_eType == CliReqType::Cmd)
		{
			if (I::EngineClient && !tReq.m_sArg.empty())
				I::EngineClient->ClientCmd_Unrestricted(tReq.m_sArg.c_str());
		}
		else if (tReq.m_eType == CliReqType::Pos)
		{
			std::string sResult = "ERR no local player";
			if (auto pLocal = H::Entities.GetLocal())
			{
				const Vector vOrigin = pLocal->GetAbsOrigin();
				Vec3 vAngles{};
				if (I::EngineClient)
					vAngles = I::EngineClient->GetViewAngles();
				char aBuf[256];
				snprintf(aBuf, sizeof(aBuf), "pos %.2f %.2f %.2f ang %.2f %.2f %.2f",
					vOrigin.x, vOrigin.y, vOrigin.z, vAngles.x, vAngles.y, vAngles.z);
				sResult = aBuf;
			}
			ResolveCli(tReq.m_uId, std::move(sResult));
		}
		else if (tReq.m_eType == CliReqType::State)
		{
			CTFPlayer* pLocal = H::Entities.GetLocal();
			CTFGameRules* pRules = I::TFGameRules();
			const Vector vOrigin = pLocal ? pLocal->GetAbsOrigin() : Vector{};
			int iTeam = pLocal ? pLocal->m_iTeamNum() : 0;
			const bool bAlive = pLocal && pLocal->IsAlive();
			const int iRound = pRules ? pRules->m_iRoundState() : -1;
			const int iWin = pRules ? pRules->m_iWinningTeam() : 0;
			const bool bWait = pRules && pRules->m_bInWaitingForPlayers();
			const bool bSetup = pRules && pRules->m_bInSetup();
			const int iType = pRules ? pRules->m_nGameType() : 0;
			const int iRounds = pRules ? pRules->m_nRoundsPlayed() : 0;
			const auto& tObjectives = F::GameObjectiveController;
			const std::string sStatus = SDK::ConvertWideToUTF8(F::NavBotCapture.m_sCaptureStatus);
			std::string sResult = std::format(
				"map={} team={} alive={} hp={} pos={:.0f},{:.0f},{:.0f} dest={:.0f},{:.0f},{:.0f} dbg={:.0f},{:.0f},{:.0f} round={} win={} rounds={} wait={} setup={} type={} mode={} prio={} pathing={} ready={} fail='{}' status='{}' defend={} dooms={} haarp={}",
				SDK::GetLevelName(), iTeam, bAlive ? 1 : 0, pLocal ? pLocal->m_iHealth() : 0,
				vOrigin.x, vOrigin.y, vOrigin.z,
				F::NavEngine.m_vLastDestination.x, F::NavEngine.m_vLastDestination.y, F::NavEngine.m_vLastDestination.z,
				F::NavBotCapture.m_vDebugTarget.x, F::NavBotCapture.m_vDebugTarget.y, F::NavBotCapture.m_vDebugTarget.z,
				iRound, iWin, iRounds, bWait ? 1 : 0, bSetup ? 1 : 0,
				iType, int(tObjectives.m_eGameMode), int(F::NavEngine.m_eCurrentPriority),
				F::NavEngine.IsPathing() ? 1 : 0, F::NavEngine.IsReady() ? 1 : 0,
				F::NavEngine.m_sLastFailureReason, sStatus, F::NavBotRoam.m_bDefending ? 1 : 0,
				tObjectives.m_bDoomsday ? 1 : 0, tObjectives.m_bHaarp ? 1 : 0);
			const auto& aCPs = F::WorldTracker.GetControlPoints();
			const int iNumCP = std::clamp(F::WorldTracker.GetNumControlPoints(), 0, int(aCPs.size()));
			sResult += std::format(" cps={} cp=[", iNumCP);
			for (int i = 0; i < iNumCP; ++i)
			{
				const auto& tCP = aCPs[size_t(i)];
				if (i) sResult += ';';
				sResult += std::format("{}:{}:{}:{:.0f}:{}{}",
					tCP.m_iOwner, tCP.m_iCappingTeam, tCP.m_bValid ? 1 : 0, tCP.m_flCapPerc * 100.f,
					tCP.m_bCanCap[0] ? 1 : 0, tCP.m_bCanCap[1] ? 1 : 0);
			}
			sResult += "] pl=[";
			bool bFirst = true;
			for (const auto& tPayload : F::WorldTracker.GetPayloads())
			{
				if (!bFirst) sResult += ';';
				bFirst = false;
				sResult += std::format("{}:{:.3f}:{}:{}", tPayload.m_iTeam, tPayload.m_flProgress, tPayload.m_iNumCappers, tPayload.m_bBlocked ? 1 : 0);
			}
			sResult += "] flags=[";
			bFirst = true;
			for (const auto& tFlag : F::WorldTracker.GetFlags())
			{
				if (!bFirst) sResult += ';';
				bFirst = false;
				sResult += std::format("{}:{}:{}:{}", tFlag.m_iTeam, tFlag.m_iStatus, tFlag.m_iCarrierIdx, tFlag.m_iPointValue);
			}
			sResult += ']';
			sResult += std::format(" anchorWp={} anchorFail={} anchorReplans={} destHandle={} ground={} tick={}",
				F::NavEngine.GetAnchoredWaypointCount(), F::NavEngine.GetAnchorResolveFailures(),
				F::NavEngine.GetLostBoardingReplans(), F::NavEngine.ActiveDestinationHandle(),
				pLocal ? uint32_t(pLocal->m_hGroundEntity().ToInt()) : 0u, I::GlobalVars ? I::GlobalVars->tickcount : -1);
			sResult += F::NavBotCapture.GetPayloadRideTelemetry();
			ResolveCli(tReq.m_uId, std::move(sResult));
		}
		else if (tReq.m_eType == CliReqType::Shot)
		{
			std::lock_guard tLock(g_tCliMutex);
			g_vCliShots.push_back(std::move(tReq));
		}
	}
}

void AmalgamCli::ProcessNavSimulation()
{
	constexpr size_t kMaxNavRequestsPerTick = 4;
	size_t uProcessed = 0;
	int iBenchProcessed = 0;
	while (uProcessed < kMaxNavRequestsPerTick)
	{
		CliReq_t tReq;
		{
			std::lock_guard tLock(g_tCliMutex);
			bool bHave = false;
			while (!g_vCliNavQueued.empty())
			{
				tReq = std::move(g_vCliNavQueued.front());
				g_vCliNavQueued.pop_front();
				if (g_sCliExpired.erase(tReq.m_uId))
					continue;
				bHave = true;
				break;
			}
			if (!bHave)
				break;
		}
		if (tReq.m_eType == CliReqType::NavBench && iBenchProcessed >= 1)
		{
			std::lock_guard tLock(g_tCliMutex);
			g_vCliNavQueued.push_front(std::move(tReq));
			break;
		}
		if (tReq.m_uMapEpoch != g_uCliMapEpoch.load(std::memory_order_acquire))
		{
			ResolveCli(tReq.m_uId, "ERR map changed");
			++uProcessed;
			continue;
		}
		++uProcessed;
		if (tReq.m_eType == CliReqType::NavBench)
			++iBenchProcessed;
		if (tReq.m_eType == CliReqType::NavPath || tReq.m_eType == CliReqType::NavNear)
		{
			const bool bPath = tReq.m_eType == CliReqType::NavPath;
			std::istringstream input(tReq.m_sArg);
			float values[6]{};
			bool valid = true;
			for (int i = 0; i < (bPath ? 6 : 5); ++i)
				if (!(input >> values[i]) || !std::isfinite(values[i])) valid = false;
			std::string extra;
			if (input >> extra) valid = false;
			if (!valid || (!bPath && (values[3] < 0.f || values[4] < 0.f)))
			{
				ResolveCli(tReq.m_uId, bPath ? "ERR usage: navpath sx sy sz gx gy gz" : "ERR usage: navnear x y z xyTolerance zTolerance");
				continue;
			}
			if (!F::NavEngineV2.IsReady())
			{
				ResolveCli(tReq.m_uId, "ERR V2 not ready");
				continue;
			}
			const Vector start{ values[0], values[1], values[2] };
			std::string result = std::format("map={} revision={}", SDK::GetLevelName(), F::NavEngineV2.Revision());
			if (bPath)
			{
				std::vector<NavV2Waypoint_t> path;
				const bool ok = F::NavEngineV2.FindPath(start, { values[3], values[4], values[5] }, path);
				result += std::format(" ok={} count={} points=[", ok ? 1 : 0, path.size());
				for (size_t i = 0; i < path.size(); ++i)
				{
					const auto& wp = path[i];
					if (i) result += ';';
					result += std::format("{:.3f},{:.3f},{:.3f},{},{},{:.3f},{:.3f},{:.3f}",
						wp.pos.x, wp.pos.y, wp.pos.z, int(wp.action), wp.crouch ? 1 : 0,
						wp.landing.x, wp.landing.y, wp.landing.z);
				}
				result += ']';
			}
			else
				result += std::format(" keptNavNear={}", F::NavEngineV2.HasNavmeshNear(start, values[3], values[4]) ? 1 : 0);
			ResolveCli(tReq.m_uId, std::move(result));
		}
		else if (tReq.m_eType == CliReqType::NavBench)
		{
			int iIterations = 3;
			try
			{
				if (!tReq.m_sArg.empty())
					iIterations = std::stoi(tReq.m_sArg);
			}
			catch (...) {}
			std::string sResult = F::NavEngine.RunNavBenchmark(iIterations);
			ResolveCli(tReq.m_uId, std::move(sResult));
		}
	}
}

void AmalgamCli::NotifyLevelShutdown()
{
	++g_uCliMapEpoch;
	std::deque<CliReq_t> vPending;
	{
		std::lock_guard tLock(g_tCliMutex);
		vPending.swap(g_vCliNavQueued);
	}
	for (auto& tReq : vPending)
		ResolveCli(tReq.m_uId, "ERR map changed");
}

void AmalgamCli::ProcessPresent()
{
	CliReq_t tShot;
	{
		std::lock_guard tLock(g_tCliMutex);
		if (g_vCliShots.empty())
			return;
		tShot = std::move(g_vCliShots.front());
		g_vCliShots.pop_front();
	}
	std::string sResult = "ERR capture failed";
	if (I::MaterialSystem)
	{
		if (IMatRenderContext* pCtx = I::MaterialSystem->GetRenderContext())
		{
			int iW = 0, iH = 0;
			pCtx->GetRenderTargetDimensions(iW, iH);
			if (iW <= 0 || iH <= 0)
				I::MaterialSystem->GetBackBufferDimensions(iW, iH);
			if (iW > 0 && iH > 0 && iW <= 7680 && iH <= 4320)
			{
				std::vector<unsigned char> vRgb(size_t(iW) * size_t(iH) * 3);
				pCtx->ReadPixels(0, 0, iW, iH, vRgb.data(), IMAGE_FORMAT_RGB888);
				if (WriteCliBmp(tShot.m_sArg, iW, iH, vRgb))
					sResult = "OK " + tShot.m_sArg;
				else
					sResult = "ERR write failed";
			}
			pCtx->Release();
		}
	}
	ResolveCli(tShot.m_uId, std::move(sResult));
}
#endif

#ifdef TEXTMODE
void AmalgamCli::ProcessNavSimulation() {}
void AmalgamCli::NotifyLevelShutdown() {}
#endif
