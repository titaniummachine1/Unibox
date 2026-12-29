#include "NavAutogen.h"
#include "ModelCollision.h"
#include "../Map.h"
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <thread>

// These are MDL file offsets, not offsets into a live engine object.
static_assert(offsetof(studiohdr_t, hull_min) == Bsp::STUDIO_HULL_MINS);
static_assert(offsetof(studiohdr_t, hull_max) == Bsp::STUDIO_HULL_MAXS);
static_assert(offsetof(studiohdr_t, contents) == Bsp::STUDIO_CONTENTS);

namespace NavAutogen
{
	namespace
	{
		constexpr char MARK[] = "unibox_generated_1";
		enum class State { Idle, Running, Done, Failed };
		struct Job
		{
			std::thread worker;
			std::atomic<State> state{ State::Idle };
			std::atomic_bool cancelled{ false };
			std::string level, failedLevel;
			std::vector<NavGen::Area> areas;
			unsigned bspSize = 0;
			size_t missingModels = 0;
			~Job()
			{
				cancelled.store(true, std::memory_order_relaxed);
				if (worker.joinable()) worker.join();
			}
		} job;

		bool ReadGameFile(const std::string& sPath, std::vector<uint8_t>& vOut)
		{
			if (job.cancelled.load(std::memory_order_relaxed) || !I::FileSystem)
				return false;
			// Reuse the same IBaseFileSystem calls as the packed-nav loader.
			const FileHandle_t hFile = I::FileSystem->Open(sPath.c_str(), "rb", "GAME");
			if (!hFile) return false;
			struct CloseFile { FileHandle_t file; ~CloseFile() { I::FileSystem->Close(file); } } close{ hFile };
			const unsigned uSize = I::FileSystem->Size(hFile);
			if (!uSize || uSize > 512u * 1024u * 1024u)
				return false;
			vOut.resize(uSize);
			return I::FileSystem->Read(vOut.data(), static_cast<int>(uSize), hFile) == static_cast<int>(uSize)
				&& !job.cancelled.load(std::memory_order_relaxed);
		}
	}

	std::string FilePath(const std::string& sLevel)
	{
		std::string sNormalized = sLevel;
		std::replace(sNormalized.begin(), sNormalized.end(), '\\', '/');
		const std::string sName = std::filesystem::path(sNormalized).filename().string();
		return (std::filesystem::current_path() / "unibox" / "Nav" / "generated"
			/ std::format("{}.{:08x}.nav", sName, FNV1A::Hash32(sNormalized))).string();
	}

	unsigned MapSize(const std::string& sLevel)
	{
		if (!I::FileSystem || sLevel.empty()) return 0;
		const FileHandle_t hFile = I::FileSystem->Open(sLevel.c_str(), "rb", "GAME");
		if (!hFile) return 0;
		const unsigned uSize = I::FileSystem->Size(hFile);
		I::FileSystem->Close(hFile);
		return uSize == static_cast<unsigned>(-1) ? 0 : uSize;
	}

	bool IsCurrent(const CNavFile& tFile, unsigned uBspSize)
	{
		return tFile.m_bOK && !tFile.m_vAreas.empty() && uBspSize && tFile.m_uBspSize == uBspSize
			&& std::ranges::any_of(tFile.m_vPlaces, [](const NavPlace_t& tPlace)
			{
				return tPlace.m_uLen == sizeof(MARK) && !std::memcmp(tPlace.m_sName, MARK, sizeof(MARK));
			});
	}

	bool Convert(const std::vector<NavGen::Area>& vAreas, unsigned uBspSize, CNavFile& tFile)
	{
		if (vAreas.empty() || vAreas.size() >= UINT32_MAX || !uBspSize) return false;
		tFile = CNavFile{};
		tFile.m_uBspSize = uBspSize;
		tFile.m_bHasUnnamedAreas = true;
		NavPlace_t tMark{};
		std::memcpy(tMark.m_sName, MARK, sizeof(MARK));
		tMark.m_uLen = sizeof(MARK);
		tFile.m_vPlaces.push_back(tMark);
		tFile.m_vTailData.resize(sizeof(uint32_t), 0); // No ladders; required by v16 loader/writer.
		tFile.m_vAreas.reserve(vAreas.size());
		tFile.m_vAreaHidingSpots.resize(vAreas.size());
		uint32_t uSpotId = 1;
		for (size_t i = 0; i < vAreas.size(); ++i)
		{
			const auto& tSource = vAreas[i];
			CNavArea tArea{};
			tArea.m_uId = static_cast<uint32_t>(i + 1);
			tArea.m_vNwCorner = tSource.nwCorner;
			tArea.m_vSeCorner = tSource.seCorner;
			tArea.m_flNeZ = tSource.neZ;
			tArea.m_flSwZ = tSource.swZ;
			tArea.m_iAttributeFlags = (tSource.crouch ? NAV_MESH_CROUCH : 0) | (tSource.moving ? NAV_MESH_TRANSIENT : 0);
			tArea.m_iTFAttributeFlags = tSource.objective ? TF_NAV_CONTROL_POINT : 0;
			for (size_t d = 0; d < 4; ++d)
			{
				for (const uint32_t uIndex : tSource.connections[d])
				{
					if (uIndex >= vAreas.size()) return false;
					NavConnect_t tConnect{};
					tConnect.m_uId = uIndex + 1;
					tConnect.m_iDir = static_cast<unsigned char>(d);
					tArea.m_vConnections.push_back(tConnect);
				}
			}
			auto& vSpots = tFile.m_vAreaHidingSpots[i];
			for (const auto& vSpot : tSource.cover)
			{
				if (vSpots.size() == UINT8_MAX) break;
				vSpots.push_back({ vSpot, uSpotId++, CHidingSpot::IN_COVER });
			}
			tFile.m_vAreas.push_back(std::move(tArea));
		}
		// Runtime centers, pointers and spatial index are resolved by the existing loader.
		tFile.m_bOK = true;
		return true;
	}

	bool Start(const std::string& sLevel)
	{
		if (sLevel.empty() || IsPending() || job.failedLevel == sLevel || !I::FileSystem) return false;
		job.level = sLevel;
		job.cancelled.store(false, std::memory_order_relaxed);
		job.state.store(State::Running, std::memory_order_release);
		try
		{
			job.worker = std::thread([sLevel]
			{
				bool bDone = false;
				try
				{
					std::vector<uint8_t> vBsp;
					NavGen::Scene tScene;
					if (ReadGameFile(sLevel, vBsp) && NavGen::BuildScene(vBsp.data(), vBsp.size(), ReadGameFile, tScene))
					{
						job.bspSize = static_cast<unsigned>(vBsp.size());
						job.missingModels = tScene.missingModels;
						bDone = NavGen::Generate(tScene, { NavGen::WorkerCount(), &job.cancelled }, job.areas);
					}
				}
				catch (...) { bDone = false; }
				job.state.store(bDone ? State::Done : State::Failed, std::memory_order_release);
			});
		}
		catch (...)
		{
			job.failedLevel = sLevel;
			job.state.store(State::Idle, std::memory_order_release);
			return false;
		}
		SDK::Output("NavEngine", "Generating navmesh in background", INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST);
		return true;
	}

	bool TakeResult()
	{
		const State eState = job.state.load(std::memory_order_acquire);
		if (eState != State::Done && eState != State::Failed) return false;
		job.worker.join();
		bool bSaved = false;
		try
		{
			CNavFile tFile;
			if (eState == State::Done && !job.cancelled.load(std::memory_order_relaxed) && Convert(job.areas, job.bspSize, tFile))
			{
				const std::string sPath = FilePath(job.level);
				const std::string sPartial = std::format("{}.{}", sPath, GetCurrentProcessId());
				// CNavFile::Write is already atomic. The second rename replaces stale cache on Windows.
				bSaved = tFile.Write(sPartial.c_str()) && MoveFileExA(sPartial.c_str(), sPath.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH);
				std::error_code tError;
				if (!bSaved) std::filesystem::remove(sPartial, tError);
			}
		}
		catch (...) { bSaved = false; }
		job.areas = {};
		job.state.store(State::Idle, std::memory_order_release);
		if (!bSaved) job.failedLevel = job.level;
		SDK::Output("NavEngine", bSaved ? "Generated navmesh saved" : "Navmesh generation or cache save failed; retry with cat_nav_generate",
			bSaved ? SUCCESS_COLOR : WARNING_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST);
		if (bSaved && job.missingModels)
			SDK::Output("NavEngine", std::format("{} collision models unavailable; generated mesh may be incomplete", job.missingModels).c_str(), WARNING_COLOR, OUTPUT_CONSOLE);
		return bSaved;
	}

	bool IsPending()
	{
		return job.state.load(std::memory_order_acquire) != State::Idle;
	}

	void Cancel(bool bForgetFailure)
	{
		if (!bForgetFailure && IsPending()) job.failedLevel = job.level;
		job.cancelled.store(true, std::memory_order_relaxed);
		if (job.worker.joinable()) job.worker.join();
		job.areas = {};
		job.state.store(State::Idle, std::memory_order_release);
		if (bForgetFailure) job.failedLevel.clear();
	}
}
