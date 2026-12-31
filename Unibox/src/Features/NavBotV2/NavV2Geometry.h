#pragma once
#include "../../SDK/SDK.h"
#include "../../Utils/Math/Math.h"
#include "../../../include/Lzma/LzmaDec.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace NavV2Geo
{
	struct Brush_t
	{
		std::vector<Vector4D> m_vPlanes;
		Vector m_vMins = {};
		Vector m_vMaxs = {};
	};

	struct Mesh_t
	{
		std::vector<Vector> m_vVerts;
		std::vector<uint32_t> m_vIdx;
		std::vector<uint8_t> m_vUnwalkable;
		std::vector<Brush_t> m_vBrushes;

		void AddTriangle(const Vector& a, const Vector& b, const Vector& c, bool bUnwalkable = false)
		{
			const uint32_t uBase = uint32_t(m_vVerts.size());
			m_vVerts.push_back(a);
			m_vVerts.push_back(b);
			m_vVerts.push_back(c);
			m_vIdx.push_back(uBase);
			m_vIdx.push_back(uBase + 1);
			m_vIdx.push_back(uBase + 2);
			m_vUnwalkable.push_back(bUnwalkable ? 1 : 0);
		}
	};

	struct Stats_t
	{
		int m_iBrushes = 0;
		int m_iBrushFaces = 0;
		int m_iBrushTris = 0;
		int m_iDispChunks = 0;
		int m_iDispVerts = 0;
		int m_iStaticProps = 0;
		int m_iStaticPropVerts = 0;
		int m_iDispRejected = 0;
		int m_iTotalVerts = 0;
		int m_iTotalTris = 0;
		int m_iBrushUp = 0, m_iBrushDown = 0;
		int m_iDispUp = 0, m_iDispDown = 0;
		int m_iPropUp = 0, m_iPropDown = 0;
		int m_iBspLoaded = 0;
		int m_iBspModels = 0;
		int m_iBspMisses = 0;
		std::string m_sBspDiag;
		int m_iEntityBrushes = 0;
		int m_iEntityBrushTris = 0;
		double m_flBrushMs = 0.0;
		double m_flDispMs = 0.0;
		double m_flPropMs = 0.0;
	};

	inline bool SolvePlaneTriple(const Vector4D& p0, const Vector4D& p1, const Vector4D& p2, Vector& out)
	{
		const float a = p0.x, b = p0.y, c = p0.z, d = p1.x, e = p1.y, f = p1.z, g = p2.x, h = p2.y, i = p2.z;
		const float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
		if (std::fabs(det) < 1e-6f)
			return false;
		const float inv = 1.f / det;
		const float r0 = p0.w, r1 = p1.w, r2 = p2.w;
		out.x = (r0 * (e * i - f * h) - b * (r1 * i - f * r2) + c * (r1 * h - e * r2)) * inv;
		out.y = (a * (r1 * i - f * r2) - r0 * (d * i - f * g) + c * (d * r2 - r1 * g)) * inv;
		out.z = (a * (e * r2 - r1 * h) - b * (d * r2 - r1 * g) + r0 * (d * h - e * g)) * inv;
		return true;
	}

	inline void AddBrushTriangles(const std::vector<Vector4D>& vPlanes, Mesh_t& tOut, Stats_t& tStats,
		Vector* pOutMins = nullptr, Vector* pOutMaxs = nullptr)
	{
		const int n = int(vPlanes.size());
		if (n < 4)
			return;
		std::vector<Vector> vVerts;
		vVerts.reserve(64);
		for (int i = 0; i < n; ++i)
		{
			for (int j = i + 1; j < n; ++j)
			{
				for (int k = j + 1; k < n; ++k)
				{
					Vector v;
					if (!SolvePlaneTriple(vPlanes[i], vPlanes[j], vPlanes[k], v))
						continue;
					bool bInside = true;
					for (int m = 0; m < n; ++m)
					{
						const auto& p = vPlanes[m];
						if (p.x * v.x + p.y * v.y + p.z * v.z - p.w > 0.12f)
						{
							bInside = false;
							break;
						}
					}
					if (!bInside)
						continue;
					bool bDup = false;
					for (const auto& u : vVerts)
					{
						if (u.DistToSqr(v) < 0.01f)
						{
							bDup = true;
							break;
						}
					}
					if (!bDup)
						vVerts.push_back(v);
				}
			}
		}
		if (vVerts.size() < 4)
			return;
		if (pOutMins && pOutMaxs)
		{
			pOutMins->x = pOutMins->y = pOutMins->z = FLT_MAX;
			pOutMaxs->x = pOutMaxs->y = pOutMaxs->z = -FLT_MAX;
			for (const auto& v : vVerts)
			{
				pOutMins->x = std::min(pOutMins->x, v.x); pOutMins->y = std::min(pOutMins->y, v.y); pOutMins->z = std::min(pOutMins->z, v.z);
				pOutMaxs->x = std::max(pOutMaxs->x, v.x); pOutMaxs->y = std::max(pOutMaxs->y, v.y); pOutMaxs->z = std::max(pOutMaxs->z, v.z);
			}
		}
		for (const auto& p : vPlanes)
		{
			std::vector<Vector> vFace;
			for (const auto& v : vVerts)
			{
				if (std::fabs(p.x * v.x + p.y * v.y + p.z * v.z - p.w) <= 0.2f)
					vFace.push_back(v);
			}
			if (vFace.size() < 3)
				continue;
			Vector vN = { p.x, p.y, p.z };
			const float flLen = vN.Length();
			if (flLen < 1e-4f)
				continue;
			vN /= flLen;
			Vector vCenter = {};
			for (const auto& v : vFace)
				vCenter += v;
			vCenter /= float(vFace.size());
			Vector vAxisU = std::fabs(vN.z) < 0.9f ? Vector(0.f, 0.f, 1.f).Cross(vN) : Vector(1.f, 0.f, 0.f).Cross(vN);
			vAxisU.Normalize();
			const Vector vAxisV = vN.Cross(vAxisU);
			std::sort(vFace.begin(), vFace.end(), [&](const Vector& a, const Vector& b)
			{
				const Vector da = a - vCenter, db = b - vCenter;
				return std::atan2(da.Dot(vAxisV), da.Dot(vAxisU)) < std::atan2(db.Dot(vAxisV), db.Dot(vAxisU));
			});
			tStats.m_iBrushFaces++;
			for (size_t i = 1; i + 1 < vFace.size(); ++i)
			{
				tOut.AddTriangle(vFace[0], vFace[i], vFace[i + 1]);
				tStats.m_iBrushTris++;
			}
		}
	}

	inline void CountNormal(const Vector& a, const Vector& b, const Vector& c, int& iUp, int& iDown)
	{
		const float flNz = (b - a).Cross(c - a).z;
		if (flNz > 0.05f)
			iUp++;
		else if (flNz < -0.05f)
			iDown++;
	}

	inline Vector TransformPoint(const matrix3x4& m, const Vector& v)
	{
		return {
			m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3],
			m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3],
			m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3]
		};
	}

	struct MapEntityInfo_t
	{
		std::string m_sClass;
		std::string m_sTarget;
		std::string m_sParent;
		int m_iSolidity = 0;
		bool m_bStartDisabled = false;
		bool m_bDynamicKillOrDisable = false;
		Vector m_vOrigin = {};
		QAngle m_vAngles = {};
	};

	inline bool NextMapToken(const char*& p, std::string& sOut)
	{
		if (!p)
			return false;
		while (*p && (unsigned char(*p) <= ' ' || *p == '\r' || *p == '\n'))
			p++;
		if (!*p)
			return false;
		if (*p == '"')
		{
			p++;
			const char* pStart = p;
			while (*p && *p != '"')
				p++;
			sOut.assign(pStart, size_t(p - pStart));
			if (*p == '"')
				p++;
			return true;
		}
		if (*p == '{' || *p == '}')
		{
			sOut.assign(1, *p++);
			return true;
		}
		const char* pStart = p;
		while (*p && (unsigned char(*p) > ' ' && *p != '{' && *p != '}' && *p != '"'))
			p++;
		if (p == pStart)
		{
			p++;
			return false;
		}
		sOut.assign(pStart, size_t(p - pStart));
		return true;
	}

	struct StaticDynamicPropInfo_t
	{
		std::string m_sModel;
		Vector m_vOrigin{};
		QAngle m_vAngles{};
	};

	// Unparented prop_dynamic entities with no targetname are map fixtures whose
	// VPhysics meshes can form walkable rooms/ramps (e.g. arena_nucleus rocket
	// base). Their collision geometry is baked like static world geometry.
	// Parented props (doors, moving assemblies) stay dynamic and are published
	// through live collision pads instead; baking them would block doorways.
	inline std::vector<StaticDynamicPropInfo_t> ParseStaticDynamicProps(const char* szEntities)
	{
		std::vector<StaticDynamicPropInfo_t> out;
		if (!szEntities || !*szEntities)
			return out;
		struct Block_t
		{
			std::string m_sClass, m_sTarget, m_sParent, m_sModel, m_sOrigin, m_sAngles;
			std::string m_sStartDisabled, m_sSpawnFlags, m_sScale;
		};
		std::vector<Block_t> vBlocks;
		std::vector<std::string> vReferenced;
		const char* p = szEntities;
		std::string sTok;
		while (NextMapToken(p, sTok))
		{
			if (sTok != "{")
				continue;
			Block_t blk;
			while (NextMapToken(p, sTok))
			{
				if (sTok == "}")
					break;
				const std::string sKey = sTok;
				std::string sVal;
				if (!NextMapToken(p, sVal))
					break;
				if (sKey == "classname") blk.m_sClass = sVal;
				else if (sKey == "model") blk.m_sModel = sVal;
				else if (sKey == "origin") blk.m_sOrigin = sVal;
				else if (sKey == "angles") blk.m_sAngles = sVal;
				else if (sKey == "targetname") blk.m_sTarget = sVal;
				else if (sKey == "parentname") blk.m_sParent = sVal;
				else if (sKey == "StartDisabled" || sKey == "startdisabled") blk.m_sStartDisabled = sVal;
				else if (sKey == "spawnflags") blk.m_sSpawnFlags = sVal;
				else if (sKey == "modelscale" || sKey == "scale") blk.m_sScale = sVal;
				if (sKey.size() > 2 && sKey[0] == 'O' && sKey[1] == 'n')
				{
					std::string sTarget = sVal.substr(0, sVal.find(','));
					const size_t uFirst = sTarget.find_first_not_of(" \t\r\n");
					const size_t uLast = sTarget.find_last_not_of(" \t\r\n");
					if (uFirst != std::string::npos)
						vReferenced.push_back(sTarget.substr(uFirst, uLast - uFirst + 1));
				}
			}
			vBlocks.push_back(std::move(blk));
		}
		auto fIsReferenced = [&](const std::string& sName) -> bool
		{
			if (sName.empty())
				return false;
			for (const auto& r : vReferenced)
				if (r == sName)
					return true;
			return false;
		};
		for (const auto& blk : vBlocks)
		{
			if (blk.m_sClass != "prop_dynamic" && blk.m_sClass != "prop_dynamic_override")
				continue;
			if (!blk.m_sTarget.empty() || fIsReferenced(blk.m_sTarget))
				continue;
			if (!blk.m_sStartDisabled.empty() && std::atoi(blk.m_sStartDisabled.c_str()) != 0)
				continue;
			if (!blk.m_sSpawnFlags.empty() && std::atoi(blk.m_sSpawnFlags.c_str()) != 0)
				continue;
			if (!blk.m_sParent.empty())
				continue;
			if (!blk.m_sScale.empty())
			{
				const float flScale = std::strtof(blk.m_sScale.c_str(), nullptr);
				if (!std::isfinite(flScale) || std::fabs(flScale - 1.f) > 1e-3f)
					continue;
			}
			if (blk.m_sModel.size() < 4 || _stricmp(blk.m_sModel.c_str() + blk.m_sModel.size() - 4, ".mdl") != 0)
				continue;
			if (blk.m_sModel.find("props_skybox") != std::string::npos
				|| blk.m_sModel.find("skybox") != std::string::npos)
				continue;
			StaticDynamicPropInfo_t tInfo;
			tInfo.m_sModel = blk.m_sModel;
			const std::string sOrigin = blk.m_sOrigin;
			if (sscanf_s(sOrigin.c_str(), "%f %f %f", &tInfo.m_vOrigin.x, &tInfo.m_vOrigin.y, &tInfo.m_vOrigin.z) != 3)
				continue;
			if (!blk.m_sAngles.empty())
			{
				const std::string sAngles = blk.m_sAngles;
				sscanf_s(sAngles.c_str(), "%f %f %f", &tInfo.m_vAngles.x, &tInfo.m_vAngles.y, &tInfo.m_vAngles.z);
			}
			if (tInfo.m_vOrigin.IsZero())
				continue;
			out.push_back(std::move(tInfo));
		}
		return out;
	}

	inline std::unordered_map<int, MapEntityInfo_t> ParseMapBrushEntities(const char* szEntities)
	{
		std::unordered_map<int, MapEntityInfo_t> out;
		if (!szEntities || !*szEntities)
			return out;
		auto fLower = [](std::string s)
		{
			for (char& c : s)
				if (c >= 'A' && c <= 'Z')
					c = char(c - 'A' + 'a');
			return s;
		};
		auto fTrim = [](std::string s)
		{
			size_t a = 0, b = s.size();
			while (a < b && static_cast<unsigned char>(s[a]) <= ' ') ++a;
			while (b > a && static_cast<unsigned char>(s[b - 1]) <= ' ') --b;
			return s.substr(a, b - a);
		};
		auto fWildcard = [](const std::string& sPat, const std::string& sName)
		{
			size_t pi = 0, ni = 0, star = std::string::npos, mark = 0;
			while (ni < sName.size())
			{
				if (pi < sPat.size() && (sPat[pi] == '?' || sPat[pi] == sName[ni]))
				{
					++pi; ++ni;
				}
				else if (pi < sPat.size() && sPat[pi] == '*')
				{
					star = pi++; mark = ni;
				}
				else if (star != std::string::npos)
				{
					pi = star + 1; ni = ++mark;
				}
				else
					return false;
			}
			while (pi < sPat.size() && sPat[pi] == '*')
				++pi;
			return pi == sPat.size();
		};
		std::vector<std::string> vDynamicTargets;
		const char* p = szEntities;
		std::string sTok;
		while (NextMapToken(p, sTok))
		{
			if (sTok != "{")
				continue;
			std::string sClass, sTarget, sModel, sSolidity, sDisabled, sParent, sOrigin, sAngles;
			while (NextMapToken(p, sTok))
			{
				if (sTok == "}")
					break;
				const std::string sKey = sTok;
				std::string sVal;
				if (!NextMapToken(p, sVal))
					break;
				if (sKey == "classname")
					sClass = sVal;
				else if (sKey == "targetname")
					sTarget = fLower(fTrim(sVal));
				else if (sKey == "model")
					sModel = sVal;
				else if (sKey == "Solidity" || sKey == "solidity")
					sSolidity = sVal;
				else if (sKey == "StartDisabled" || sKey == "startdisabled")
					sDisabled = sVal;
				else if (sKey == "parentname")
					sParent = sVal;
				else if (sKey == "origin")
					sOrigin = sVal;
				else if (sKey == "angles")
					sAngles = sVal;
				else if (sKey.size() >= 2 && sKey[0] == 'O' && sKey[1] == 'n')
				{
					std::string_view sv(sVal);
					auto fNextField = [](std::string_view& view) -> std::string
					{
						const size_t uEnd = view.find_first_of(",\x1b");
						std::string sOut(view.substr(0, uEnd));
						view.remove_prefix(uEnd == std::string_view::npos ? view.size() : uEnd + 1);
						return sOut;
					};
					const std::string sOutTarget = fLower(fTrim(fNextField(sv)));
					if (sOutTarget.empty() || sOutTarget[0] == '!')
						continue;
					const std::string sInput = fLower(fTrim(fNextField(sv)));
					if (sInput == "kill" || sInput == "killhierarchy" || sInput == "disable" || sInput == "toggle")
						vDynamicTargets.push_back(sOutTarget);
				}
			}
			if (sModel.size() > 1 && sModel[0] == '*')
			{
				char* pEnd = nullptr;
				const long iModel = std::strtol(sModel.c_str() + 1, &pEnd, 10);
				if (pEnd != sModel.c_str() + 1 && iModel > 0)
				{
					MapEntityInfo_t tInfo;
					tInfo.m_sClass = sClass;
					tInfo.m_sTarget = std::move(sTarget);
					tInfo.m_sParent = sParent;
					tInfo.m_iSolidity = sSolidity.empty() ? 0 : std::atoi(sSolidity.c_str());
					tInfo.m_bStartDisabled = !sDisabled.empty() && std::atoi(sDisabled.c_str()) != 0;
					if (!sOrigin.empty())
						sscanf_s(sOrigin.c_str(), "%f %f %f", &tInfo.m_vOrigin.x, &tInfo.m_vOrigin.y, &tInfo.m_vOrigin.z);
					if (!sAngles.empty())
						sscanf_s(sAngles.c_str(), "%f %f %f", &tInfo.m_vAngles.x, &tInfo.m_vAngles.y, &tInfo.m_vAngles.z);
					out[int(iModel)] = std::move(tInfo);
				}
			}
		}
		if (!vDynamicTargets.empty())
		{
			for (auto& [iModel, tInfo] : out)
			{
				if (tInfo.m_sClass != "func_brush" || tInfo.m_sTarget.empty())
					continue;
				for (const auto& sPat : vDynamicTargets)
				{
					if (sPat == tInfo.m_sTarget || fWildcard(sPat, tInfo.m_sTarget))
					{
						tInfo.m_bDynamicKillOrDisable = true;
						break;
					}
				}
			}
		}
		return out;
	}

	inline void* BspLzmaAlloc(ISzAllocPtr, size_t uSize) { return std::malloc(uSize); }
	inline void BspLzmaFree(ISzAllocPtr, void* p) { std::free(p); }
	inline const ISzAlloc g_BspLzmaAlloc = { BspLzmaAlloc, BspLzmaFree };

	// Raw BSP brush-plane reader for inline brush entities. GetBrushModelPlane
	// only exposes render faces and omits hidden/culled sides, so open brushed
	// models (ramps, thin walkways, clips) come out unclosed or as phantom
	// wedges. The brush-side lump has the exact convex collision planes.
	// Headless BSP LUMP_VISIBILITY PVS evaluator for distinguishing EF_NODRAW
	// dormancy from ordinary PVS culling without renderer queries.
	struct BspPvs_t
	{
		struct Plane_t { Vector normal{}; float dist = 0.f; };
		struct Node_t { int32_t planeNum = 0; int32_t children[2] = {}; };

		std::vector<Plane_t> m_vPlanes;
		std::vector<Node_t> m_vNodes;
		std::vector<int16_t> m_vLeafCluster;
		std::vector<int16_t> m_vLeafArea;
		std::vector<uint8_t> m_vVis;
		int m_iHeadNode = 0;
		int m_iNumClusters = 0;
		mutable int m_iCachedCluster = -1;
		mutable std::vector<uint8_t> m_vCachedPvs;
		mutable bool m_bLastLocalValid = false;
		mutable int m_iLastLocalCluster = -1;
		mutable int m_iLastLocalArea = -1;
		mutable bool m_bViewPendingConfirm = false;
		mutable int m_iViewConfirmedCmd = 0;

		void Clear()
		{
			m_vPlanes.clear();
			m_vNodes.clear();
			m_vLeafCluster.clear();
			m_vLeafArea.clear();
			m_vVis.clear();
			m_iHeadNode = 0;
			m_iNumClusters = 0;
			m_iCachedCluster = -1;
			m_vCachedPvs.clear();
			m_bLastLocalValid = false;
			m_iLastLocalCluster = -1;
			m_iLastLocalArea = -1;
			m_bViewPendingConfirm = false;
			m_iViewConfirmedCmd = 0;
		}

		bool UpdateLocalViewState(bool bLocalInWorld, const Vector& vEye,
			bool bClientStateValid, int iCurrentCmd, int iAckCmd) const
		{
			auto fReset = [&]()
			{
				m_bLastLocalValid = false;
				m_iLastLocalCluster = -1;
				m_iLastLocalArea = -1;
				m_bViewPendingConfirm = false;
				m_iViewConfirmedCmd = 0;
			};
			if (!bLocalInWorld || !bClientStateValid || iCurrentCmd <= 0 || iAckCmd < 0 || !IsValid())
			{
				fReset();
				return false;
			}
			int iArea = -1;
			const int iCluster = PointCluster(vEye, &iArea);
			if (iCluster < 0 || iArea < 0)
			{
				fReset();
				return false;
			}
			if (!m_bLastLocalValid || iCluster != m_iLastLocalCluster || iArea != m_iLastLocalArea)
			{
				m_bLastLocalValid = true;
				m_iLastLocalCluster = iCluster;
				m_iLastLocalArea = iArea;
				m_iViewConfirmedCmd = iCurrentCmd;
				m_bViewPendingConfirm = true;
				return false;
			}
			if (m_bViewPendingConfirm && iAckCmd >= m_iViewConfirmedCmd)
			{
				m_bViewPendingConfirm = false;
				return true;
			}
			return false;
		}

		bool IsViewServerConfirmed(bool bClientStateValid, int iAckCmd) const
		{
			return bClientStateValid && m_bLastLocalValid && !m_bViewPendingConfirm && iAckCmd >= m_iViewConfirmedCmd;
		}

		bool IsValid() const
		{
			return m_iNumClusters > 0 && !m_vNodes.empty() && !m_vLeafCluster.empty()
				&& m_vLeafArea.size() == m_vLeafCluster.size()
				&& !m_vPlanes.empty() && !m_vVis.empty();
		}

		int PointCluster(const Vector& vPt, int* pOutArea = nullptr) const
		{
			if (!IsValid() || !std::isfinite(vPt.x) || !std::isfinite(vPt.y) || !std::isfinite(vPt.z))
				return -1;
			int iIdx = m_iHeadNode;
			const size_t uMaxSteps = m_vNodes.size();
			for (size_t uStep = 0; uStep <= uMaxSteps; ++uStep)
			{
				if (iIdx < 0)
				{
					const int64_t iLeaf64 = -int64_t(iIdx) - 1;
					if (iLeaf64 < 0 || size_t(iLeaf64) >= m_vLeafCluster.size())
						return -1;
					if (pOutArea)
						*pOutArea = int(m_vLeafArea[size_t(iLeaf64)]);
					return int(m_vLeafCluster[size_t(iLeaf64)]);
				}
				if (size_t(iIdx) >= m_vNodes.size())
					return -1;
				const Node_t& node = m_vNodes[size_t(iIdx)];
				if (node.planeNum < 0 || size_t(node.planeNum) >= m_vPlanes.size())
					return -1;
				const Plane_t& pl = m_vPlanes[size_t(node.planeNum)];
				const float flDist = pl.normal.x * vPt.x + pl.normal.y * vPt.y + pl.normal.z * vPt.z - pl.dist;
				iIdx = flDist >= 0.f ? node.children[0] : node.children[1];
			}
			return -1;
		}

		bool EnsureClusterPvs(int iCluster) const
		{
			if (iCluster < 0 || iCluster >= m_iNumClusters)
				return false;
			const size_t uRowBytes = (size_t(m_iNumClusters) + 7u) / 8u;
			if (iCluster == m_iCachedCluster && m_vCachedPvs.size() == uRowBytes)
				return true;
			const size_t uOfsPos = 4u + size_t(iCluster) * 8u;
			if (uOfsPos + 4u > m_vVis.size())
				return false;
			int32_t iOff = 0;
			std::memcpy(&iOff, m_vVis.data() + uOfsPos, sizeof(iOff));
			const size_t uHeaderBytes = 4u + size_t(m_iNumClusters) * 8u;
			if (iOff < 0 || size_t(iOff) < uHeaderBytes || size_t(iOff) >= m_vVis.size())
				return false;
			m_vCachedPvs.assign(uRowBytes, 0);
			size_t uIn = size_t(iOff);
			size_t uOut = 0;
			while (uOut < uRowBytes && uIn < m_vVis.size())
			{
				const uint8_t uByte = m_vVis[uIn];
				if (uByte != 0)
				{
					m_vCachedPvs[uOut++] = uByte;
					++uIn;
				}
				else
				{
					if (uIn + 1u >= m_vVis.size())
						break;
					const size_t uSkip = size_t(m_vVis[uIn + 1u]);
					uIn += 2u;
					uOut = std::min(uRowBytes, uOut + uSkip);
				}
			}
			m_iCachedCluster = iCluster;
			return true;
		}

		bool BoxInPvs(const Vector& vView, const Vector& vMins, const Vector& vMaxs) const
		{
			if (!IsValid()
				|| !std::isfinite(vView.x) || !std::isfinite(vView.y) || !std::isfinite(vView.z)
				|| !std::isfinite(vMins.x) || !std::isfinite(vMins.y) || !std::isfinite(vMins.z)
				|| !std::isfinite(vMaxs.x) || !std::isfinite(vMaxs.y) || !std::isfinite(vMaxs.z)
				|| vMins.x > vMaxs.x || vMins.y > vMaxs.y || vMins.z > vMaxs.z)
				return false;
			int iViewArea = -1;
			const int iViewCluster = PointCluster(vView, &iViewArea);
			if (iViewCluster < 0 || iViewArea < 0 || !EnsureClusterPvs(iViewCluster))
				return false;
			const size_t uMaxPops = m_vNodes.size() + m_vLeafCluster.size();
			std::vector<int32_t> vStack;
			vStack.push_back(m_iHeadNode);
			size_t uPops = 0;
			while (!vStack.empty() && uPops++ < uMaxPops)
			{
				const int32_t iIdx = vStack.back();
				vStack.pop_back();
				if (iIdx < 0)
				{
					const int64_t iLeaf64 = -int64_t(iIdx) - 1;
					if (iLeaf64 < 0 || size_t(iLeaf64) >= m_vLeafCluster.size())
						continue;
					const int iCl = int(m_vLeafCluster[size_t(iLeaf64)]);
					const int iArea = int(m_vLeafArea[size_t(iLeaf64)]);
					if (iArea == iViewArea && iCl >= 0 && iCl < m_iNumClusters
						&& (m_vCachedPvs[size_t(iCl >> 3)] & (1u << (iCl & 7))) != 0)
						return true;
					continue;
				}
				if (size_t(iIdx) >= m_vNodes.size())
					continue;
				const Node_t& node = m_vNodes[size_t(iIdx)];
				if (node.planeNum < 0 || size_t(node.planeNum) >= m_vPlanes.size())
					continue;
				const Plane_t& pl = m_vPlanes[size_t(node.planeNum)];
				const float dMax = (pl.normal.x >= 0.f ? vMaxs.x : vMins.x) * pl.normal.x
					+ (pl.normal.y >= 0.f ? vMaxs.y : vMins.y) * pl.normal.y
					+ (pl.normal.z >= 0.f ? vMaxs.z : vMins.z) * pl.normal.z - pl.dist;
				const float dMin = (pl.normal.x >= 0.f ? vMins.x : vMaxs.x) * pl.normal.x
					+ (pl.normal.y >= 0.f ? vMins.y : vMaxs.y) * pl.normal.y
					+ (pl.normal.z >= 0.f ? vMins.z : vMaxs.z) * pl.normal.z - pl.dist;
				if (dMax > 0.f && vStack.size() < uMaxPops)
					vStack.push_back(node.children[0]);
				if (dMin < 0.f && vStack.size() < uMaxPops)
					vStack.push_back(node.children[1]);
			}
			return false;
		}
	};

	class CBspBrushSource
	{
	public:
		enum class BrushModelStatus_t { kOk, kNoSolidGeometry, kInvalid };

		bool Load(const char* szLevelName, bool bLoadVis = false)
		{
			const auto fClear = [&]()
			{
				m_vPlanes.clear(); m_vNodes.clear(); m_vLeaves.clear(); m_vModels.clear();
				m_vLeafBrushes.clear(); m_vBrushes.clear(); m_vBrushSides.clear();
				m_vVerts.clear(); m_vFaces.clear(); m_vEdges.clear(); m_vSurfEdges.clear();
				m_vVis.clear();
			};
			fClear();
			m_sDiag.clear();
			const auto fFail = [&](std::string sReason) -> bool
			{
				m_sDiag = std::move(sReason);
				return false;
			};
			if (!I::FileSystem || !szLevelName || !*szLevelName)
				return fFail("invalid level name");
			std::string sName(szLevelName);
			for (char& c : sName)
				if (c == '\\')
					c = '/';
			if (sName.find('/') == std::string::npos)
				sName = "maps/" + sName;
			if (sName.size() < 4 || _stricmp(sName.c_str() + sName.size() - 4, ".bsp") != 0)
				sName += ".bsp";
			FileHandle_t hFile = I::FileSystem->Open(sName.c_str(), "rb");
			if (!hFile)
				return fFail("open failed");
			struct FileCloser_t
			{
				FileHandle_t m_h;
				~FileCloser_t() { if (m_h) I::FileSystem->Close(m_h); }
			} tClose{ hFile };

			constexpr uint64_t kHeaderSize = 1036;
			constexpr uint64_t kMaxLumpBytes = 64ull << 20;
			constexpr uint64_t kMaxDecodedBytes = 128ull << 20;
			constexpr uint32_t kMaxDictionary = 64u << 20;
			const uint64_t uSize = I::FileSystem->Size(hFile);
			if (uSize < kHeaderSize || uSize > (512ull << 20))
				return fFail(std::format("invalid file size {}", uSize));
			I::FileSystem->Seek(hFile, 0, FILESYSTEM_SEEK_HEAD);
			if (I::FileSystem->Tell(hFile) != 0)
				return fFail("header seek failed");
			uint8_t aHeader[kHeaderSize] = {};
			if (I::FileSystem->Read(aHeader, int(kHeaderSize), hFile) != int(kHeaderSize))
				return fFail("short header read");
			int32_t iVersion = 0;
			std::memcpy(&iVersion, aHeader + 4, sizeof(iVersion));
			if (std::memcmp(aHeader, "VBSP", 4) != 0 || iVersion != 20)
				return fFail("unsupported BSP header");

			struct LumpDesc_t { int32_t m_iOfs = 0, m_iLen = 0, m_iVer = 0; uint32_t m_uUnpacked = 0; };
			uint64_t uDecodedTotal = 0;
			auto fReadLump = [&](int iLump, size_t uStride, std::vector<uint8_t>& vOut) -> bool
			{
				const size_t uDesc = 8 + size_t(iLump) * 16;
				if (iLump < 0 || iLump >= 64 || uDesc + 16 > kHeaderSize)
					return fFail(std::format("lump {} descriptor out of range", iLump));
				LumpDesc_t tDesc{};
				std::memcpy(&tDesc.m_iOfs, aHeader + uDesc, 4);
				std::memcpy(&tDesc.m_iLen, aHeader + uDesc + 4, 4);
				std::memcpy(&tDesc.m_iVer, aHeader + uDesc + 8, 4);
				std::memcpy(&tDesc.m_uUnpacked, aHeader + uDesc + 12, 4);
				if (tDesc.m_iVer != ((iLump == 7 || iLump == 10) ? 1 : 0))
					return fFail(std::format("lump {} unsupported version {}", iLump, tDesc.m_iVer));
				if (tDesc.m_iOfs < 0 || tDesc.m_iLen < 0)
					return fFail(std::format("lump {} negative range", iLump));
				const uint64_t uOfs = uint64_t(tDesc.m_iOfs);
				const uint64_t uLen = uint64_t(tDesc.m_iLen);
				vOut.clear();
				if (uLen == 0)
					return true;
				if (uOfs < kHeaderSize || uOfs > uSize || uLen > uSize - uOfs)
					return fFail(std::format("lump {} outside file", iLump));
				if (uLen > kMaxLumpBytes)
					return fFail(std::format("lump {} too large", iLump));
				I::FileSystem->Seek(hFile, int(uOfs), FILESYSTEM_SEEK_HEAD);
				if (uint64_t(I::FileSystem->Tell(hFile)) != uOfs)
					return fFail(std::format("lump {} seek failed", iLump));
				vOut.resize(size_t(uLen));
				if (I::FileSystem->Read(vOut.data(), int(uLen), hFile) != int(uLen))
					return fFail(std::format("lump {} short read", iLump));
				if (uLen >= 4 && std::memcmp(vOut.data(), "LZMA", 4) == 0)
				{
					constexpr size_t kValveHeader = 4 + 4 + 4 + LZMA_PROPS_SIZE;
					if (uLen < kValveHeader)
						return fFail(std::format("lump {} truncated LZMA header", iLump));
					uint32_t uActual = 0, uLzma = 0;
					std::memcpy(&uActual, vOut.data() + 4, 4);
					std::memcpy(&uLzma, vOut.data() + 8, 4);
					if (uActual != tDesc.m_uUnpacked || uint64_t(uLzma) != uLen - kValveHeader)
						return fFail(std::format("lump {} LZMA size mismatch", iLump));
					if (uActual == 0 || uActual > kMaxLumpBytes || uActual > kMaxDecodedBytes - uDecodedTotal
						|| uActual % uStride != 0)
						return fFail(std::format("lump {} decoded size rejected", iLump));
					CLzmaProps tProps{};
					if (LzmaProps_Decode(&tProps, vOut.data() + 12, LZMA_PROPS_SIZE) != SZ_OK
						|| tProps.dicSize > kMaxDictionary || tProps.lc + tProps.lp > 4)
						return fFail(std::format("lump {} LZMA properties rejected", iLump));
					std::vector<uint8_t> vDecoded(static_cast<size_t>(uActual));
					SizeT uOutLen = SizeT(uActual), uInLen = SizeT(uLzma);
					ELzmaStatus tStatus = LZMA_STATUS_NOT_SPECIFIED;
					const SRes tRes = LzmaDecode(vDecoded.data(), &uOutLen, vOut.data() + kValveHeader, &uInLen,
						vOut.data() + 12, LZMA_PROPS_SIZE, LZMA_FINISH_END, &tStatus, &g_BspLzmaAlloc);
					if (tRes != SZ_OK || uOutLen != SizeT(uActual) || uInLen != SizeT(uLzma)
						|| (tStatus != LZMA_STATUS_FINISHED_WITH_MARK && tStatus != LZMA_STATUS_MAYBE_FINISHED_WITHOUT_MARK))
						return fFail(std::format("lump {} LZMA decode failed ({}/{})", iLump, int(tRes), int(tStatus)));
					uDecodedTotal += uActual;
					vOut = std::move(vDecoded);
					return true;
				}
				if (uLen % uStride != 0 || uLen > kMaxDecodedBytes - uDecodedTotal)
					return fFail(std::format("lump {} unexpected size {}", iLump, uLen));
				uDecodedTotal += uLen;
				return true;
			};

			std::vector<uint8_t> vPlanes, vNodes, vLeaves, vModels, vLeafBrushes, vBrushes, vBrushSides;
			if (!fReadLump(1, 20, vPlanes) || !fReadLump(5, 32, vNodes) || !fReadLump(10, 32, vLeaves)
				|| !fReadLump(14, 48, vModels) || !fReadLump(17, 2, vLeafBrushes) || !fReadLump(18, 12, vBrushes)
				|| !fReadLump(19, 8, vBrushSides))
				return false;
			if (vPlanes.empty() || vNodes.empty() || vLeaves.empty() || vModels.empty()
				|| vLeafBrushes.empty() || vBrushes.empty() || vBrushSides.empty())
				return fFail("required brush lump empty");

			std::vector<uint8_t> vVerts, vFaces, vEdges, vSurfEdges;
			bool bDispOk = fReadLump(3, 12, vVerts) && fReadLump(7, 56, vFaces)
				&& fReadLump(12, 4, vEdges) && fReadLump(13, 4, vSurfEdges);
			m_vPlanes = std::move(vPlanes); m_vNodes = std::move(vNodes); m_vLeaves = std::move(vLeaves);
			m_vModels = std::move(vModels); m_vLeafBrushes = std::move(vLeafBrushes);
			m_vBrushes = std::move(vBrushes); m_vBrushSides = std::move(vBrushSides);
			if (bDispOk)
			{
				m_vVerts = std::move(vVerts); m_vFaces = std::move(vFaces);
				m_vEdges = std::move(vEdges); m_vSurfEdges = std::move(vSurfEdges);
			}
			else
				m_sDiag = "displacement " + m_sDiag;
			if (bLoadVis)
			{
				const std::string sSavedDiag = m_sDiag;
				std::vector<uint8_t> vVis;
				if (fReadLump(4, 1, vVis) && vVis.size() >= 4)
					m_vVis = std::move(vVis);
				m_sDiag = sSavedDiag;
			}
			return true;
		}

		bool BuildPvs(BspPvs_t& out) const
		{
			out.Clear();
			if (m_vVis.size() < 4 || m_vPlanes.size() < 20 || m_vNodes.size() < 32
				|| m_vLeaves.size() < 32 || m_vModels.size() < 48)
				return false;
			const int iPlaneCount = int(m_vPlanes.size() / 20);
			const int iNodeCount = int(m_vNodes.size() / 32);
			const int iLeafCount = int(m_vLeaves.size() / 32);
			const int iHeadNode = RdI32(m_vModels, 36);
			const int iNumClusters = RdI32(m_vVis, 0);
			if (iHeadNode < 0 || iHeadNode >= iNodeCount || iNumClusters <= 0 || iNumClusters > 65536)
				return false;
			if (size_t(4) + size_t(iNumClusters) * 8u > m_vVis.size())
				return false;
			out.m_vPlanes.resize(size_t(iPlaneCount));
			for (int i = 0; i < iPlaneCount; ++i)
			{
				const size_t uOff = size_t(i) * 20u;
				const Vector vN = { RdF32(m_vPlanes, uOff), RdF32(m_vPlanes, uOff + 4), RdF32(m_vPlanes, uOff + 8) };
				const float flD = RdF32(m_vPlanes, uOff + 12);
				if (!std::isfinite(vN.x) || !std::isfinite(vN.y) || !std::isfinite(vN.z) || !std::isfinite(flD))
				{
					out.Clear();
					return false;
				}
				out.m_vPlanes[size_t(i)] = { vN, flD };
			}
			out.m_vNodes.resize(size_t(iNodeCount));
			for (int i = 0; i < iNodeCount; ++i)
			{
				const size_t uOff = size_t(i) * 32u;
				const int iPlane = RdI32(m_vNodes, uOff);
				const int iC0 = RdI32(m_vNodes, uOff + 4);
				const int iC1 = RdI32(m_vNodes, uOff + 8);
				if (iPlane < 0 || iPlane >= iPlaneCount
					|| iC0 >= iNodeCount || (iC0 < 0 && -int64_t(iC0) - 1 >= iLeafCount)
					|| iC1 >= iNodeCount || (iC1 < 0 && -int64_t(iC1) - 1 >= iLeafCount))
				{
					out.Clear();
					return false;
				}
				out.m_vNodes[size_t(i)] = { iPlane, { iC0, iC1 } };
			}
			out.m_vLeafCluster.resize(size_t(iLeafCount));
			out.m_vLeafArea.resize(size_t(iLeafCount));
			for (int i = 0; i < iLeafCount; ++i)
			{
				const size_t uLeafOff = size_t(i) * 32u;
				out.m_vLeafCluster[size_t(i)] = RdI16(m_vLeaves, uLeafOff + 4u);
				out.m_vLeafArea[size_t(i)] = int16_t(RdU16(m_vLeaves, uLeafOff + 6u) & 0x1FFu);
			}
			out.m_vVis = m_vVis;
			out.m_iHeadNode = iHeadNode;
			out.m_iNumClusters = iNumClusters;
			return true;
		}

		const std::string& Diagnostic() const { return m_sDiag; }
		int ModelCount() const { return int(m_vModels.size() / 48); }

		bool BuildModelBrushes(int iModel, std::vector<std::vector<Vector4D>>& vOut,
			BrushModelStatus_t* pStatus = nullptr) const
		{
			vOut.clear();
			const auto fDone = [&](BrushModelStatus_t tStatus, bool bOk) -> bool
			{
				if (pStatus)
					*pStatus = tStatus;
				if (!bOk)
					vOut.clear();
				return bOk;
			};
			if (iModel <= 0 || size_t(iModel) * 48 + 48 > m_vModels.size())
				return fDone(BrushModelStatus_t::kInvalid, false);
			const int iHeadNode = RdI32(m_vModels, size_t(iModel) * 48 + 36);
			const int iNodeCount = int(m_vNodes.size() / 32);
			const int iLeafCount = int(m_vLeaves.size() / 32);
			const int iPlaneCount = int(m_vPlanes.size() / 20);
			const int iBrushCount = int(m_vBrushes.size() / 12);
			const int iSideCount = int(m_vBrushSides.size() / 8);
			const int iLeafBrushCount = int(m_vLeafBrushes.size() / 2);
			if (iHeadNode < 0 || iHeadNode >= iNodeCount || iNodeCount <= 0 || iLeafCount <= 0
				|| iPlaneCount <= 0 || iBrushCount <= 0)
				return fDone(BrushModelStatus_t::kInvalid, false);

			std::vector<uint8_t> vSeenNode(size_t(iNodeCount), 0);
			std::vector<uint8_t> vSeenLeaf(size_t(iLeafCount), 0);
			std::vector<uint8_t> vSeenBrush(size_t(iBrushCount), 0);
			std::vector<int> vNodeStack;
			vNodeStack.push_back(iHeadNode);
			std::vector<int> vBrushes;
			while (!vNodeStack.empty())
			{
				const int iIdx = vNodeStack.back();
				vNodeStack.pop_back();
				if (iIdx >= 0)
				{
					if (iIdx >= iNodeCount)
						return fDone(BrushModelStatus_t::kInvalid, false);
					if (vSeenNode[size_t(iIdx)])
						continue;
					vSeenNode[size_t(iIdx)] = 1;
					const size_t uNode = size_t(iIdx) * 32;
					const int aChild[2] = { RdI32(m_vNodes, uNode + 4), RdI32(m_vNodes, uNode + 8) };
					for (const int iChild : aChild)
					{
						if (iChild >= iNodeCount)
							return fDone(BrushModelStatus_t::kInvalid, false);
						if (iChild < 0 && -int64_t(iChild) - 1 >= iLeafCount)
							return fDone(BrushModelStatus_t::kInvalid, false);
						vNodeStack.push_back(iChild);
					}
				}
				else
				{
					const int64_t iLeaf64 = -int64_t(iIdx) - 1;
					if (iLeaf64 < 0 || iLeaf64 >= iLeafCount)
						return fDone(BrushModelStatus_t::kInvalid, false);
					const size_t iLeaf = size_t(iLeaf64);
					if (vSeenLeaf[iLeaf])
						continue;
					vSeenLeaf[iLeaf] = 1;
					const size_t uLeaf = iLeaf * 32;
					const int iFirst = RdU16(m_vLeaves, uLeaf + 24);
					const int iCount = RdU16(m_vLeaves, uLeaf + 26);
					if (int64_t(iFirst) + iCount > iLeafBrushCount)
						return fDone(BrushModelStatus_t::kInvalid, false);
					for (int k = 0; k < iCount; ++k)
					{
						const int iBrush = RdU16(m_vLeafBrushes, size_t(iFirst + k) * 2);
						if (iBrush >= iBrushCount)
							return fDone(BrushModelStatus_t::kInvalid, false);
						if (!vSeenBrush[size_t(iBrush)])
						{
							vSeenBrush[size_t(iBrush)] = 1;
							vBrushes.push_back(iBrush);
						}
					}
				}
			}

			for (const int iBrush : vBrushes)
			{
				const size_t uBrush = size_t(iBrush) * 12;
				const int iFirstSide = RdI32(m_vBrushes, uBrush);
				const int iNumSides = RdI32(m_vBrushes, uBrush + 4);
				const int iContents = RdI32(m_vBrushes, uBrush + 8);
				if ((iContents & MASK_PLAYERSOLID_BRUSHONLY) == 0)
					continue;
				if (iFirstSide < 0 || iNumSides <= 0 || iNumSides > 256
					|| int64_t(iFirstSide) + iNumSides > iSideCount)
					return fDone(BrushModelStatus_t::kInvalid, false);
				std::vector<Vector4D> vPlanes;
				vPlanes.reserve(size_t(iNumSides));
				for (int s = 0; s < iNumSides; ++s)
				{
					const size_t uSide = size_t(iFirstSide + s) * 8;
					const int iPlane = RdU16(m_vBrushSides, uSide);
					if (iPlane >= iPlaneCount)
						return fDone(BrushModelStatus_t::kInvalid, false);
					const size_t uPl = size_t(iPlane) * 20;
					Vector vN = { RdF32(m_vPlanes, uPl), RdF32(m_vPlanes, uPl + 4), RdF32(m_vPlanes, uPl + 8) };
					float flDist = RdF32(m_vPlanes, uPl + 12);
					const float flLen = vN.Length();
					if (!(flLen > 1e-4f) || !std::isfinite(flLen) || !std::isfinite(flDist))
						return fDone(BrushModelStatus_t::kInvalid, false);
					vN /= flLen;
					flDist /= flLen;
					bool bDup = false;
					for (const auto& p : vPlanes)
					{
						if (std::fabs(p.x - vN.x) < 1e-4f && std::fabs(p.y - vN.y) < 1e-4f
							&& std::fabs(p.z - vN.z) < 1e-4f && std::fabs(p.w - flDist) < 1e-2f)
						{
							bDup = true;
							break;
						}
					}
					if (bDup)
						continue;
					Vector4D tOut{};
					tOut.x = vN.x;
					tOut.y = vN.y;
					tOut.z = vN.z;
					tOut.w = flDist;
					vPlanes.push_back(tOut);
				}
				if (vPlanes.size() < 4)
					return fDone(BrushModelStatus_t::kInvalid, false);
				vOut.push_back(std::move(vPlanes));
			}
			if (vOut.empty())
				return fDone(BrushModelStatus_t::kNoSolidGeometry, false);
			return fDone(BrushModelStatus_t::kOk, true);
		}

		// Some maps contain near-zero-size displacement patches (0.1-1hu) whose
		// degenerate triangles crash vphysics when the engine builds a polysoup.
		// Return their world bounds so callers can skip only those tiny regions.
		void CollectDegenerateDisplacements(std::vector<std::pair<Vector, Vector>>& vOut) const
		{
			vOut.clear();
			if (m_vModels.size() < 48 || m_vFaces.empty() || m_vEdges.empty()
				|| m_vSurfEdges.empty() || m_vVerts.empty())
				return;
			const int iFirstFace = RdI32(m_vModels, 40);
			const int iNumFaces = RdI32(m_vModels, 44);
			const int iFaceCount = int(m_vFaces.size() / 56);
			const int iEdgeCount = int(m_vEdges.size() / 4);
			const int iSurfEdgeCount = int(m_vSurfEdges.size() / 4);
			const int iVertCount = int(m_vVerts.size() / 12);
			const int64_t iFaceEnd = int64_t(iFirstFace) + iNumFaces;
			if (iFirstFace < 0 || iNumFaces <= 0 || iFaceEnd > iFaceCount)
				return;
			for (int fi = iFirstFace; fi < int(iFaceEnd); ++fi)
			{
				const size_t uFace = size_t(fi) * 56;
				const int iDispInfo = int16_t(RdU16(m_vFaces, uFace + 12));
				if (iDispInfo < 0)
					continue;
				const int iFirstEdge = RdI32(m_vFaces, uFace + 4);
				const int iNumEdges = int(RdU16(m_vFaces, uFace + 8));
				if (iFirstEdge < 0 || iNumEdges <= 0 || iNumEdges > 1024
					|| int64_t(iFirstEdge) + iNumEdges > iSurfEdgeCount)
					continue;
				Vector vMins = { FLT_MAX, FLT_MAX, FLT_MAX };
				Vector vMaxs = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
				int iVerts = 0;
				for (int k = 0; k < iNumEdges; ++k)
				{
					const int iSurfEdge = iFirstEdge + k;
					const int iSurf = RdI32(m_vSurfEdges, size_t(iSurfEdge) * 4);
					const int64_t iEdge = iSurf < 0 ? -int64_t(iSurf) : int64_t(iSurf);
					if (iEdge >= iEdgeCount)
						continue;
					const int iVert = RdU16(m_vEdges, size_t(iEdge) * 4 + (iSurf >= 0 ? 0 : 2));
					if (iVert < 0 || iVert >= iVertCount)
						continue;
					const size_t uVert = size_t(iVert) * 12;
					const Vector v = { RdF32(m_vVerts, uVert), RdF32(m_vVerts, uVert + 4), RdF32(m_vVerts, uVert + 8) };
					if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
						continue;
					vMins.x = std::min(vMins.x, v.x); vMins.y = std::min(vMins.y, v.y); vMins.z = std::min(vMins.z, v.z);
					vMaxs.x = std::max(vMaxs.x, v.x); vMaxs.y = std::max(vMaxs.y, v.y); vMaxs.z = std::max(vMaxs.z, v.z);
					++iVerts;
				}
				if (iVerts < 3)
					continue;
				const Vector vSize = vMaxs - vMins;
				if (std::max({ vSize.x, vSize.y, vSize.z }) < 4.f)
				{
					const Vector vPad(2.f, 2.f, 2.f);
					vOut.push_back({ vMins - vPad, vMaxs + vPad });
				}
			}
		}

	private:
		static float RdF32(const std::vector<uint8_t>& v, size_t o)
		{
			float f = 0.f;
			std::memcpy(&f, v.data() + o, sizeof(f));
			return f;
		}
		static int RdI32(const std::vector<uint8_t>& v, size_t o)
		{
			int i = 0;
			std::memcpy(&i, v.data() + o, sizeof(i));
			return i;
		}
		static int16_t RdI16(const std::vector<uint8_t>& v, size_t o)
		{
			int16_t i = 0;
			std::memcpy(&i, v.data() + o, sizeof(i));
			return i;
		}
		static int RdU16(const std::vector<uint8_t>& v, size_t o)
		{
			uint16_t u = 0;
			std::memcpy(&u, v.data() + o, sizeof(u));
			return int(u);
		}

		std::vector<uint8_t> m_vPlanes;
		std::vector<uint8_t> m_vNodes;
		std::vector<uint8_t> m_vLeaves;
		std::vector<uint8_t> m_vModels;
		std::vector<uint8_t> m_vLeafBrushes;
		std::vector<uint8_t> m_vBrushes;
		std::vector<uint8_t> m_vBrushSides;
		std::vector<uint8_t> m_vVerts;
		std::vector<uint8_t> m_vFaces;
		std::vector<uint8_t> m_vEdges;
		std::vector<uint8_t> m_vSurfEdges;
		std::vector<uint8_t> m_vVis;
		std::string m_sDiag;
	};

	class CGeoWorldFilter : public ITraceFilter
	{
	public:
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			return pEntity && pEntity->entindex() == 0;
		}
		TraceType_t GetTraceType() const override { return TRACE_WORLD_ONLY; }
	};

	// VPhysics CreateDebugMesh emits every displacement triangle twice (frontface +
	// inverted backface). Source displacement collision is one-sided, so probe the
	// triangle with a world-only brush trace: only a true frontface registers a hit
	// whose plane normal agrees with the triangle normal.
	inline bool IsDisplacementFrontFace(const Vector& a, const Vector& b, const Vector& c)
	{
		if (!I::EngineTrace)
			return true;
		Vector vN = (b - a).Cross(c - a);
		const float flLen = vN.Length();
		if (flLen < 1e-4f)
			return false;
		vN /= flLen;
		const Vector vCenter = (a + b + c) * (1.f / 3.f);
		Ray_t ray;
		ray.Init(vCenter + vN * 4.f, vCenter - vN * 4.f);
		CGeoWorldFilter filter;
		trace_t tr = {};
		I::EngineTrace->TraceRay(ray, MASK_PLAYERSOLID_BRUSHONLY, &filter, &tr);
		// Ambiguous startsolid (overlapping clip brush/nearby geometry): keep the
		// triangle rather than discarding real walkable displacement ground.
		if (tr.startsolid || tr.allsolid)
			return true;
		if (!tr.DidHit() || tr.fraction >= 1.f)
			return false;
		return tr.plane.normal.Dot(vN) > 0.5f;
	}

	inline bool Extract(const Vector& vMins, const Vector& vMaxs, Mesh_t& tMesh, Stats_t& tStats)
	{
		if (!I::EngineTrace || !I::PhysicsCollision)
			return false;
		const auto tStart = std::chrono::steady_clock::now();
		CBspBrushSource tBsp;
		const bool bBspLoaded = I::EngineClient && I::EngineClient->GetLevelName()
			&& tBsp.Load(I::EngineClient->GetLevelName());
		tStats.m_iBspLoaded = bBspLoaded ? 1 : 0;
		if (!bBspLoaded && !tBsp.Diagnostic().empty())
			tStats.m_sBspDiag = tBsp.Diagnostic();

		// 1) World brushes -> convex plane sets -> triangulated faces.
		try
		{
			// Engine GetBrushesInAABB uses a bounded 1024-entry result buffer for BSP
			// leaves and silently drops entries when an AABB's leaf span overflows it.
			// Query coarse chunks, then adaptively subdivide dense chunks so no query
			// can truncate the brush set, and dedupe brush IDs across chunk borders.
			std::unordered_set<int> setBrushes;
			constexpr float flBrushChunk = 1024.f;
			auto fCollectBrushes = [&](auto&& self, const Vector& vLo, const Vector& vHi, int iDepth) -> void
			{
				if (vLo.x >= vHi.x || vLo.y >= vHi.y || vLo.z >= vHi.z)
					return;
				CUtlVector<int> vChunk;
				I::EngineTrace->GetBrushesInAABB(vLo, vHi, &vChunk, MASK_PLAYERSOLID_BRUSHONLY);
				if (vChunk.Count() >= 512 && iDepth < 6)
				{
					const Vector vMid = (vLo + vHi) * 0.5f;
					for (int ix = 0; ix < 2; ++ix)
					{
						const float x0 = ix ? vMid.x : vLo.x;
						const float x1 = ix ? vHi.x : vMid.x;
						for (int iy = 0; iy < 2; ++iy)
						{
							const float y0 = iy ? vMid.y : vLo.y;
							const float y1 = iy ? vHi.y : vMid.y;
							for (int iz = 0; iz < 2; ++iz)
							{
								const float z0 = iz ? vMid.z : vLo.z;
								const float z1 = iz ? vHi.z : vMid.z;
								self(self, { x0, y0, z0 }, { x1, y1, z1 }, iDepth + 1);
							}
						}
					}
					return;
				}
				for (int i = 0; i < vChunk.Count(); ++i)
					setBrushes.insert(vChunk[i]);
			};
			for (float x = vMins.x; x < vMaxs.x; x += flBrushChunk)
				for (float y = vMins.y; y < vMaxs.y; y += flBrushChunk)
					for (float z = vMins.z; z < vMaxs.z; z += flBrushChunk)
						fCollectBrushes(fCollectBrushes,
							{ x, y, z },
							{ std::min(x + flBrushChunk, vMaxs.x), std::min(y + flBrushChunk, vMaxs.y), std::min(z + flBrushChunk, vMaxs.z) },
							0);
			std::vector<int> vBrushes(setBrushes.begin(), setBrushes.end());
			std::sort(vBrushes.begin(), vBrushes.end());
			tStats.m_iBrushes = int(vBrushes.size());
			for (size_t bi = 0; bi < vBrushes.size(); ++bi)
			{
				const int iBrush = vBrushes[bi];
				CUtlVector<Vector4D> vPlanes;
				int iContents = 0;
				if (!I::EngineTrace->GetBrushInfo(iBrush, &vPlanes, &iContents))
					continue;
				std::vector<Vector4D> vLocal;
				vLocal.reserve(size_t(vPlanes.Count()));
				for (int p = 0; p < vPlanes.Count(); ++p)
					vLocal.push_back(vPlanes[p]);
				const size_t uBefore = tMesh.m_vVerts.size();
				Vector vBrushMins = {}, vBrushMaxs = {};
				AddBrushTriangles(vLocal, tMesh, tStats, &vBrushMins, &vBrushMaxs);
				if (tMesh.m_vVerts.size() > uBefore && vBrushMins.x <= vBrushMaxs.x)
				{
					Brush_t tBrush;
					tBrush.m_vPlanes = vLocal;
					tBrush.m_vMins = vBrushMins;
					tBrush.m_vMaxs = vBrushMaxs;
					tMesh.m_vBrushes.push_back(std::move(tBrush));
				}
				for (size_t v = uBefore; v + 2 < tMesh.m_vVerts.size(); v += 3)
					CountNormal(tMesh.m_vVerts[v], tMesh.m_vVerts[v + 1], tMesh.m_vVerts[v + 2], tStats.m_iBrushUp, tStats.m_iBrushDown);
			}
		}
		catch (...) {}
		tStats.m_flBrushMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tStart).count();

		// 2) Displacements -> chunked debug mesh extraction.
		const auto tDispStart = std::chrono::steady_clock::now();
		try
		{
			auto fConsume = [&](CPhysCollide* pCollide, const Vector& vChunkMins, const Vector& vChunkMaxs)
			{
				Vec3* pVerts = nullptr;
				const int iVerts = I::PhysicsCollision->CreateDebugMesh(pCollide, &pVerts);
				if (iVerts > 0 && pVerts)
				{
					tStats.m_iDispChunks++;
					tStats.m_iDispVerts += iVerts;
					const Vector vChunkPadMins = vChunkMins - Vector(512.f, 512.f, 512.f);
					const Vector vChunkPadMaxs = vChunkMaxs + Vector(512.f, 512.f, 512.f);
					auto fInPad = [&](const Vector& v) -> bool
					{
						return v.x >= vChunkPadMins.x && v.x <= vChunkPadMaxs.x
							&& v.y >= vChunkPadMins.y && v.y <= vChunkPadMaxs.y
							&& v.z >= vChunkPadMins.z && v.z <= vChunkPadMaxs.z;
					};
					// CreateDebugMesh emits each displacement triangle twice (frontface +
					// inverted backface). Keep one copy per unique triangle; otherwise
					// the inverted copy overlaps the floor span as unwalkable geometry
					// and can poison its area during Recast span merging.
					struct DispTriKey_t
					{
						int q[9] = {};
						bool operator==(const DispTriKey_t& o) const
						{
							return std::memcmp(q, o.q, sizeof(q)) == 0;
						}
					};
					struct DispTriKeyHash_t
					{
						size_t operator()(const DispTriKey_t& k) const
						{
							uint64_t h = 1469598103934665603ull;
							for (int v : k.q)
							{
								h ^= uint32_t(v);
								h *= 1099511628211ull;
							}
							return size_t(h);
						}
					};
					struct DispCand_t { Vector a, b, c; bool bBack = false; };
					std::vector<DispCand_t> vCands;
					std::unordered_map<DispTriKey_t, size_t, DispTriKeyHash_t> mapSeen;
					for (int i = 0; i + 2 < iVerts; i += 3)
					{
						// Corrupt VPhysics polysoup vertices can stretch a displacement triangle far
						// outside its chunk (e.g. 4000-hu phantom beams across the 2Fort bridge).
						const Vector& ra = pVerts[i];
						const Vector& rb = pVerts[i + 1];
						const Vector& rc = pVerts[i + 2];
						if ((rb - ra).Length() > 512.f || (rc - rb).Length() > 512.f || (ra - rc).Length() > 512.f
							|| !fInPad(ra) || !fInPad(rb) || !fInPad(rc))
						{
							tStats.m_iDispRejected++;
							continue;
						}
						// CreateDebugMesh emits DirectX CW (inward) triangles; flip to Source CCW outward.
						const Vector& a = pVerts[i];
						const Vector& b = pVerts[i + 2];
						const Vector& c = pVerts[i + 1];
						const bool bBack = !IsDisplacementFrontFace(a, b, c);
						int vq[3][3] = {
							{ int(std::lround(a.x * 8.f)), int(std::lround(a.y * 8.f)), int(std::lround(a.z * 8.f)) },
							{ int(std::lround(b.x * 8.f)), int(std::lround(b.y * 8.f)), int(std::lround(b.z * 8.f)) },
							{ int(std::lround(c.x * 8.f)), int(std::lround(c.y * 8.f)), int(std::lround(c.z * 8.f)) }
						};
						auto fLess = [](const int* p, const int* q)
						{
							for (int k = 0; k < 3; ++k)
								if (p[k] != q[k]) return p[k] < q[k];
							return false;
						};
						if (fLess(vq[1], vq[0])) std::swap(vq[0], vq[1]);
						if (fLess(vq[2], vq[1])) std::swap(vq[1], vq[2]);
						if (fLess(vq[1], vq[0])) std::swap(vq[0], vq[1]);
						DispTriKey_t key;
						std::memcpy(key.q, vq, sizeof(key.q));
						auto it = mapSeen.find(key);
						if (it == mapSeen.end())
						{
							mapSeen.emplace(key, vCands.size());
							vCands.push_back({ a, b, c, bBack });
						}
						else
						{
							DispCand_t& cur = vCands[it->second];
							// Prefer the probe-confirmed frontface; if the probe was ambiguous
							// for both copies, keep the winding whose normal points upward.
							const float flNewNz = (b - a).Cross(c - a).z;
							const float flCurNz = (cur.b - cur.a).Cross(cur.c - cur.a).z;
							if ((cur.bBack && !bBack) || (cur.bBack == bBack && flNewNz > flCurNz))
								cur = { a, b, c, bBack };
						}
					}
					for (const auto& cand : vCands)
					{
						tMesh.AddTriangle(cand.a, cand.b, cand.c, cand.bBack);
						CountNormal(cand.a, cand.b, cand.c, tStats.m_iDispUp, tStats.m_iDispDown);
					}
					I::PhysicsCollision->DestroyDebugMesh(iVerts, pVerts);
				}
				I::PhysicsCollision->DestroyCollide(pCollide);
			};
			// Some maps contain near-zero-size displacement patches whose degenerate
			// triangles fault inside vphysics when the engine builds the collision
			// polysoup. Exclude only tiny AABBs around those patches; valid neighbours
			// are still queried and extracted normally.
			std::vector<std::pair<Vector, Vector>> vBadDisps;
			try
			{
				if (bBspLoaded)
					tBsp.CollectDegenerateDisplacements(vBadDisps);
			}
			catch (...) {}
			auto fIntersectsBad = [&](const Vector& vLo, const Vector& vHi) -> bool
			{
				for (const auto& bad : vBadDisps)
				{
					if (bad.second.x >= vLo.x && bad.first.x <= vHi.x
						&& bad.second.y >= vLo.y && bad.first.y <= vHi.y
						&& bad.second.z >= vLo.z && bad.first.z <= vHi.z)
						return true;
				}
				return false;
			};
			auto fQuery = [&](auto&& self, const Vector& vLo, const Vector& vHi, int iDepth) -> void
			{
				if (fIntersectsBad(vLo, vHi))
				{
					if (iDepth < 6 && (vHi.x - vLo.x) > 16.f && (vHi.y - vLo.y) > 16.f)
					{
						const Vector vMid = (vLo + vHi) * 0.5f;
						for (int ix = 0; ix < 2; ++ix)
							for (int iy = 0; iy < 2; ++iy)
								self(self, { ix ? vMid.x : vLo.x, iy ? vMid.y : vLo.y, vLo.z },
									{ ix ? vHi.x : vMid.x, iy ? vHi.y : vMid.y, vHi.z }, iDepth + 1);
					}
					return;
				}
				CPhysCollide* pCollide = I::EngineTrace->GetCollidableFromDisplacementsInAABB(vLo, vHi);
				if (pCollide)
					fConsume(pCollide, vLo, vHi);
			};
			constexpr float flChunk = 1024.f;
			for (float x = vMins.x; x < vMaxs.x; x += flChunk)
			{
				for (float y = vMins.y; y < vMaxs.y; y += flChunk)
				{
					const Vector vChunkMins = { x, y, vMins.z };
					const Vector vChunkMaxs = { std::min(x + flChunk, vMaxs.x), std::min(y + flChunk, vMaxs.y), vMaxs.z };
					fQuery(fQuery, vChunkMins, vChunkMaxs, 0);
				}
			}
		}
		catch (...) {}
		tStats.m_flDispMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tDispStart).count();

		// 3) Static props -> collision model debug meshes transformed into world space.
		const auto tPropStart = std::chrono::steady_clock::now();
		try
		{
			if (I::StaticPropMgr && I::ModelInfoClient)
			{
				CUtlVector<ICollideable*> vProps;
				I::StaticPropMgr->GetAllStaticProps(&vProps);
				tStats.m_iStaticProps = vProps.Count();
				for (int i = 0; i < vProps.Count(); ++i)
				{
					ICollideable* pCol = vProps[i];
					if (!pCol)
						continue;
					const SolidType_t eSolid = pCol->GetSolid();
					if (eSolid == SOLID_NONE || (pCol->GetSolidFlags() & FSOLID_NOT_SOLID))
						continue;
					const matrix3x4& m = pCol->CollisionToWorldTransform();
					bool bHaveMesh = false;
					if (eSolid != SOLID_BBOX)
					{
						const model_t* pModel = pCol->GetCollisionModel();
						vcollide_t* pVC = pModel ? I::ModelInfoClient->GetVCollide(pModel) : nullptr;
						if (pVC && pVC->solids && pVC->solidCount > 0)
						{
							for (unsigned short s = 0; s < pVC->solidCount; ++s)
							{
								CPhysCollide* pSolid = pVC->solids[s];
								if (!pSolid)
									continue;
								Vec3* pVerts = nullptr;
								const int iVerts = I::PhysicsCollision->CreateDebugMesh(pSolid, &pVerts);
								if (iVerts > 0 && pVerts)
								{
									bHaveMesh = true;
									tStats.m_iStaticPropVerts += iVerts;
									for (int v = 0; v + 2 < iVerts; v += 3)
									{
										const Vector a = TransformPoint(m, pVerts[v]), b = TransformPoint(m, pVerts[v + 1]), c = TransformPoint(m, pVerts[v + 2]);
										// CreateDebugMesh emits DirectX CW (inward) triangles; flip to Source CCW outward.
										tMesh.AddTriangle(a, c, b);
										CountNormal(a, c, b, tStats.m_iPropUp, tStats.m_iPropDown);
									}
									I::PhysicsCollision->DestroyDebugMesh(iVerts, pVerts);
								}
							}
						}
					}
					if (!bHaveMesh && eSolid == SOLID_BBOX)
					{
						// Source SOLID_BBOX colliders are world-axis-aligned: collision origin + OBB mins/maxs.
						const Vector vOrigin = pCol->GetCollisionOrigin();
						const Vector vMins = vOrigin + pCol->OBBMins();
						const Vector vMaxs = vOrigin + pCol->OBBMaxs();
						Vector aCorners[8] = {
							{ vMins.x, vMins.y, vMins.z }, { vMaxs.x, vMins.y, vMins.z },
							{ vMaxs.x, vMaxs.y, vMins.z }, { vMins.x, vMaxs.y, vMins.z },
							{ vMins.x, vMins.y, vMaxs.z }, { vMaxs.x, vMins.y, vMaxs.z },
							{ vMaxs.x, vMaxs.y, vMaxs.z }, { vMins.x, vMaxs.y, vMaxs.z }
						};
						static constexpr int s_aBoxTris[36] = {
							0,2,1, 0,3,2, 4,5,6, 4,6,7,
							0,1,5, 0,5,4, 2,3,7, 2,7,6,
							1,2,6, 1,6,5, 3,0,4, 3,4,7
						};
						for (int k = 0; k < 36; k += 3)
						{
							const Vector& a = aCorners[s_aBoxTris[k]];
							const Vector& b = aCorners[s_aBoxTris[k + 1]];
							const Vector& c = aCorners[s_aBoxTris[k + 2]];
							tMesh.AddTriangle(a, b, c);
							CountNormal(a, b, c, tStats.m_iPropUp, tStats.m_iPropDown);
							tStats.m_iStaticPropVerts += 3;
						}
					}
				}
			}
		}
		catch (...) {}
		tStats.m_flPropMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tPropStart).count();

		// 4) Static solid brush entities (always-solid unparented func_brush,
		// func_conveyor, func_wall, ...) -> exact convex brush sets from the
		// BSP brush-side lumps, placed from the map entity origin/angles.
		// Iterating the map entity lump keeps this global (not PVS-limited);
		// doors, movers, parented/toggled brushes and other dynamic brush
		// geometry stay out of the permanent bake.
		try
		{
			if (bBspLoaded)
			{
				const auto tMapEntities = ParseMapBrushEntities(I::EngineClient->GetMapEntitiesString());
				std::vector<int> vModels;
				vModels.reserve(tMapEntities.size());
				for (const auto& [iModel, tInfo] : tMapEntities)
					vModels.push_back(iModel);
				std::sort(vModels.begin(), vModels.end());
				for (const int iModel : vModels)
				{
					const auto& tInfo = tMapEntities.at(iModel);
					const bool bStaticClass = tInfo.m_sClass == "func_brush" ? tInfo.m_iSolidity == 2
						: (tInfo.m_sClass == "func_conveyor" || tInfo.m_sClass == "func_breakable" || tInfo.m_sClass == "func_wall");
					const bool bKeep = bStaticClass && tInfo.m_sParent.empty() && !tInfo.m_bStartDisabled && !tInfo.m_bDynamicKillOrDisable;
					if (!bKeep)
						continue;
					std::vector<std::vector<Vector4D>> vModelBrushes;
					CBspBrushSource::BrushModelStatus_t tModelStatus = CBspBrushSource::BrushModelStatus_t::kInvalid;
					if (!tBsp.BuildModelBrushes(iModel, vModelBrushes, &tModelStatus))
					{
						if (tModelStatus != CBspBrushSource::BrushModelStatus_t::kNoSolidGeometry)
							tStats.m_iBspMisses++;
						continue;
					}
					bool bModelRejected = false;
					const Vector vOrigin = tInfo.m_vOrigin;
					const QAngle vAngles = tInfo.m_vAngles;
					matrix3x4 mRot{};
					Math::AngleMatrix(vAngles, mRot, true);
					auto fRotate = [&](const Vector& v)
					{
						return Vector{
							mRot[0][0] * v.x + mRot[0][1] * v.y + mRot[0][2] * v.z,
							mRot[1][0] * v.x + mRot[1][1] * v.y + mRot[1][2] * v.z,
							mRot[2][0] * v.x + mRot[2][1] * v.y + mRot[2][2] * v.z
						};
					};
					for (const auto& vLocal : vModelBrushes)
					{
						std::vector<Vector4D> vPlanes;
						vPlanes.reserve(vLocal.size());
						for (const auto& p : vLocal)
						{
							const Vector vN = fRotate(Vector{ p.x, p.y, p.z });
							Vector4D tOut{};
							tOut.x = vN.x;
							tOut.y = vN.y;
							tOut.z = vN.z;
							tOut.w = p.w + vN.Dot(vOrigin);
							vPlanes.push_back(tOut);
						}
						const size_t uBefore = tMesh.m_vVerts.size();
						const size_t uBeforeIdx = tMesh.m_vIdx.size();
						const size_t uBeforeTri = tMesh.m_vUnwalkable.size();
						Vector vBrushMins = {}, vBrushMaxs = {};
						AddBrushTriangles(vPlanes, tMesh, tStats, &vBrushMins, &vBrushMaxs);
						bool bValid = tMesh.m_vVerts.size() > uBefore && vBrushMins.x <= vBrushMaxs.x
							&& std::isfinite(vBrushMins.x) && std::isfinite(vBrushMins.y) && std::isfinite(vBrushMins.z)
							&& std::isfinite(vBrushMaxs.x) && std::isfinite(vBrushMaxs.y) && std::isfinite(vBrushMaxs.z);
						if (bValid)
						{
							const Vector vSize = vBrushMaxs - vBrushMins;
							const Vector vCenter = (vBrushMins + vBrushMaxs) * 0.5f;
							if (vSize.x >= 8192.f || vSize.y >= 8192.f || vSize.z >= 2048.f
								|| (vCenter - vOrigin).Length() > 8192.f)
								bValid = false;
						}
						if (bValid)
						{
							Brush_t tBrush;
							tBrush.m_vPlanes = std::move(vPlanes);
							tBrush.m_vMins = vBrushMins;
							tBrush.m_vMaxs = vBrushMaxs;
							tMesh.m_vBrushes.push_back(std::move(tBrush));
							tStats.m_iEntityBrushes++;
							tStats.m_iEntityBrushTris += int((tMesh.m_vVerts.size() - uBefore) / 3);
							for (size_t v = uBefore; v + 2 < tMesh.m_vVerts.size(); v += 3)
								CountNormal(tMesh.m_vVerts[v], tMesh.m_vVerts[v + 1], tMesh.m_vVerts[v + 2], tStats.m_iBrushUp, tStats.m_iBrushDown);
						}
						else
						{
							bModelRejected = true;
							tMesh.m_vVerts.resize(uBefore);
							tMesh.m_vIdx.resize(uBeforeIdx);
							tMesh.m_vUnwalkable.resize(uBeforeTri);
						}
					}
					if (bModelRejected)
						tStats.m_iBspMisses++;
					else
						tStats.m_iBspModels++;
				}
			}
		}
		catch (...) {}
		tStats.m_iTotalVerts = int(tMesh.m_vVerts.size());
		tStats.m_iTotalTris = int(tMesh.m_vIdx.size() / 3);
		return tStats.m_iTotalTris > 0;
	}
}