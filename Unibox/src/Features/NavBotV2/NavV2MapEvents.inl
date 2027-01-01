// -----------------------------------------------------------------------------
// Anchors
// -----------------------------------------------------------------------------
void CNavEngineV2::ParseEntityAnchors(const std::string& sEntities)
{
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
	struct PaneCandidate_t
	{
		std::string m_sTarget;
		std::string m_sModel;
		Vector m_vOrigin{};
	};
	std::vector<PaneCandidate_t> vPaneCandidates;
	std::vector<std::string> vDynamicBrushTargets;
	std::vector<std::pair<Vector, int>> vFallbackStarts;
	size_t uPos = 0;
	std::string sTok;
	while (NextToken(sEntities, uPos, sTok))
	{
		if (sTok != "{")
			continue;
		std::string sClass;
		std::string sTarget;
		std::string sOrigin;
		std::string sModel;
		std::string sTeamNum;
		bool bAlwaysSolid = false, bFixed = true, bStartDisabled = false;
		bool bHaveOrigin = false;
		while (NextToken(sEntities, uPos, sTok))
		{
			if (sTok == "}")
				break;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextToken(sEntities, uPos, sVal))
				break;
			if (sKey == "classname")
				sClass = sVal;
			else if (sKey == "targetname")
				sTarget = fLower(fTrim(sVal));
			else if (sKey == "model")
				sModel = sVal;
			else if (sKey == "TeamNum" || sKey == "teamnum")
				sTeamNum = sVal;
			else if (sKey == "Solidity" || sKey == "solidity")
				bAlwaysSolid = sVal == "2";
			else if (sKey == "StartDisabled" || sKey == "startdisabled")
				bStartDisabled = std::atoi(sVal.c_str()) != 0;
			else if ((sKey == "parentname" && !sVal.empty()) || (sKey == "angles" && sVal != "0 0 0"))
				bFixed = false;
			else if (sKey == "origin")
			{
				sOrigin = sVal;
				bHaveOrigin = true;
			}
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
					vDynamicBrushTargets.push_back(sOutTarget);
			}
		}
		if (sClass.empty())
			continue;
		const int iWeight = AnchorWeightForClass(sClass);
		if (sClass == "func_movelinear" && sModel.starts_with("*")
			&& std::find(m_vMoveLinearModels.begin(), m_vMoveLinearModels.end(), sModel) == m_vMoveLinearModels.end())
			m_vMoveLinearModels.push_back(sModel);
		const bool bPane = sClass == "func_brush" && bAlwaysSolid && bFixed && !bStartDisabled && sModel.starts_with("*");
		if ((iWeight <= 0 && !bPane) || !bHaveOrigin)
			continue;
		Vector vOrigin = {};
		if (sscanf_s(sOrigin.c_str(), "%f %f %f", &vOrigin.x, &vOrigin.y, &vOrigin.z) != 3)
			continue;
		if (!std::isfinite(vOrigin.x) || !std::isfinite(vOrigin.y) || !std::isfinite(vOrigin.z))
			continue;
		if (bPane)
		{
			vPaneCandidates.push_back({ std::move(sTarget), std::move(sModel), vOrigin });
			continue;
		}
		if (std::fabs(vOrigin.x) < 0.01f && std::fabs(vOrigin.y) < 0.01f && std::fabs(vOrigin.z) < 0.01f)
			continue;
		if (sClass == "info_player_start")
		{
			vFallbackStarts.emplace_back(vOrigin, sTeamNum.empty() ? 0 : std::atoi(sTeamNum.c_str()));
			continue;
		}
		if (sClass == "info_player_teamspawn")
		{
			const int iTeam = sTeamNum.empty() ? 0 : std::atoi(sTeamNum.c_str());
			// Map 3D-skybox cameras (e.g. MatchSummary teamspawns) use TeamNum 0
			// and must never seed a playable component of the navmesh.
			if (sClass == "info_player_teamspawn" && iTeam != TF_TEAM_RED && iTeam != TF_TEAM_BLUE)
				continue;
			m_vSpawns.push_back(vOrigin);
			m_vTeamSpawns.push_back({ vOrigin, iTeam });
		}
		else if (sClass == "team_control_point")
			m_vControlPoints.push_back({ vOrigin, 0 });
		else if (sClass == "func_regenerate")
		{
			m_vHealthPoints.push_back({ vOrigin, 0 });
			m_vAmmoPoints.push_back({ vOrigin, 0 });
		}
		else if (sClass.starts_with("item_healthkit"))
			m_vHealthPoints.push_back({ vOrigin, 0 });
		else if (sClass.starts_with("item_ammopack"))
			m_vAmmoPoints.push_back({ vOrigin, 0 });
		m_vAnchors.push_back({ vOrigin, iWeight });
	}
	for (const auto& cand : vPaneCandidates)
	{
		bool bDynamic = false;
		if (!cand.m_sTarget.empty())
		{
			for (const auto& sPat : vDynamicBrushTargets)
			{
				if (sPat == cand.m_sTarget || fWildcard(sPat, cand.m_sTarget))
				{
					bDynamic = true;
					break;
				}
			}
		}
		if (bDynamic)
			continue;
		// Inline models are absent from the world brush query. Limit the bounds
		// approximation to thin, upright panels; never box a whole room or arch.
		const auto* model = I::ModelLoader ? I::ModelLoader->FindModel(cand.m_sModel.c_str()) : nullptr;
		if (model && I::ModelInfoClient)
		{
			Vector lo, hi;
			I::ModelInfoClient->GetModelBounds(model, lo, hi);
			const Vector size = hi - lo;
			if (size.x > 0 && size.y > 0 && std::min(size.x, size.y) <= kCellSize
				&& std::max(size.x, size.y) >= 48.f && size.z >= 62.f)
				m_vPanes.push_back({ cand.m_vOrigin + lo, cand.m_vOrigin + hi });
		}
	}
	// Generic editor starts can sit outside gameplay; use them only without TF2 team spawns.
	if (m_vSpawns.empty())
	{
		for (const auto& [pos, team] : vFallbackStarts)
		{
			m_vSpawns.push_back(pos);
			m_vTeamSpawns.push_back({ pos, team });
			m_vAnchors.push_back({ pos, 3 });
		}
	}
}

void CNavEngineV2::ParseMapEvents(const std::string& sEntities)
{
	m_doorways.clear();
	m_doorAccess.clear();
	m_doorCrossings.clear();
	m_activeDoors.clear();
	m_sampledActiveDoors.clear();
	m_inflightActiveDoors.clear();
	m_uDoorRegistryCount = 0;
	++m_uDoorPolicyRevision;
	++m_uDoorTopologyRevision;
	m_doorPolicyDirty = true;
	m_vScriptObstacles.clear();
	m_vScriptTriggers.clear();
	m_mScriptEntToObstacle.clear();
	m_uEntityNotifyCount = 0;
	m_uDoorLifecycleWakes = 0;
	m_uDoorLifecycleRemovals = 0;
	m_uDoorLifecycleReleases = 0;
	m_uDoorRebinds = 0;
	m_uCutWorkerBuilds = 0;
	m_iPendingMapEventMask = 0;
	m_iFiredMapEventMask = 0;
	m_bScriptObstaclesNeedMatch = true;
	if (sEntities.empty())
		return;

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
		size_t p = 0, n = 0, star = std::string::npos, mark = 0;
		while (n < sName.size())
		{
			if (p < sPat.size() && (sPat[p] == '?' || sPat[p] == sName[n]))
			{
				++p; ++n;
			}
			else if (p < sPat.size() && sPat[p] == '*')
			{
				star = p++; mark = n;
			}
			else if (star != std::string::npos)
			{
				p = star + 1; n = ++mark;
			}
			else
				return false;
		}
		while (p < sPat.size() && sPat[p] == '*')
			++p;
		return p == sPat.size();
	};

	struct IoOutput_t
	{
		std::string m_sTarget;
		std::string m_sInput;
		std::string m_sKey;
		uint8_t m_uMask = 0;
		bool m_bOpens = false;
		bool m_bApproach = false;
	};
	struct IoEntity_t
	{
		std::string m_sClass;
		std::string m_sTarget;
		std::string m_sModel;
		std::string m_sParent;
		std::string m_sFilter;
		std::string m_sTeamNum;
		std::string m_sNegated;
		std::string m_sControlPoint;
		std::string m_sPointIndex;
		std::string m_sSpawnFlags;
		std::string m_sStartDisabled;
		std::string m_sRenderMode;
		std::string m_sWait;
		std::string m_sSolidity;
		Vector m_vOrigin{};
		Vector m_vAngles{};
		std::vector<IoOutput_t> m_vOutputs;
	};
	std::vector<IoEntity_t> entities;
	size_t uPos = 0;
	std::string sTok;
	while (NextToken(sEntities, uPos, sTok))
	{
		if (sTok != "{")
			continue;
		IoEntity_t e;
		std::string sOrigin, sAngles;
		while (NextToken(sEntities, uPos, sTok))
		{
			if (sTok == "}")
				break;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextToken(sEntities, uPos, sVal))
				break;
			if (sKey == "classname")
				e.m_sClass = fLower(sVal);
			else if (sKey == "targetname")
				e.m_sTarget = fLower(fTrim(sVal));
			else if (sKey == "model")
				e.m_sModel = sVal;
			else if (sKey == "parentname")
				e.m_sParent = sVal;
			else if (sKey == "filtername")
				e.m_sFilter = fLower(fTrim(sVal));
			else if (sKey == "TeamNum" || sKey == "teamnum")
				e.m_sTeamNum = fTrim(sVal);
			else if (sKey == "Negated" || sKey == "negated")
				e.m_sNegated = fTrim(sVal);
			else if (sKey == "controlpoint" || sKey == "ControlPoint")
				e.m_sControlPoint = fTrim(sVal);
			else if (sKey == "point_index" || sKey == "PointIndex")
				e.m_sPointIndex = fTrim(sVal);
			else if (sKey == "spawnflags" || sKey == "SpawnFlags")
				e.m_sSpawnFlags = fTrim(sVal);
			else if (sKey == "StartDisabled" || sKey == "startdisabled")
				e.m_sStartDisabled = fTrim(sVal);
			else if (sKey == "rendermode" || sKey == "RenderMode")
				e.m_sRenderMode = fTrim(sVal);
			else if (sKey == "wait" || sKey == "Wait")
				e.m_sWait = fTrim(sVal);
			else if (sKey == "Solidity" || sKey == "solidity")
				e.m_sSolidity = fTrim(sVal);
			else if (sKey == "origin")
				sOrigin = sVal;
			else if (sKey == "angles")
				sAngles = sVal;
			else if (sKey.size() >= 2 && sKey[0] == 'O' && sKey[1] == 'n')
			{
				auto fNextField = [](std::string_view& sv) -> std::string
				{
					const size_t uEnd = sv.find_first_of(",\x1b");
					std::string sOut(sv.substr(0, uEnd));
					sv.remove_prefix(uEnd == std::string_view::npos ? sv.size() : uEnd + 1);
					return sOut;
				};
				std::string_view svValue(sVal);
				std::string sTarget = fLower(fTrim(fNextField(svValue)));
				if (sTarget.empty() || sTarget[0] == '!')
					continue;
				const std::string sInput = fLower(fTrim(fNextField(svValue)));
				const std::string sLowerKey = fLower(sKey);
				uint8_t uHint = 0;
				if (sLowerKey.find("cap") != std::string::npos)
					uHint = kNavMapEventCapture;
				else if (sLowerKey.find("setup") != std::string::npos)
					uHint = kNavMapEventSetup;
				else if (sLowerKey.find("round") != std::string::npos || sLowerKey.find("spawn") != std::string::npos)
					uHint = kNavMapEventRound;
				else if (sLowerKey.find("flag") != std::string::npos)
					uHint = kNavMapEventFlag;
				else if (sLowerKey.find("train") != std::string::npos || sLowerKey.find("payload") != std::string::npos
					|| sLowerKey.find("escort") != std::string::npos)
					uHint = kNavMapEventPayload;
				else if (sLowerKey.find("trigger") != std::string::npos || sLowerKey.find("touch") != std::string::npos
					|| sLowerKey.find("use") != std::string::npos || sLowerKey.find("press") != std::string::npos
					|| sLowerKey.find("open") != std::string::npos || sLowerKey.find("close") != std::string::npos)
					uHint = kNavMapEventTrigger;
				else if (sLowerKey.find("timer") != std::string::npos || sLowerKey.find("tick") != std::string::npos)
					uHint = kNavMapEventPeriodic;
				// Only explicit opening inputs grant automatic trigger-side access.
				const bool bOpens = sInput == "open" || sInput == "toggle";
				const bool bApproach = sLowerKey == "onstarttouch" || sLowerKey == "onstarttouchall" || sLowerKey == "ontrigger";
				e.m_vOutputs.push_back({ sTarget, sInput, sLowerKey, uHint, bOpens, bApproach });
			}
		}
		if (e.m_sClass.empty())
			continue;
		if (!sOrigin.empty())
		{
			if (sscanf_s(sOrigin.c_str(), "%f %f %f", &e.m_vOrigin.x, &e.m_vOrigin.y, &e.m_vOrigin.z) != 3)
				e.m_vOrigin = {};
		}
		if (!sAngles.empty())
		{
			if (sscanf_s(sAngles.c_str(), "%f %f %f", &e.m_vAngles.x, &e.m_vAngles.y, &e.m_vAngles.z) != 3)
				e.m_vAngles = {};
		}
		entities.push_back(std::move(e));
	}
	if (entities.empty())
		return;

	// Unfiltered triggers can open for either team; filter_activator_tfteam
	// limits the opening side to the matching team (or non-matching when
	// negated). Control-point-owner filters resolve the live point owner at
	// runtime (and fall back to the filter's TeamNum while unowned).
	struct TeamFilter_t
	{
		int m_iTeam = 0;
		int m_iControlPoint = -1;
		bool m_bNegated = false;
	};
	std::unordered_map<std::string, int> controlPointIndices;
	for (const auto& e : entities)
	{
		if (e.m_sClass != "team_control_point" || e.m_sTarget.empty() || e.m_sPointIndex.empty())
			continue;
		const int iIndex = std::atoi(e.m_sPointIndex.c_str());
		if (iIndex >= 0)
			controlPointIndices[e.m_sTarget] = iIndex;
	}
	std::unordered_map<std::string, TeamFilter_t> teamFilters;
	for (const auto& e : entities)
	{
		if (e.m_sClass != "filter_activator_tfteam" || e.m_sTarget.empty())
			continue;
		const int iTeam = std::atoi(e.m_sTeamNum.c_str());
		if (iTeam <= 0)
			continue;
		int iControlPoint = -1;
		if (!e.m_sControlPoint.empty())
		{
			const auto itCP = controlPointIndices.find(fLower(fTrim(e.m_sControlPoint)));
			if (itCP != controlPointIndices.end())
				iControlPoint = itCP->second;
			else
				iControlPoint = -2; // unresolved control-point filter
		}
		teamFilters[e.m_sTarget] = {
			iTeam,
			iControlPoint,
			std::atoi(e.m_sNegated.c_str()) != 0
		};
	}

	std::unordered_map<std::string, std::vector<int>> byName;
	for (int i = 0; i < int(entities.size()); ++i)
		if (!entities[size_t(i)].m_sTarget.empty())
			byName[entities[size_t(i)].m_sTarget].push_back(i);

	struct Edge_t { int to; uint8_t mask; bool m_bOpens; std::string sKey; std::string sInput; };
	std::vector<std::vector<Edge_t>> adj(entities.size());
	auto fResolveTargets = [&](const std::string& sPat, std::vector<int>& vOut)
	{
		if (sPat.find('*') == std::string::npos && sPat.find('?') == std::string::npos)
		{
			if (const auto it = byName.find(sPat); it != byName.end())
				vOut.insert(vOut.end(), it->second.begin(), it->second.end());
			return;
		}
		for (const auto& [name, ids] : byName)
			if (fWildcard(sPat, name))
				vOut.insert(vOut.end(), ids.begin(), ids.end());
	};
	auto fClassMask = [](const std::string& sClass) -> uint8_t
	{
		if (sClass == "logic_auto" || sClass == "team_control_point_round") return kNavMapEventRound;
		if (sClass.starts_with("team_control_point") || sClass.starts_with("trigger_capture"))
			return kNavMapEventCapture;
		if (sClass.starts_with("path_track"))
			return kNavMapEventPayload;
		if (sClass.starts_with("trigger_") || sClass == "func_button" || sClass == "func_rot_button")
			return kNavMapEventTrigger;
		if (sClass.starts_with("logic_timer")) return kNavMapEventPeriodic;
		return 0;
	};

	for (size_t i = 0; i < entities.size(); ++i)
	{
		std::vector<int> vTargets;
		for (const auto& out : entities[i].m_vOutputs)
		{
			vTargets.clear();
			fResolveTargets(out.m_sTarget, vTargets);
			for (int to : vTargets)
				if (to >= 0 && to < int(entities.size()) && to != int(i))
					adj[i].push_back({ to, out.m_uMask, out.m_bOpens, out.m_sKey, out.m_sInput });
		}
	}

	std::vector<uint8_t> masks(entities.size(), 0);
	for (size_t i = 0; i < entities.size(); ++i)
	{
		masks[i] = fClassMask(entities[i].m_sClass);
		for (const auto& e : adj[i])
			if (e.mask)
				masks[size_t(e.to)] |= e.mask;
	}
	auto fPropagate = [&]()
	{
		bool bChanged = true;
		int iPasses = 0;
		while (bChanged && iPasses++ < 64)
		{
			bChanged = false;
			for (size_t i = 0; i < entities.size(); ++i)
			{
				if (!masks[i])
					continue;
				for (const auto& e : adj[i])
				{
					const uint8_t uNew = masks[size_t(e.to)] | masks[i] | e.mask;
					if (uNew != masks[size_t(e.to)])
					{
						masks[size_t(e.to)] = uNew;
						bChanged = true;
					}
				}
			}
		}
	};
	fPropagate();
	for (size_t i = 0; i < entities.size(); ++i)
	{
		if (!adj[i].empty() && masks[i] == 0)
		{
			masks[i] = kNavMapEventPeriodic;
			fPropagate();
		}
	}

	auto fIsDoorClass = [](const std::string& sClass)
	{
		return sClass == "func_door" || sClass == "func_door_rotating"
			|| sClass == "prop_door_rotating" || sClass == "func_movelinear";
	};
	g_vParentedDoorVisuals.clear();
	for (const auto& e : entities)
	{
		if (e.m_sParent.empty() || e.m_sClass.empty() || e.m_sModel.empty()
			|| e.m_sModel[0] == '*' || fIsDoorClass(e.m_sClass))
			continue;
		const std::string sParent = fLower(fTrim(e.m_sParent));
		const bool bDoorParent = std::any_of(entities.begin(), entities.end(), [&](const IoEntity_t& p)
		{
			return p.m_sTarget == sParent && fIsDoorClass(p.m_sClass);
		});
		if (bDoorParent)
			g_vParentedDoorVisuals.push_back({ e.m_sModel, e.m_vOrigin });
	}
	auto fIsObstacleClass = [&](const std::string& sClass)
	{
		return fIsDoorClass(sClass) || sClass == "func_brush" || sClass == "func_wall_toggle"
			|| sClass == "func_breakable" || sClass == "func_physbox" || sClass == "func_physbox_multiplayer"
			|| sClass == "prop_dynamic" || sClass == "prop_physics" || sClass == "prop_physics_multiplayer";
	};
	std::vector<int> entityObstacle(entities.size(), -1);
	for (size_t i = 0; i < entities.size(); ++i)
	{
		const IoEntity_t& e = entities[i];
		if (!fIsObstacleClass(e.m_sClass) || e.m_sModel.empty())
			continue;
		const bool bDoor = fIsDoorClass(e.m_sClass);
		if (!bDoor)
		{
			if (!e.m_sParent.empty())
				continue; // parented visual/animated prop
			const std::string sLowerModel = fLower(e.m_sModel);
			if (sLowerModel.find("door") != std::string::npos)
				continue; // door visual prop, real blocker is the door brush
			if (masks[i] == 0)
				continue; // unscripted dynamic props are handled by the live prop scan
		}
		ScriptObstacle_t ob;
		ob.m_sModel = e.m_sModel;
		ob.m_bDoor = bDoor;
		// SF_DOOR_LOCKED belongs to CBaseDoor, not movelinear/prop-door flags.
		ob.m_bInitiallyLocked = (e.m_sClass == "func_door" || e.m_sClass == "func_door_rotating")
			&& (std::atoi(e.m_sSpawnFlags.c_str()) & 2048) != 0;
		ob.m_bNonRendered = bDoor && std::atoi(e.m_sRenderMode.c_str()) == 10;
		ob.m_bHoldOpen = bDoor && !e.m_sWait.empty() && std::atof(e.m_sWait.c_str()) < 0.0;
		ob.m_vClosedOrigin = e.m_vOrigin;
		ob.m_vClosedAngles = e.m_vAngles;
		ob.m_iEventMask = uint8_t((masks[i] ? masks[i] : kNavMapEventPeriodic) | kNavMapEventPeriodic);
		if (bDoor && I::ModelLoader && I::ModelInfoClient)
		{
			if (const model_t* pDoorModel = I::ModelLoader->FindModel(e.m_sModel.c_str()))
			{
				if (pDoorModel->type == mod_brush && pDoorModel->brush.nummodelsurfaces == 0)
					ob.m_bNonRendered = true;
				Vector lo{}, hi{};
				I::ModelInfoClient->GetModelBounds(pDoorModel, lo, hi);
				if (std::isfinite(lo.x) && std::isfinite(lo.y) && std::isfinite(lo.z)
					&& std::isfinite(hi.x) && std::isfinite(hi.y) && std::isfinite(hi.z)
					&& hi.x > lo.x + 0.05f && hi.y > lo.y + 0.05f && hi.z > lo.z + 0.05f)
				{
					matrix3x4 mat{};
					Math::AngleMatrix(e.m_vAngles, mat, true);
					mat[0][3] = e.m_vOrigin.x; mat[1][3] = e.m_vOrigin.y; mat[2][3] = e.m_vOrigin.z;
					Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
					for (int c = 0; c < 8; ++c)
					{
						const Vector local = { (c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y, (c & 4) ? hi.z : lo.z };
						const Vector p = {
							mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
							mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
							mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
						};
						wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
						wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
					}
					if (std::isfinite(wmin.x) && std::isfinite(wmin.y) && std::isfinite(wmin.z)
						&& std::isfinite(wmax.x) && std::isfinite(wmax.y) && std::isfinite(wmax.z))
					{
						ob.m_tCutClosed = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
						ob.m_bHasCutClosed = true;
						const int iAxis = (hi.x - lo.x) <= (hi.y - lo.y) ? 0 : 1;
						Vector vNormal = { mat[0][iAxis], mat[1][iAxis], 0.f };
						const float flLen = vNormal.Length();
						if (flLen > 0.5f)
						{
							vNormal /= flLen;
							const Vector localCenter = { (lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f };
							Vector vCenter = {
								mat[0][0] * localCenter.x + mat[0][1] * localCenter.y + mat[0][2] * localCenter.z + mat[0][3],
								mat[1][0] * localCenter.x + mat[1][1] * localCenter.y + mat[1][2] * localCenter.z + mat[1][3],
								wmin.z
							};
							ob.m_vClosedCenter = vCenter;
							ob.m_vClosedNormal = vNormal;
							ob.m_bHasClosedPlane = std::isfinite(vCenter.x) && std::isfinite(vCenter.y);
							// Only upright, fixed-frame door leaves. Moving slabs and platforms
							// continue through the existing mover handling.
							const float width = std::max(hi.x - lo.x, hi.y - lo.y);
							const float thickness = std::min(hi.x - lo.x, hi.y - lo.y);
							const bool brushDoor = e.m_sClass == "func_door" || e.m_sClass == "func_door_rotating";
							if (ob.m_bHasClosedPlane && e.m_sParent.empty() && mat[2][2] > .999f
								&& ((brushDoor && !(std::atoi(e.m_sSpawnFlags.c_str()) & (4 | 8))) || e.m_sClass == "prop_door_rotating")
								&& width >= 48.f && width > thickness && hi.z - lo.z >= 62.f)
							{
								ob.m_bSeparator = true;
								ob.m_bActiveCut = true;
								ob.m_tCut = ob.m_tCutClosed;
								m_doorways.push_back({ uint32_t(m_vScriptObstacles.size()), ob.m_tCutClosed,
									vCenter, vNormal, width * .5f, {} });
							}
						}
					}
				}
			}
		}
		entityObstacle[i] = int(m_vScriptObstacles.size());
		m_vScriptObstacles.push_back(std::move(ob));
	}

	for (size_t i = 0; i < entities.size(); ++i)
	{
		for (const auto& edge : adj[i])
		{
			if (edge.to < 0 || edge.to >= int(entities.size()))
				continue;
			const int iDst = entityObstacle[size_t(edge.to)];
			if (iDst < 0 || m_vScriptObstacles[size_t(iDst)].m_bDoor)
				continue;
			const IoEntity_t& dstEnt = entities[size_t(edge.to)];
			if (dstEnt.m_sClass == "func_brush" && std::atoi(dstEnt.m_sSolidity.c_str()) != 2)
			{
				if (edge.sInput == "disable" || edge.sInput == "turnoff" || edge.sInput == "toggle")
					m_vScriptObstacles[size_t(iDst)].m_bCanDisable = true;
			}
			else if (dstEnt.m_sClass == "func_wall_toggle")
			{
				if (edge.sInput == "toggle")
					m_vScriptObstacles[size_t(iDst)].m_bCanDisable = true;
			}
			else if (dstEnt.m_sClass == "prop_dynamic"
				&& (edge.sInput == "disable" || edge.sInput == "turnoff"))
			{
				for (const auto& other : adj[i])
					if (other.to == edge.to && other.sKey == edge.sKey && other.sInput == "disablecollision")
					{
						m_vScriptObstacles[size_t(iDst)].m_bCanDisable = true;
						break;
					}
			}
		}
	}

	// Only explicit opening inputs on obstacle edges, reached through logic
	// relays, grant automatic trigger-side door access. Notification traversal
	// still uses the full graph above.
	std::vector<std::vector<int>> openAdj(entities.size());
	for (size_t i = 0; i < entities.size(); ++i)
	{
		for (const auto& edge : adj[i])
		{
			const int to = edge.to;
			if (entityObstacle[size_t(to)] >= 0)
			{
				if (edge.m_bOpens)
					openAdj[i].push_back(to);
			}
			else
			{
				const std::string& sClass = entities[size_t(to)].m_sClass;
				if (sClass.starts_with("logic_") || sClass.starts_with("math_"))
					openAdj[i].push_back(to);
			}
		}
	}
	std::vector<std::vector<Edge_t>> openGraph(entities.size());
	for (size_t i = 0; i < openAdj.size(); ++i)
		for (int to : openAdj[i])
			openGraph[i].push_back({ to, 0, false, {}, {} });

	// Event-driven doors (setup gates, payload checkpoint gates, capture gates)
	// have no player trigger volume. Mark which map-event bits can open them via
	// explicit Open/Toggle paths through logic/math relays so unobserved/dormant
	// doors are not statically sealed before the event fires.
	std::vector<uint8_t> entityEventEnableMask(entities.size(), 0);
	{
		constexpr uint8_t kEventOpenBits = kNavMapEventRound | kNavMapEventCapture | kNavMapEventPayload
			| kNavMapEventFlag | kNavMapEventSetup;
		std::vector<uint8_t> isCaptureRelay(entities.size(), 0);
		for (size_t i = 0; i < entities.size(); ++i)
		{
			const std::string& sClass = entities[i].m_sClass;
			if (!sClass.starts_with("logic_") && !sClass.starts_with("math_"))
				continue;
			for (const auto& out : entities[i].m_vOutputs)
			{
				if (out.m_sInput == "capturecurrentcp")
				{
					isCaptureRelay[i] = 1;
					break;
				}
			}
		}
		std::vector<uint8_t> nodeBits(entities.size(), 0);
		std::vector<int> stack;
		auto fSeed = [&](int node, uint8_t bits)
		{
			if (node < 0 || node >= int(entities.size()) || !bits)
				return;
			if (entityObstacle[size_t(node)] >= 0)
				return;
			const std::string& sClass = entities[size_t(node)].m_sClass;
			if (!sClass.starts_with("logic_") && !sClass.starts_with("math_"))
				return;
			// Payload capture relays fire CaptureCurrentCP when a point is
			// captured, not on every escort_progress tick.
			if (isCaptureRelay[size_t(node)])
				bits = uint8_t((bits & ~kNavMapEventPayload) | kNavMapEventCapture);
			if ((nodeBits[size_t(node)] | bits) == nodeBits[size_t(node)])
				return;
			nodeBits[size_t(node)] |= bits;
			stack.push_back(node);
		};
		for (size_t i = 0; i < entities.size(); ++i)
		{
			if (isCaptureRelay[i])
				fSeed(int(i), kNavMapEventCapture);
			for (const auto& edge : adj[i])
			{
				uint8_t bits = edge.mask & kEventOpenBits;
				if (!bits && edge.mask == 0)
					bits = fClassMask(entities[i].m_sClass) & kEventOpenBits;
				if (!bits)
					continue;
				const int to = edge.to;
				if (entityObstacle[size_t(to)] >= 0)
				{
					auto& dstOb = m_vScriptObstacles[size_t(entityObstacle[size_t(to)])];
					if (edge.m_bOpens)
						dstOb.m_iEventOpenMask |= bits;
					if (edge.sInput == "unlock")
						dstOb.m_iEventUnlockMask |= bits;
					else if (edge.sInput == "lock")
						dstOb.m_iEventLockMask |= bits;
				}
				else if (edge.sInput == "enable" && entities[size_t(to)].m_sClass.starts_with("trigger_"))
					entityEventEnableMask[size_t(to)] |= bits;
				else
					fSeed(to, bits);
			}
		}
		while (!stack.empty())
		{
			const int cur = stack.back();
			stack.pop_back();
			const uint8_t bits = nodeBits[size_t(cur)] & kEventOpenBits;
			for (const auto& edge : openGraph[size_t(cur)])
			{
				const int to = edge.to;
				if (entityObstacle[size_t(to)] >= 0)
				{
					m_vScriptObstacles[size_t(entityObstacle[size_t(to)])].m_iEventOpenMask |= bits;
					continue;
				}
				uint8_t nextBits = bits;
				if (isCaptureRelay[size_t(to)])
					nextBits = uint8_t((nextBits & ~kNavMapEventPayload) | kNavMapEventCapture);
				if ((nodeBits[size_t(to)] | nextBits) != nodeBits[size_t(to)])
				{
					nodeBits[size_t(to)] |= nextBits;
					stack.push_back(to);
				}
			}
			for (const auto& edge : adj[size_t(cur)])
			{
				if (edge.sInput == "enable" && entities[size_t(edge.to)].m_sClass.starts_with("trigger_"))
					entityEventEnableMask[size_t(edge.to)] |= bits;
				else if (entityObstacle[size_t(edge.to)] >= 0)
				{
					auto& dstOb = m_vScriptObstacles[size_t(entityObstacle[size_t(edge.to)])];
					if (edge.sInput == "unlock")
						dstOb.m_iEventUnlockMask |= bits;
					else if (edge.sInput == "lock")
						dstOb.m_iEventLockMask |= bits;
				}
			}
		}

		// Restrict event-based dormant clearing strictly to unambiguous one-shot
		// OnSetupFinished -> Disable/TurnOff non-door obstacles reached only via
		// enabled logic_relay Trigger/OnTrigger edges, with no Enable/TurnOn/Toggle
		// or EnableCollision edge anywhere in the entity graph.
		std::vector<uint8_t> vHasAnyEnableOrToggle(m_vScriptObstacles.size(), 0);
		for (size_t i = 0; i < entities.size(); ++i)
		{
			for (const auto& edge : adj[i])
			{
				if (edge.to < 0 || edge.to >= int(entities.size()))
					continue;
				const int iDst = entityObstacle[size_t(edge.to)];
				if (iDst < 0 || m_vScriptObstacles[size_t(iDst)].m_bDoor)
					continue;
				if (edge.sInput == "enable" || edge.sInput == "turnon"
					|| edge.sInput == "toggle" || edge.sInput == "enablecollision")
					vHasAnyEnableOrToggle[size_t(iDst)] = 1;
			}
		}
		auto fIsEnabledRelay = [&](int iIdx) -> bool
		{
			const IoEntity_t& ent = entities[size_t(iIdx)];
			return ent.m_sClass == "logic_relay" && std::atoi(ent.m_sStartDisabled.c_str()) == 0;
		};
		std::vector<uint8_t> vSetupFinish(entities.size(), 0);
		std::vector<int> vSfStack;
		std::vector<uint8_t> vSetupDirectDisable(m_vScriptObstacles.size(), 0);
		std::vector<uint8_t> vSetupHide(m_vScriptObstacles.size(), 0);
		std::vector<uint8_t> vSetupDisableCol(m_vScriptObstacles.size(), 0);
		auto fRecordSetupObstacle = [&](const Edge_t& edge)
		{
			const int iDst = entityObstacle[size_t(edge.to)];
			if (iDst < 0 || m_vScriptObstacles[size_t(iDst)].m_bDoor)
				return;
			const IoEntity_t& dstEnt = entities[size_t(edge.to)];
			if (dstEnt.m_sClass == "func_brush" && std::atoi(dstEnt.m_sSolidity.c_str()) != 2)
			{
				if (edge.sInput == "disable" || edge.sInput == "turnoff")
					vSetupDirectDisable[size_t(iDst)] = 1;
			}
			else if (dstEnt.m_sClass == "prop_dynamic")
			{
				if (edge.sInput == "disable" || edge.sInput == "turnoff")
					vSetupHide[size_t(iDst)] = 1;
				else if (edge.sInput == "disablecollision")
					vSetupDisableCol[size_t(iDst)] = 1;
			}
		};
		for (size_t i = 0; i < entities.size(); ++i)
		{
			for (const auto& edge : adj[i])
			{
				if (edge.to < 0 || edge.to >= int(entities.size()) || edge.sKey != "onsetupfinished")
					continue;
				if (entityObstacle[size_t(edge.to)] >= 0)
					fRecordSetupObstacle(edge);
				else if (edge.sInput == "trigger" && fIsEnabledRelay(edge.to) && !vSetupFinish[size_t(edge.to)])
				{
					vSetupFinish[size_t(edge.to)] = 1;
					vSfStack.push_back(edge.to);
				}
			}
		}
		while (!vSfStack.empty())
		{
			const int cur = vSfStack.back();
			vSfStack.pop_back();
			for (const auto& edge : adj[size_t(cur)])
			{
				if (edge.to < 0 || edge.to >= int(entities.size()) || edge.sKey != "ontrigger")
					continue;
				if (entityObstacle[size_t(edge.to)] >= 0)
					fRecordSetupObstacle(edge);
				else if (edge.sInput == "trigger" && fIsEnabledRelay(edge.to) && !vSetupFinish[size_t(edge.to)])
				{
					vSetupFinish[size_t(edge.to)] = 1;
					vSfStack.push_back(edge.to);
				}
			}
		}
		for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
		{
			auto& ob = m_vScriptObstacles[oi];
			if (!ob.m_bDoor && ob.m_bCanDisable && !vHasAnyEnableOrToggle[oi]
				&& (vSetupDirectDisable[oi] || (vSetupHide[oi] && vSetupDisableCol[oi])))
				ob.m_iEventDisableMask = kNavMapEventSetup;
		}
	}

	auto fIsTriggerClass = [](const std::string& sClass)
	{
		return sClass.starts_with("trigger_") || sClass == "func_button" || sClass == "func_rot_button";
	};
	auto fExtractTriggerBoxCorners = [](const model_t* pModel, const Vector& lo, const Vector& hi,
		std::array<Vector, 8>& aLocalCorners) -> bool
	{
		for (int c = 0; c < 8; ++c)
			aLocalCorners[size_t(c)] = { (c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y, (c & 4) ? hi.z : lo.z };
		if (!pModel || pModel->type != mod_brush || pModel->brush.nummodelsurfaces != 6)
			return false;
		const auto& brush = pModel->brush;
		const worldbrushdata_t* pShared = brush.pShared;
		if (!pShared || !pShared->surfaces2 || pShared->numsurfaces <= 0
			|| brush.firstmodelsurface < 0 || brush.firstmodelsurface > pShared->numsurfaces
			|| brush.nummodelsurfaces > pShared->numsurfaces - brush.firstmodelsurface)
			return false;
		const cplane_t* aPlanes[6] = {};
		for (int i = 0; i < 6; ++i)
		{
			const msurface2_t& surf = pShared->surfaces2[brush.firstmodelsurface + i];
			const cplane_t* pPlane = surf.plane;
			if (!pPlane)
				return false;
			const Vector& n = pPlane->normal;
			if (!std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z))
				return false;
			aPlanes[i] = pPlane;
		}
		int iSeen[3][2] = {};
		bool bAxisAligned = true;
		for (int i = 0; i < 6 && bAxisAligned; ++i)
		{
			const Vector& n = aPlanes[i]->normal;
			int iAxis = -1;
			for (int axis = 0; axis < 3; ++axis)
				if (std::fabs(n[axis]) > 0.999f)
				{
					iAxis = axis;
					break;
				}
			if (iAxis < 0)
			{
				bAxisAligned = false;
				break;
			}
			for (int axis = 0; axis < 3; ++axis)
				if (axis != iAxis && std::fabs(n[axis]) > 0.01f)
				{
					bAxisAligned = false;
					break;
				}
			if (!bAxisAligned)
				break;
			const int iSign = n[iAxis] < 0.f ? 1 : 0;
			if (iSeen[iAxis][iSign])
			{
				bAxisAligned = false;
				break;
			}
			iSeen[iAxis][iSign] = 1;
		}
		if (bAxisAligned)
		{
			for (int axis = 0; axis < 3; ++axis)
				if (!iSeen[axis][0] || !iSeen[axis][1])
				{
					bAxisAligned = false;
					break;
				}
		}
		if (bAxisAligned)
			return true;

		// Rotated upright 6-face box: solve exact 8 OBB corners from the 3 plane pairs.
		std::vector<const cplane_t*> vZ, vH;
		vZ.reserve(2);
		vH.reserve(4);
		for (int i = 0; i < 6; ++i)
		{
			const cplane_t* pPlane = aPlanes[i];
			if (!std::isfinite(pPlane->dist))
				return false;
			const Vector& n = pPlane->normal;
			if (std::fabs(n.z) > 0.999f && std::fabs(n.x) <= 0.01f && std::fabs(n.y) <= 0.01f)
				vZ.push_back(pPlane);
			else if (std::fabs(n.z) < 0.01f && (n.x * n.x + n.y * n.y) > 0.98f)
				vH.push_back(pPlane);
			else
				return false;
		}
		if (vZ.size() != 2 || vH.size() != 4)
			return false;
		auto fDot2D = [](const cplane_t* a, const cplane_t* b) -> double
		{
			return double(a->normal.x) * double(b->normal.x) + double(a->normal.y) * double(b->normal.y);
		};
		std::vector<const cplane_t*> vG0, vG1;
		vG0.push_back(vH[0]);
		for (size_t i = 1; i < 4; ++i)
		{
			if (std::fabs(fDot2D(vH[i], vH[0])) > 0.98)
				vG0.push_back(vH[i]);
			else
				vG1.push_back(vH[i]);
		}
		if (vG0.size() != 2 || vG1.size() != 2)
			return false;
		if (std::fabs(fDot2D(vG1[0], vG1[1])) <= 0.98 || std::fabs(fDot2D(vG0[0], vG1[0])) >= 0.25)
			return false;
		auto fSolveTriple = [](const cplane_t* p0, const cplane_t* p1, const cplane_t* p2, Vector& vOut) -> bool
		{
			const double a1 = p0->normal.x, b1 = p0->normal.y, c1 = p0->normal.z, d1 = p0->dist;
			const double a2 = p1->normal.x, b2 = p1->normal.y, c2 = p1->normal.z, d2 = p1->dist;
			const double a3 = p2->normal.x, b3 = p2->normal.y, c3 = p2->normal.z, d3 = p2->dist;
			const double m00 = b2 * c3 - b3 * c2;
			const double m01 = a2 * c3 - a3 * c2;
			const double m02 = a2 * b3 - a3 * b2;
			const double det = a1 * m00 - b1 * m01 + c1 * m02;
			if (!std::isfinite(det) || std::fabs(det) < 1e-4)
				return false;
			const double x = (d1 * m00 - b1 * (d2 * c3 - d3 * c2) + c1 * (d2 * b3 - d3 * b2)) / det;
			const double y = (a1 * (d2 * c3 - d3 * c2) - d1 * m01 + c1 * (a2 * d3 - a3 * d2)) / det;
			const double z = (a1 * (b2 * d3 - b3 * d2) - b1 * (a2 * d3 - a3 * d2) + d1 * m02) / det;
			if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
				return false;
			vOut = { float(x), float(y), float(z) };
			return true;
		};
		std::array<Vector, 8> aSolved{};
		Vector sMin = { FLT_MAX, FLT_MAX, FLT_MAX }, sMax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		for (int iz = 0; iz < 2; ++iz)
			for (int ib = 0; ib < 2; ++ib)
				for (int ia = 0; ia < 2; ++ia)
				{
					Vector pt{};
					if (!fSolveTriple(vZ[size_t(iz)], vG0[size_t(ia)], vG1[size_t(ib)], pt))
						return false;
					aSolved[size_t((iz << 2) | (ib << 1) | ia)] = pt;
					sMin.x = std::min(sMin.x, pt.x); sMin.y = std::min(sMin.y, pt.y); sMin.z = std::min(sMin.z, pt.z);
					sMax.x = std::max(sMax.x, pt.x); sMax.y = std::max(sMax.y, pt.y); sMax.z = std::max(sMax.z, pt.z);
				}
		if ((aSolved[1] - aSolved[0]).Length() < 4.f
			|| (aSolved[2] - aSolved[0]).Length() < 4.f
			|| (aSolved[4] - aSolved[0]).Length() < 4.f)
			return false;
		for (int k = 0; k < 3; ++k)
		{
			if (sMax[k] - sMin[k] < 4.f
				|| std::fabs(sMin[k] - lo[k]) > 4.f
				|| std::fabs(sMax[k] - hi[k]) > 4.f)
				return false;
		}
		aLocalCorners = aSolved;
		return true;
	};
	auto fFilterConditions = [&](const std::string& sFilter,
		std::vector<std::pair<int, bool>>& vOut) -> bool
	{
		if (sFilter.empty())
			return true;
		const auto itFilter = teamFilters.find(sFilter);
		if (itFilter == teamFilters.end() || itFilter->second.m_iControlPoint == -2)
			return false;
		const auto& tFilter = itFilter->second;
		int iPacked = tFilter.m_iTeam;
		if (tFilter.m_iControlPoint >= 0)
			iPacked = -(((tFilter.m_iControlPoint + 1) << 2) | (tFilter.m_iTeam & 3));
		vOut.emplace_back(iPacked, tFilter.m_bNegated);
		return true;
	};
	for (int si = 0; si < int(entities.size()); ++si)
	{
		const IoEntity_t& e = entities[size_t(si)];
		if (!fIsTriggerClass(e.m_sClass) || e.m_vOutputs.empty() || e.m_sModel.empty() || e.m_sModel[0] != '*')
			continue;
		const model_t* pModel = I::ModelLoader ? I::ModelLoader->FindModel(e.m_sModel.c_str()) : nullptr;
		if (!pModel || !I::ModelInfoClient)
			continue;
		Vector lo{}, hi{};
		I::ModelInfoClient->GetModelBounds(pModel, lo, hi);
		if (!std::isfinite(lo.x) || !std::isfinite(lo.y) || !std::isfinite(lo.z)
			|| !std::isfinite(hi.x) || !std::isfinite(hi.y) || !std::isfinite(hi.z)
			|| hi.x - lo.x < 4.f || hi.y - lo.y < 4.f || hi.z - lo.z < 4.f)
			continue;
		matrix3x4 mat{};
		Math::AngleMatrix(e.m_vAngles, mat, true);
		mat[0][3] = e.m_vOrigin.x; mat[1][3] = e.m_vOrigin.y; mat[2][3] = e.m_vOrigin.z;
		std::array<Vector, 8> aLocalCorners{};
		ScriptTrigger_t trig;
		trig.m_bBoxModel = fExtractTriggerBoxCorners(pModel, lo, hi, aLocalCorners);
		Vector mins = { FLT_MAX, FLT_MAX, FLT_MAX }, maxs = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		for (int c = 0; c < 8; ++c)
		{
			const Vector& local = aLocalCorners[size_t(c)];
			const Vector p = {
				mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
				mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
				mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
			};
			if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			{
				mins = maxs;
				break;
			}
			trig.m_vFootprint[size_t(c)] = p;
			mins.x = std::min(mins.x, p.x); mins.y = std::min(mins.y, p.y); mins.z = std::min(mins.z, p.z);
			maxs.x = std::max(maxs.x, p.x); maxs.y = std::max(maxs.y, p.y); maxs.z = std::max(maxs.z, p.z);
		}
		if (!std::isfinite(mins.x) || !std::isfinite(mins.y) || !std::isfinite(mins.z)
			|| !std::isfinite(maxs.x) || !std::isfinite(maxs.y) || !std::isfinite(maxs.z)
			|| maxs.x - mins.x < 4.f || maxs.y - mins.y < 4.f || maxs.z - mins.z < 4.f)
			continue;
		trig.m_vMins = mins; trig.m_vMaxs = maxs;
		// Buttons and other trigger classes remain notification dependencies, not proven walk-in openers.
		trig.m_bCanActivate = e.m_sClass == "trigger_multiple" || e.m_sClass == "trigger_once";
		const bool bStartDisabled = !e.m_sStartDisabled.empty() && std::atoi(e.m_sStartDisabled.c_str()) != 0;
		trig.m_bInitiallyDisabled = bStartDisabled;
		trig.m_iEventEnableMask = entityEventEnableMask[size_t(si)];
		if (bStartDisabled && trig.m_iEventEnableMask == 0)
			trig.m_bCanActivate = false;
		if (e.m_sClass.starts_with("trigger_"))
		{
			const int iFlags = std::atoi(e.m_sSpawnFlags.c_str());
			if ((iFlags & (0x01 | 0x40 | 0x200)) == 0 || (iFlags & 0x20) != 0)
				trig.m_bCanActivate = false;
		}
		std::vector<std::pair<int, bool>> baseFilters;
		if (!fFilterConditions(e.m_sFilter, baseFilters))
		{
			trig.m_iTeam = -1;
			trig.m_bCanActivate = false;
		}
		else if (!baseFilters.empty())
		{
			trig.m_iTeam = baseFilters[0].first;
			trig.m_bTeamNegated = baseFilters[0].second;
		}
		// Full notification graph: wake all reachable obstacles regardless of
		// whether a particular output is an opening input.
		{
			std::vector<uint8_t> seen(entities.size(), 0);
			std::vector<int> stack;
			for (const auto& edge : adj[size_t(si)])
				if (edge.to >= 0 && edge.to < int(entities.size()) && edge.to != si && !seen[size_t(edge.to)])
				{
					seen[size_t(edge.to)] = 1;
					stack.push_back(edge.to);
				}
			while (!stack.empty())
			{
				const int cur = stack.back();
				stack.pop_back();
				if (entityObstacle[size_t(cur)] >= 0)
					trig.m_vObstacles.push_back(entityObstacle[size_t(cur)]);
				for (const auto& edge : adj[size_t(cur)])
					if (edge.to >= 0 && edge.to < int(entities.size()) && !seen[size_t(edge.to)])
					{
						seen[size_t(edge.to)] = 1;
						stack.push_back(edge.to);
					}
			}
			std::sort(trig.m_vObstacles.begin(), trig.m_vObstacles.end());
			trig.m_vObstacles.erase(std::unique(trig.m_vObstacles.begin(), trig.m_vObstacles.end()), trig.m_vObstacles.end());
		}
		if (!trig.m_bCanActivate || trig.m_vObstacles.empty())
		{
			m_vScriptTriggers.push_back(std::move(trig));
			continue;
		}
		struct Grant_t
		{
			std::vector<std::pair<int, bool>> filters;
			std::vector<int> obstacles;
		};
		std::vector<Grant_t> grants;
		auto fAddGrant = [&](const std::vector<std::pair<int, bool>>& filters, int obs)
		{
			auto it = std::find_if(grants.begin(), grants.end(), [&](const Grant_t& g) { return g.filters == filters; });
			if (it == grants.end())
			{
				grants.push_back({ filters, { obs } });
			}
			else if (std::find(it->obstacles.begin(), it->obstacles.end(), obs) == it->obstacles.end())
				it->obstacles.push_back(obs);
		};
		auto fRelayConditions = [&](int iEntity, std::vector<std::pair<int, bool>>& filters) -> bool
		{
			const IoEntity_t& relay = entities[size_t(iEntity)];
			if (relay.m_sClass != "logic_relay")
				return false;
			if (!relay.m_sStartDisabled.empty() && std::atoi(relay.m_sStartDisabled.c_str()) != 0)
				return false;
			return fFilterConditions(relay.m_sFilter, filters);
		};
		std::function<void(int, bool, std::vector<int>&, std::vector<std::pair<int, bool>>&, int)> fVisitOpen;
		fVisitOpen = [&](int iEntity, bool bTriggerSource, std::vector<int>& path,
			std::vector<std::pair<int, bool>>& filters, int iDepth)
		{
			if (iDepth > 16 || path.size() > 16)
				return;
			const IoEntity_t& src = entities[size_t(iEntity)];
			for (const auto& out : src.m_vOutputs)
			{
				if (bTriggerSource)
				{
					if (!out.m_bApproach)
						continue;
				}
				else if (out.m_sKey != "ontrigger")
					continue;
				std::vector<int> targets;
				fResolveTargets(out.m_sTarget, targets);
				for (const int to : targets)
				{
					if (to < 0 || to >= int(entities.size()) || to == iEntity)
						continue;
					if (std::find(path.begin(), path.end(), to) != path.end())
						continue;
					const int obs = entityObstacle[size_t(to)];
					if (obs >= 0)
					{
						if (out.m_bOpens)
							fAddGrant(filters, obs);
						continue;
					}
					const IoEntity_t& target = entities[size_t(to)];
					if (target.m_sClass != "logic_relay")
						continue;
					if (out.m_sInput != "trigger" && out.m_sInput != "toggle")
						continue;
					std::vector<std::pair<int, bool>> nextFilters = filters;
					if (!fRelayConditions(to, nextFilters))
						continue;
					path.push_back(to);
					fVisitOpen(to, false, path, nextFilters, iDepth + 1);
					path.pop_back();
				}
			}
		};
		{
			std::vector<int> path{ si };
			std::vector<std::pair<int, bool>> filters = baseFilters;
			fVisitOpen(si, true, path, filters, 0);
		}
		if (grants.empty())
		{
			m_vScriptTriggers.push_back(std::move(trig));
			continue;
		}
		for (auto& grant : grants)
		{
			ScriptTrigger_t instance = trig;
			instance.m_vTeamFilters = std::move(grant.filters);
			instance.m_vOpenObstacles = std::move(grant.obstacles);
			std::sort(instance.m_vOpenObstacles.begin(), instance.m_vOpenObstacles.end());
			instance.m_vOpenObstacles.erase(std::unique(instance.m_vOpenObstacles.begin(), instance.m_vOpenObstacles.end()),
				instance.m_vOpenObstacles.end());
			m_vScriptTriggers.push_back(std::move(instance));
		}
	}
	m_doorAccess.assign(m_doorways.size(), {});
	m_uDoorRegistryCount = uint32_t(m_doorways.size());
	++m_uDoorPolicyRevision;
	for (auto& door : m_doorways)
		for (uint32_t i = 0; i < m_vScriptTriggers.size(); ++i)
		{
			const auto& t = m_vScriptTriggers[i];
			if (std::find(t.m_vOpenObstacles.begin(), t.m_vOpenObstacles.end(), int(door.obstacle)) != t.m_vOpenObstacles.end())
				door.openers.push_back({ i, t.m_vFootprint });
		}
}

bool CNavEngineV2::IsMoveLinearEntity(CBaseEntity* pEntity) const
{
	if (!pEntity || m_vMoveLinearModels.empty() || !I::ModelInfoClient)
		return false;
	const model_t* pModel = pEntity->GetModel();
	if (!pModel)
		return false;
	// Brush movers have no CFuncMoveLinear client class; match the inline model
	// name against func_movelinear entities parsed from the map entity lump.
	const char* szModel = I::ModelInfoClient->GetModelName(pModel);
	// Inline brush models start with '*'; reject props without allocating.
	return szModel && szModel[0] == '*' && std::find(m_vMoveLinearModels.begin(), m_vMoveLinearModels.end(), szModel) != m_vMoveLinearModels.end();
}

// Included routing definitions also report live door clearance for diagnostics.
namespace
{
	// Process-lifetime storage: lifecycle callbacks can also run on the listen-server job.
	static_assert(std::atomic<uint64_t>::is_always_lock_free);
	struct DoorLifecycleMailbox_t
	{
		std::array<std::atomic<uint64_t>, 4096> slots{};
		std::array<std::atomic<uint64_t>, 64> pending{};
		std::atomic<uint64_t> summary{};
	} g_doorLifecycle;
	int g_doorProbeCalls = 0;
	int g_doorProbePass = 0;
}

void CNavEngineV2::RegisterDoorLifecycle(int index, uint32_t handle)
{
	if (index > 0 && index < 4096)
		g_doorLifecycle.slots[index].store(handle, std::memory_order_release);
}

void CNavEngineV2::ResetDoorLifecycle()
{
	// Existing quiescent map teardown owns reset; callbacks never replace identities.
	for (auto& slot : g_doorLifecycle.slots) slot.store(0, std::memory_order_release);
	for (auto& word : g_doorLifecycle.pending) word.store(0, std::memory_order_release);
	g_doorLifecycle.summary.store(0, std::memory_order_release);
	m_aReleasedDoorHandles.fill(0);
	g_doorProbeCalls = 0;
	g_doorProbePass = 0;
}

void CNavEngineV2::PublishDoorLifecycle(int index, uint32_t handle, uint64_t flag)
{
	if (G::Unload || index <= 0 || index >= 4096 || !handle) return;
	flag &= kDoorLifecycleWake | kDoorLifecycleRemoved | kDoorLifecycleReleased;
	if (!flag) return;
	auto& slot = g_doorLifecycle.slots[index];
	uint64_t observed = slot.load(std::memory_order_acquire);
	do
	{
		if (uint32_t(observed) != handle) return;
	} while (!slot.compare_exchange_weak(observed, observed | flag, std::memory_order_acq_rel, std::memory_order_acquire));
	const unsigned word = unsigned(index) >> 6;
	g_doorLifecycle.pending[word].fetch_or(1ull << (index & 63), std::memory_order_release);
	g_doorLifecycle.summary.fetch_or(1ull << word, std::memory_order_release);
}

void CNavEngineV2::QueueScriptObstacle(int iObstacle, bool bForce)
{
	if (iObstacle < 0 || size_t(iObstacle) >= m_vScriptObstacles.size())
		return;
	auto& ob = m_vScriptObstacles[size_t(iObstacle)];
	if (bForce)
		ob.m_bForced = true;
	ob.m_bDirty = true;
	if (iObstacle < 4096 && !m_aScriptPending[size_t(iObstacle)])
	{
		if (iObstacle < 4096) m_aScriptPending[size_t(iObstacle)] = 1;
		m_vScriptPending.push_back(iObstacle);
	}
}

void CNavEngineV2::ConsumeDoorLifecycle()
{
	uint64_t words = g_doorLifecycle.summary.exchange(0, std::memory_order_acq_rel);
	while (words)
	{
		const unsigned word = std::countr_zero(words);
		words &= words - 1;
		uint64_t indices = g_doorLifecycle.pending[word].exchange(0, std::memory_order_acq_rel);
		while (indices)
		{
			const int index = int(word * 64 + std::countr_zero(indices));
			indices &= indices - 1;
			auto& slot = g_doorLifecycle.slots[index];
			uint64_t observed = slot.load(std::memory_order_acquire);
			const uint64_t flags = observed & (kDoorLifecycleWake | kDoorLifecycleRemoved | kDoorLifecycleReleased);
			if (!flags) continue;
			const auto it = m_mScriptEntToObstacle.find(index);
			if (it != m_mScriptEntToObstacle.end() && it->second >= 0 && size_t(it->second) < m_vScriptObstacles.size())
			{
				auto& ob = m_vScriptObstacles[size_t(it->second)];
				if (ob.m_bDoor && ob.m_iEntIndex == index && ob.m_uEntHandle == uint32_t(observed))
				{
					m_doorPolicyDirty = true;
					QueueScriptObstacle(it->second, true);
					m_bCutsDirty = true;
					if (flags & kDoorLifecycleRemoved)
					{
						++m_uDoorLifecycleRemovals;
						m_aReleasedDoorHandles[index] = ob.m_uEntHandle;
						if (g_scriptMailbox.watched[size_t(index)].load(std::memory_order_acquire) == ob.m_uEntHandle)
							g_scriptMailbox.watched[size_t(index)].store(0, std::memory_order_release);
						m_mScriptEntToObstacle.erase(it);
						ob.m_iEntIndex = 0;
						ob.m_uEntHandle = 0;
						ob.m_bHasLastPose = ob.m_bHasTop = false;
						m_bScriptObstaclesNeedMatch = true;
					}
					else if (flags & kDoorLifecycleWake)
						++m_uDoorLifecycleWakes;
				}
			}
			if ((flags & kDoorLifecycleReleased) && m_aReleasedDoorHandles[index] == uint32_t(observed))
			{
				// Release has returned: a full update may now recreate this exact serial.
				++m_uDoorLifecycleReleases;
				m_aReleasedDoorHandles[index] = 0;
				RegisterDoorLifecycle(index, 0);
				m_bScriptObstaclesNeedMatch = true;
				m_bCutsDirty = true;
			}
			// Keep REMOVED/identity until completion so the post-Release publisher can match.
			const uint64_t clearFlags = (flags & kDoorLifecycleReleased) ? flags : (flags & kDoorLifecycleWake);
			// A newer producer owns its flags and republishes pending/summary. Never retry clearing.
			slot.compare_exchange_strong(observed, observed & ~clearFlags, std::memory_order_acq_rel, std::memory_order_acquire);
		}
	}
}

void CNavEngineV2::PublishAttachedLifecycle(int index, uint32_t handle)
{
	if (G::Unload || index <= 0 || index >= 4096 || !handle)
		return;
	// Lifecycle discovery/reconciliation runs for the current occupant of the
	// index even when it is unwatched, so dormancy, creation and serial reuse
	// cannot strand stationary surfaces without periodic enumeration.
	NavV2MarkMailboxBits(g_attachedMailbox.discoverBits, g_attachedMailbox.discoverSummary, index);
	NavV2MarkMailboxBits(g_dynamicMailbox.discoverBits, g_dynamicMailbox.discoverSummary, index);
	NavV2MarkMailboxBits(g_scriptMailbox.discoverBits, g_scriptMailbox.discoverSummary, index);
}

// Transform/collision/network hooks reject unwatched entities with one bitset check.
void CNavEngineV2::NotifyEntityChanged(CBaseEntity* pEntity, bool bForce)
{
	if (!pEntity || G::Unload)
		return;
	const int iIndex = pEntity->entindex();
	if (iIndex <= 0 || iIndex >= 4096)
		return;
	const uint32_t uHandle = uint32_t(pEntity->GetRefEHandle().ToInt());
	if (!uHandle)
		return;
	if (pEntity->GetClassID() == ETFClassID::CFuncTrackTrain)
	{
		const uint32_t uWatched = g_attachedMailbox.watched[size_t(iIndex)].load(std::memory_order_acquire);
		if (uWatched == uHandle)
		{
			NavV2MarkMailboxBits(g_attachedMailbox.dirtyBits, g_attachedMailbox.dirtySummary, iIndex);
			if (bForce)
				NavV2MarkMailboxBits(g_attachedMailbox.rebuildBits, g_attachedMailbox.rebuildSummary, iIndex);
			g_attachedMailbox.notifyCount.fetch_add(1, std::memory_order_relaxed);
		}
		else
			NavV2MarkMailboxBits(g_attachedMailbox.discoverBits, g_attachedMailbox.discoverSummary, iIndex);
	}
	if (pEntity->IsPlayer())
		return;
	if (g_dynamicMailbox.watched[size_t(iIndex)].load(std::memory_order_acquire) == uHandle)
	{
		NavV2MarkMailboxBits(g_dynamicMailbox.dirtyBits, g_dynamicMailbox.dirtySummary, iIndex);
		if (bForce)
			NavV2MarkMailboxBits(g_dynamicMailbox.rebuildBits, g_dynamicMailbox.rebuildSummary, iIndex);
		g_dynamicMailbox.notifyCount.fetch_add(1, std::memory_order_relaxed);
	}
	else if (bForce)
		NavV2MarkMailboxBits(g_dynamicMailbox.discoverBits, g_dynamicMailbox.discoverSummary, iIndex);
	if (g_scriptMailbox.watched[size_t(iIndex)].load(std::memory_order_acquire) == uHandle)
	{
		NavV2MarkMailboxBits(g_scriptMailbox.dirtyBits, g_scriptMailbox.dirtySummary, iIndex);
		if (bForce)
			NavV2MarkMailboxBits(g_scriptMailbox.rebuildBits, g_scriptMailbox.rebuildSummary, iIndex);
		g_scriptMailbox.notifyCount.fetch_add(1, std::memory_order_relaxed);
	}
	else if (bForce)
		NavV2MarkMailboxBits(g_scriptMailbox.discoverBits, g_scriptMailbox.discoverSummary, iIndex);
}

void CNavEngineV2::NotifyMapEvent(uint8_t eventMask)
{
	if (!eventMask)
		return;
	m_doorPolicyDirty = true;
	m_bCutsDirty = true;
	m_iPendingMapEventMask |= eventMask;
	const bool bRoundReset = (eventMask & kNavMapEventRound) != 0 && (eventMask & kNavMapEventSetup) == 0;
	if (bRoundReset)
	{
		m_iFiredMapEventMask = kNavMapEventRound;
		for (auto& ob : m_vScriptObstacles)
		{
			if (!ob.m_bDoor)
			{
				ob.m_bActiveCut = false;
				ob.m_vActiveSubCuts.clear();
				ob.m_bHasTop = false;
				ob.m_bHasLastPose = false;
				ob.m_bHasLastWorldBounds = false;
				continue;
			}
			ob.m_bEventOpened = false;
			ob.m_iRuntimeLockState = 0;
		}
	}
	else
		m_iFiredMapEventMask |= eventMask;
	m_nextCutTick = 0;
	if (eventMask & (kNavMapEventRound | kNavMapEventSetup))
		m_bScriptObstaclesNeedMatch = true;
	const uint8_t uLockEventMask = uint8_t(((eventMask & kNavMapEventSetup) ? (eventMask & ~kNavMapEventRound) : eventMask) & ~kNavMapEventPayload);
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		auto& ob = m_vScriptObstacles[oi];
		if (!ob.m_bDoor)
			continue;
		bool bQueue = (ob.m_iEventOpenMask & eventMask) != 0 || ob.m_bEventOpened;
		const bool bUnlockHit = (ob.m_iEventUnlockMask & uLockEventMask) != 0;
		const bool bLockHit = (ob.m_iEventLockMask & uLockEventMask) != 0;
		if (bUnlockHit && !bLockHit)
		{
			if (ob.m_iRuntimeLockState != -1)
				bQueue = true;
			ob.m_iRuntimeLockState = -1;
		}
		else if (bLockHit && !bUnlockHit)
		{
			if (ob.m_iRuntimeLockState != 1 || ob.m_bEventOpened)
				bQueue = true;
			ob.m_iRuntimeLockState = 1;
			ob.m_bEventOpened = false;
		}
		if (bQueue)
			QueueScriptObstacle(int(oi), true);
	}
}

namespace
{
	RecvVarProxyFn g_oldOriginProxy = nullptr;
	RecvVarProxyFn g_oldAnglesProxy = nullptr;
	RecvVarProxyFn g_oldMinsProxy = nullptr;
	RecvVarProxyFn g_oldMaxsProxy = nullptr;
	RecvVarProxyFn g_oldSolidTypeProxy = nullptr;
	RecvVarProxyFn g_oldSolidFlagsProxy = nullptr;
	RecvVarProxyFn g_oldCollisionGroupProxy = nullptr;
	RecvVarProxyFn g_oldModelIndexProxy = nullptr;
	RecvVarProxyFn g_oldMoveParentProxy = nullptr;
	RecvVarProxyFn g_oldTeamProxy = nullptr;
	std::atomic<bool> g_bProxyHooksInstalled{ false };
	struct NavV2ProxyRestore_t
	{
		RecvProp* m_pProp = nullptr;
		RecvVarProxyFn m_Old = nullptr;
		RecvVarProxyFn m_New = nullptr;
	};
	std::vector<NavV2ProxyRestore_t> g_vProxyRestores;

	#define NAV_V2_PROXY_WRAPPER(NAME, OLD, FORCE) \
	void NAME(const CRecvProxyData* pData, void* pStruct, void* pOut) \
	{ \
		TRACK_HOOK; \
		if (OLD) OLD(pData, pStruct, pOut); \
		if (pStruct && !G::Unload) \
			F::NavEngineV2.NotifyEntityChanged(reinterpret_cast<CBaseEntity*>(pStruct), FORCE); \
	}
	NAV_V2_PROXY_WRAPPER(NavV2ProxyOrigin, g_oldOriginProxy, false)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyAngles, g_oldAnglesProxy, false)
	#define NAV_V2_COLLISION_PROXY_WRAPPER(NAME, OLD) \
	void NAME(const CRecvProxyData* pData, void* pStruct, void* pOut) \
	{ \
		TRACK_HOOK; \
		if (OLD) OLD(pData, pStruct, pOut); \
		if (pStruct && !G::Unload) \
		{ \
			auto* pCollision = reinterpret_cast<CCollisionProperty*>(pStruct); \
			if (pCollision->m_pOuter) \
				F::NavEngineV2.NotifyEntityChanged(pCollision->m_pOuter, true); \
		} \
	}
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxyMins, g_oldMinsProxy)
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxyMaxs, g_oldMaxsProxy)
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxySolidType, g_oldSolidTypeProxy)
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxySolidFlags, g_oldSolidFlagsProxy)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyCollisionGroup, g_oldCollisionGroupProxy, true)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyModelIndex, g_oldModelIndexProxy, true)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyMoveParent, g_oldMoveParentProxy, true)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyTeam, g_oldTeamProxy, true)
}

void CNavEngineV2::InstallEntityProxyHooks()
{
	bool bExpected = false;
	if (!g_bProxyHooksInstalled.compare_exchange_strong(bExpected, true, std::memory_order_acq_rel))
		return;
	if (!I::Client)
	{
		g_bProxyHooksInstalled.store(false, std::memory_order_release);
		return;
	}
	RecvTable* pTable = nullptr;
	for (ClientClass* pClass = I::Client->GetAllClasses(); pClass; pClass = pClass->m_pNext)
	{
		if (pClass->m_pRecvTable && pClass->m_pNetworkName && std::strcmp(pClass->m_pNetworkName, "CBaseEntity") == 0)
		{
			pTable = pClass->m_pRecvTable;
			break;
		}
	}
	if (!pTable)
	{
		g_bProxyHooksInstalled.store(false, std::memory_order_release);
		return;
	}
	std::function<RecvProp*(RecvTable*, const char*)> fFindProp = [&](RecvTable* tbl, const char* szName) -> RecvProp*
	{
		if (!tbl)
			return nullptr;
		for (int i = 0; i < tbl->GetNumProps(); ++i)
		{
			RecvProp* pProp = tbl->GetProp(i);
			if (!pProp)
				continue;
			if (pProp->m_pVarName && std::strcmp(pProp->m_pVarName, szName) == 0)
				return pProp;
			if (RecvTable* pChild = pProp->GetDataTable())
				if (RecvProp* pFound = fFindProp(pChild, szName))
					return pFound;
		}
		return nullptr;
	};
	auto fPatch = [&](const char* szName, RecvVarProxyFn fn, RecvVarProxyFn& oldFn)
	{
		RecvProp* pProp = fFindProp(pTable, szName);
		if (!pProp)
			return;
		oldFn = pProp->GetProxyFn();
		g_vProxyRestores.push_back({ pProp, oldFn, fn });
		pProp->SetProxyFn(fn);
	};
	fPatch("m_vecOrigin", &NavV2ProxyOrigin, g_oldOriginProxy);
	fPatch("m_angRotation", &NavV2ProxyAngles, g_oldAnglesProxy);
	fPatch("m_vecMins", &NavV2ProxyMins, g_oldMinsProxy);
	fPatch("m_vecMaxs", &NavV2ProxyMaxs, g_oldMaxsProxy);
	fPatch("m_nSolidType", &NavV2ProxySolidType, g_oldSolidTypeProxy);
	fPatch("m_usSolidFlags", &NavV2ProxySolidFlags, g_oldSolidFlagsProxy);
	fPatch("m_CollisionGroup", &NavV2ProxyCollisionGroup, g_oldCollisionGroupProxy);
	fPatch("m_nModelIndex", &NavV2ProxyModelIndex, g_oldModelIndexProxy);
	fPatch("moveparent", &NavV2ProxyMoveParent, g_oldMoveParentProxy);
	fPatch("m_iTeamNum", &NavV2ProxyTeam, g_oldTeamProxy);
}

void CNavEngineV2::UninstallEntityProxyHooks()
{
	if (!g_bProxyHooksInstalled.exchange(false, std::memory_order_acq_rel))
		return;
	for (auto it = g_vProxyRestores.rbegin(); it != g_vProxyRestores.rend(); ++it)
	{
		if (it->m_pProp && it->m_pProp->GetProxyFn() == it->m_New)
			it->m_pProp->SetProxyFn(it->m_Old);
	}
	g_vProxyRestores.clear();
}

void CNavEngineV2::MatchScriptObstacles()
{
	m_bScriptObstaclesNeedMatch = false;
	if (m_vScriptObstacles.empty() || !I::ModelInfoClient)
		return;
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		auto& ob = m_vScriptObstacles[oi];
		if (ob.m_iEntIndex > 0)
			continue;
		int iBest = 0;
		uint32_t uBestHandle = 0;
		float flBestDist = FLT_MAX;
		const bool bBrush = !ob.m_sModel.empty() && ob.m_sModel[0] == '*';
		for (int i = 1; i < 4096; ++i)
		{
			const auto& cand = m_aEntityCandidates[size_t(i)];
			if (!cand.m_bValid || !cand.m_uHandle)
				continue;
			if (m_aReleasedDoorHandles[size_t(i)]) continue;
			if (m_mScriptEntToObstacle.contains(i))
				continue;
			CBaseEntity* pEnt = I::ClientEntityList
				? reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(i)) : nullptr;
			if (!pEnt || uint32_t(pEnt->GetRefEHandle().ToInt()) != cand.m_uHandle)
				continue;
			if (!pEnt->GetModel())
				continue;
			const uint32_t handle = cand.m_uHandle;
			if (ob.m_bDoor && !handle)
				continue;
			const char* szModel = I::ModelInfoClient->GetModelName(pEnt->GetModel());
			if (!szModel || ob.m_sModel != szModel)
				continue;
			if (bBrush)
			{
				iBest = i;
				uBestHandle = handle;
				break;
			}
			const float flDist = pEnt->GetAbsOrigin().DistToSqr(ob.m_vClosedOrigin);
			if (flDist < flBestDist)
			{
				flBestDist = flDist;
				iBest = i;
				uBestHandle = handle;
			}
		}
		if (iBest && (bBrush || flBestDist <= 256.f * 256.f))
		{
			ob.m_iEntIndex = iBest;
			if (ob.m_bDoor) m_doorPolicyDirty = true;
			ob.m_uEntHandle = uBestHandle;
			ob.m_bDirty = true;
			ob.m_bForced = true;
			ob.m_bHasLastPose = false;
			ob.m_iLastUpdateTick = 0;
			ob.m_iLastCheckTick = 0;
			m_mScriptEntToObstacle[iBest] = int(oi);
			if (ob.m_bDoor)
			{
				++m_uDoorRebinds;
				m_aReleasedDoorHandles[iBest] = 0;
				RegisterDoorLifecycle(iBest, uBestHandle);
			}
			if (iBest > 0 && iBest < 4096)
				g_scriptMailbox.watched[size_t(iBest)].store(uBestHandle, std::memory_order_release);
			if (ob.m_iEventMask & kNavMapEventPeriodic)
				QueueScriptObstacle(int(oi), true);
		}
	}
}

bool CNavEngineV2::ComputeClosedDoorPane(const ScriptObstacle_t& obstacle, CBaseEntity* pEnt, Pane_t& outPane) const
{
	if (!pEnt)
		return false;
	Vector lmins{}, lmaxs{};
	bool bHaveBounds = false;
	if (ICollideable* pCol = pEnt->GetCollideable())
	{
		const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			lmins = a; lmaxs = b;
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		lmins = pEnt->m_vecMins(); lmaxs = pEnt->m_vecMaxs();
		if (!(lmaxs.x > lmins.x + 0.05f && lmaxs.y > lmins.y + 0.05f && lmaxs.z > lmins.z + 0.05f))
			return false;
	}
	matrix3x4 mat{};
	Math::AngleMatrix(obstacle.m_vClosedAngles, mat, true);
	mat[0][3] = obstacle.m_vClosedOrigin.x;
	mat[1][3] = obstacle.m_vClosedOrigin.y;
	mat[2][3] = obstacle.m_vClosedOrigin.z;
	Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = {
			(c & 1) ? lmaxs.x : lmins.x,
			(c & 2) ? lmaxs.y : lmins.y,
			(c & 4) ? lmaxs.z : lmins.z
		};
		const Vector p = {
			mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
			mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
			mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
		};
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			return false;
		wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
		wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
	}
	outPane = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
	return true;
}

// Verify that a moving door leaf has physically vacated its closed volume or
// opened a full standing-hull gap beneath it. Partial movement alone is never
// sufficient proof that a player fits through the doorway.
static bool IsDoorLeafPhysicallyClear(const Vector& closedCutMins, const Vector& closedCutMaxs,
	const Vector& liveMin, const Vector& liveMax)
{
	const Vector cmin = { closedCutMins.x + 24.f, closedCutMins.y + 24.f, closedCutMins.z + 62.f };
	const Vector cmax = { closedCutMaxs.x - 24.f, closedCutMaxs.y - 24.f, closedCutMaxs.z };
	if (!std::isfinite(cmin.x) || !std::isfinite(cmin.y) || !std::isfinite(cmin.z)
		|| !std::isfinite(cmax.x) || !std::isfinite(cmax.y) || !std::isfinite(cmax.z)
		|| !std::isfinite(liveMin.x) || !std::isfinite(liveMin.y) || !std::isfinite(liveMin.z)
		|| !std::isfinite(liveMax.x) || !std::isfinite(liveMax.y) || !std::isfinite(liveMax.z))
		return false;
	if (!(cmax.x > cmin.x && cmax.y > cmin.y && cmax.z > cmin.z))
		return false;
	static constexpr float kExitEps = 2.f;
	auto fExitedAxis = [](float cLo, float cHi, float lLo, float lHi) -> bool
	{
		const float flExtent = cHi - cLo;
		// Source pads brush OBBs by +/-1hu (+2hu total) and Valve doors often
		// keep a 4-8hu lip when fully open. Allow up to 10.5hu residual overlap
		// on travel axes (>= 32hu), while keeping thin slab axes strict so a
		// stationary thin door never satisfies exit along its normal.
		const float flEps = flExtent >= 32.f ? 10.5f : std::min(kExitEps, flExtent * 0.25f);
		return lHi <= cLo + flEps || lLo >= cHi - flEps;
	};
	const bool bLeafExited = fExitedAxis(cmin.x, cmax.x, liveMin.x, liveMax.x)
		|| fExitedAxis(cmin.y, cmax.y, liveMin.y, liveMax.y)
		|| fExitedAxis(cmin.z, cmax.z, liveMin.z, liveMax.z);
	const bool bStandGapUnder = (cmax.z - cmin.z) >= TFGame::HULL_HEIGHT
		&& (liveMin.z - cmin.z) >= TFGame::HULL_HEIGHT;
	const float flDx = cmax.x - cmin.x;
	const float flDy = cmax.y - cmin.y;
	const bool bWideX = flDx >= flDy;
	const float flWidth = bWideX ? flDx : flDy;
	const float flThick = bWideX ? flDy : flDx;
	const float flLoGap = bWideX ? (liveMin.x - cmin.x) : (liveMin.y - cmin.y);
	const float flHiGap = bWideX ? (cmax.x - liveMax.x) : (cmax.y - liveMax.y);
	const float flSideGap = flLoGap > flHiGap ? flLoGap : flHiGap;
	const bool bHingeCleared = flWidth > flThick
		&& flSideGap >= (flWidth - flThick - kExitEps)
		&& flSideGap >= 50.f
		&& (cmax.z - cmin.z) >= TFGame::HULL_HEIGHT;
	return bLeafExited || bStandGapUnder || bHingeCleared;
}

bool CNavEngineV2::TriggerTeamMatches(const ScriptTrigger_t& trig, int iTeam) const
{
	auto fMatch = [&](int iTeamField, bool bNegated) -> bool
	{
		if (iTeamField < 0 && iTeamField != -1)
		{
			const int uPacked = -iTeamField;
			int iFilterTeam = uPacked & 3;
			const int iPoint = (uPacked >> 2) - 1;
			if (auto pResource = H::Entities.GetObjectiveResource())
			{
				const int iNumPoints = std::clamp(pResource->m_iNumControlPoints(), 0, 8);
				if (iPoint >= 0 && iPoint < iNumPoints)
				{
					const int iOwner = pResource->m_iOwner(iPoint);
					if (iOwner == TF_TEAM_RED || iOwner == TF_TEAM_BLUE)
						iFilterTeam = iOwner;
				}
			}
			if (iFilterTeam != TF_TEAM_RED && iFilterTeam != TF_TEAM_BLUE)
				return false;
			const bool bMatch = iTeam == iFilterTeam;
			return bNegated ? !bMatch : bMatch;
		}
		if (iTeamField < 0)
			return false;
		if (iTeamField == 0)
			return true;
		const bool bMatch = iTeam == iTeamField;
		return bNegated ? !bMatch : bMatch;
	};
	if (!trig.m_vTeamFilters.empty())
	{
		for (const auto& [iTeamField, bNegated] : trig.m_vTeamFilters)
			if (!fMatch(iTeamField, bNegated))
				return false;
		return true;
	}
	return fMatch(trig.m_iTeam, trig.m_bTeamNegated);
}

// Native TF2 team-owned doors block the opposite team even when momentarily
// open (e.g. an enemy spawn gate held open by its owner). If any usable
// trigger is unrestricted, or matches the local team, the door is not
// team-owned against us.
bool CNavEngineV2::IsTriggerActive(const ScriptTrigger_t& trig) const
{
	if (!trig.m_bCanActivate)
		return false;
	if (trig.m_bInitiallyDisabled && (trig.m_iEventEnableMask & m_iFiredMapEventMask) == 0)
		return false;
	return true;
}

bool CNavEngineV2::DoorBlockedByTeamOwner(const ScriptObstacle_t&, int iObstacle, int iTeam) const
{
	bool bRestrictedToOtherTeam = false;
	for (const auto& trig : m_vScriptTriggers)
	{
		if (!IsTriggerActive(trig))
			continue;
		if (std::find(trig.m_vOpenObstacles.begin(), trig.m_vOpenObstacles.end(), iObstacle) == trig.m_vOpenObstacles.end())
			continue;
		if (TriggerTeamMatches(trig, iTeam) && trig.m_iTeam == 0)
			return false;
		if (TriggerTeamMatches(trig, iTeam))
			return false;
		if (trig.m_iTeam != -1 || !trig.m_vTeamFilters.empty())
			bRestrictedToOtherTeam = true;
	}
	return bRestrictedToOtherTeam;
}

uint8_t CNavEngineV2::ClosedDoorOpenDirections(const ScriptObstacle_t& obstacle, int iObstacle, int iTeam) const
{
	if (!obstacle.m_bHasClosedPlane || obstacle.IsLocked())
		return 0;
	if (DoorBlockedByTeamOwner(obstacle, iObstacle, iTeam))
		return 0;
	if (obstacle.m_bEventOpened)
		return kNavV2DoorFromNegative | kNavV2DoorFromPositive;
	const Vector& vCenter = obstacle.m_vClosedCenter;
	const Vector& vNormal = obstacle.m_vClosedNormal;
	const float flNormal2 = vNormal.x * vNormal.x + vNormal.y * vNormal.y;
	if (!std::isfinite(flNormal2) || flNormal2 < 0.25f
		|| !std::isfinite(vCenter.x) || !std::isfinite(vCenter.y) || !std::isfinite(vCenter.z))
		return 0;
	uint8_t uDirections = 0;
	constexpr float kSideEps = 1.f;
	for (const auto& trig : m_vScriptTriggers)
	{
		if (!IsTriggerActive(trig) || !TriggerTeamMatches(trig, iTeam)
			|| std::find(trig.m_vOpenObstacles.begin(), trig.m_vOpenObstacles.end(), iObstacle) == trig.m_vOpenObstacles.end())
			continue;
		float flTrigLo = FLT_MAX, flTrigHi = -FLT_MAX;
		bool bValid = true;
		for (const auto& point : trig.m_vFootprint)
		{
			const float flSide = (point.x - vCenter.x) * vNormal.x + (point.y - vCenter.y) * vNormal.y;
			if (!std::isfinite(flSide) || !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
			{
				bValid = false;
				break;
			}
			flTrigLo = std::min(flTrigLo, flSide);
			flTrigHi = std::max(flTrigHi, flSide);
		}
		if (!bValid)
			continue;
		if (trig.m_bBoxModel)
		{
			if (flTrigLo < -kSideEps)
				uDirections |= kNavV2DoorFromNegative;
			if (flTrigHi > kSideEps)
				uDirections |= kNavV2DoorFromPositive;
		}
		else
		{
			// For non-box/compound trigger brushes the transformed bounds can
			// overstate occupancy. Only a side fully containing the bounds is
			// proven; a plane-crossing bound grants neither side.
			if (flTrigHi < -kSideEps)
				uDirections |= kNavV2DoorFromNegative;
			else if (flTrigLo > kSideEps)
				uDirections |= kNavV2DoorFromPositive;
		}
	}
	return uDirections;
}

bool CNavEngineV2::SetDoorAccess(size_t index, int team)
{
	if (index >= m_doorways.size())
		return false;
	const auto& door = m_doorways[index];
	const auto& ob = m_vScriptObstacles[door.obstacle];
	DoorAccess_t next;
	if (team == TF_TEAM_RED || team == TF_TEAM_BLUE)
	{
		next.directions = ClosedDoorOpenDirections(ob, int(door.obstacle), team);
		if (next.directions)
			for (const auto& opener : door.openers)
			{
				const auto& t = m_vScriptTriggers[opener.trigger];
				if (IsTriggerActive(t) && TriggerTeamMatches(t, team))
					next.triggers.push_back(opener.trigger);
			}
	}
	if (next == m_doorAccess[index]) return false;
	constexpr uint8_t kBothDirections = kNavV2DoorFromNegative | kNavV2DoorFromPositive;
	const bool bWasRestricted = m_doorAccess[index].directions != kBothDirections;
	const bool bIsRestricted = next.directions != kBothDirections;
	m_doorAccess[index] = std::move(next);
	++m_uDoorPolicyRevision;
	if (bWasRestricted != bIsRestricted)
		++m_uDoorTopologyRevision;
	return true;
}

// Consume door events before waiting for a cut worker. Workers never own permissions.
void CNavEngineV2::RefreshDoorAccess(CTFPlayer* local)
{
	// Lifecycle hooks and existing dirty wakes supply binding changes; never poll.
	if (!m_doorPolicyDirty || !local) return;
	m_doorPolicyDirty = false;
	const int team = local->m_iTeamNum();
	bool changed = false;
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		auto& ob = m_vScriptObstacles[oi];
		if (!ob.m_bDoor)
			continue;
		const uint8_t uDirections = (team == TF_TEAM_RED || team == TF_TEAM_BLUE)
			? ClosedDoorOpenDirections(ob, int(oi), team) : 0;
		if (ob.m_uOpenDirections != uDirections)
		{
			constexpr uint8_t kBothDirections = kNavV2DoorFromNegative | kNavV2DoorFromPositive;
			const bool bWasRestricted = ob.m_uOpenDirections != kBothDirections;
			const bool bIsRestricted = uDirections != kBothDirections;
			ob.m_uOpenDirections = uDirections;
			if (!ob.m_bSeparator)
			{
				++m_uDoorPolicyRevision;
				if (bWasRestricted != bIsRestricted)
					++m_uDoorTopologyRevision;
			}
			changed = true;
		}
		// Non-separators are sampled from the obstacle itself. Its last pose
		// check may have run before this event changed the direction mask.
		if (!ob.m_bSeparator)
			ApplyDoorCutPolicy(ob);
	}
	for (size_t i = 0; i < m_doorways.size(); ++i)
		changed |= SetDoorAccess(i, team);
	if (changed)
	{
		++m_revision;
		m_bCutsDirty = true;
		m_nextCutTick = 0;
	}
}

void CNavEngineV2::RevalidateScriptObstacle(ScriptObstacle_t& obstacle, int iObstacle, CBaseEntity* pEnt, CTFPlayer* pLocal, bool bForce)
{
	if (!pEnt || pEnt->IsDormant())
		return;
	const Vector vOrigin = pEnt->GetAbsOrigin();
	const Vector vAngles = pEnt->GetAbsAngles();
	if (!bForce && obstacle.m_bHasLastPose
		&& vOrigin.DistToSqr(obstacle.m_vLastOrigin) <= 0.01f
		&& vAngles.DistToSqr(obstacle.m_vLastAngles) <= 0.01f)
		return;
	obstacle.m_vLastOrigin = vOrigin;
	obstacle.m_vLastAngles = vAngles;
	obstacle.m_bHasLastPose = true;
	obstacle.m_bHasTop = false;
	obstacle.m_bHasLastWorldBounds = false;
	obstacle.m_vActiveSubCuts.clear();

	ICollideable* pCol = pEnt->GetCollideable();
	if (!obstacle.m_bDoor && (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER)))
	{
		obstacle.m_bActiveCut = false;
		return;
	}

	matrix3x4 mat{};
	Vector lmins{}, lmaxs{};
	bool bHaveBounds = false;
	if (pCol)
	{
		const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			lmins = a; lmaxs = b;
			std::memcpy(mat, &pCol->CollisionToWorldTransform(), sizeof(mat));
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		lmins = pEnt->m_vecMins(); lmaxs = pEnt->m_vecMaxs();
		if (!(lmaxs.x > lmins.x + 0.05f && lmaxs.y > lmins.y + 0.05f && lmaxs.z > lmins.z + 0.05f))
		{
			obstacle.m_bActiveCut = false;
			return;
		}
		Math::AngleMatrix(pEnt->GetAbsAngles(), mat, true);
		mat[0][3] = vOrigin.x; mat[1][3] = vOrigin.y; mat[2][3] = vOrigin.z;
	}
	auto fTransform = [&](const Vector& local)
	{
		return Vector{
			mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
			mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
			mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
		};
	};
	Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = {
			(c & 1) ? lmaxs.x : lmins.x,
			(c & 2) ? lmaxs.y : lmins.y,
			(c & 4) ? lmaxs.z : lmins.z
		};
		const Vector p = fTransform(local);
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
		{
			obstacle.m_bActiveCut = false;
			return;
		}
		wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
		wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
	}

	// Scripted non-door props can be huge animated/background models (e.g. a
	// rocket-flight prop whose model AABB spans the whole playable volume).
	// Their box cut would erase the map navmesh; only door brushes are allowed
	// to cut at that scale.
	if (!obstacle.m_bDoor)
	{
		const Vector propSize = lmaxs - lmins;
		const Vector worldSize = wmax - wmin;
		if (propSize.x > 2048.f || propSize.y > 2048.f || propSize.z > 2048.f
			|| worldSize.x > 2048.f || worldSize.y > 2048.f || worldSize.z > 2048.f)
		{
			obstacle.m_bActiveCut = false;
			return;
		}
		obstacle.m_vLastWorldMins = wmin;
		obstacle.m_vLastWorldMaxs = wmax;
		obstacle.m_bHasLastWorldBounds = true;
	}

	// Horizontal moving brush surfaces (retractable bridges, lowering control
	// point plates, moving platforms) are excluded from the permanent bake.
	// Publish their live top as a dynamic pad so they become traversable while
	// present; the pad activates only when it links to existing floor/pads.
	{
		const Vector size = lmaxs - lmins;
		if (mat[2][2] > 0.94f && size.x >= 48.f && size.y >= 48.f)
		{
			const float flInset = std::min(6.f, 0.15f * std::min(size.x, size.y));
			const float x0 = lmins.x + flInset, x1 = lmaxs.x - flInset;
			const float y0 = lmins.y + flInset, y1 = lmaxs.y - flInset;
			if (x1 - x0 >= 4.f && y1 - y0 >= 4.f)
			{
				const Vector localCorners[4] = {
					{ x0, y0, lmaxs.z }, { x1, y0, lmaxs.z },
					{ x1, y1, lmaxs.z }, { x0, y1, lmaxs.z }
				};
				Vector corners[4];
				bool bTopFinite = true;
				for (int c = 0; c < 4; ++c)
				{
					corners[c] = fTransform(localCorners[c]);
					if (!std::isfinite(corners[c].x) || !std::isfinite(corners[c].y) || !std::isfinite(corners[c].z))
						bTopFinite = false;
				}
				if (bTopFinite)
				{
					const float flTopZ = (corners[0].z + corners[1].z + corners[2].z + corners[3].z) * 0.25f;
					for (auto& c : corners)
						c.z = flTopZ;
					const Vector vCenter = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
					const Vector vProbeA = { vCenter.x, vCenter.y, flTopZ + 1.f };
					const Vector vProbeB = { vCenter.x, vCenter.y, flTopZ + 2.f };
					uint8_t uArea = 0;
					if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_HEIGHT))
						uArea = kNavV2AreaStand;
					else if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_DUCK_HEIGHT))
						uArea = kNavV2AreaCrouch;
					if (uArea)
					{
						double flArea = 0.0;
						for (int c = 0; c < 4; ++c)
							flArea += double(corners[c].x) * corners[(c + 1) % 4].y - double(corners[(c + 1) % 4].x) * corners[c].y;
						if (flArea < 0.0)
							std::reverse(std::begin(corners), std::end(corners));
						DynamicTop_t tTop;
						for (int c = 0; c < 4; ++c)
							tTop.m_vCorners[c] = corners[c];
						tTop.m_iArea = uArea;
						obstacle.m_tTop = tTop;
						obstacle.m_bHasTop = true;
					}
				}
			}
		}
	}

	bool bBlocking = false;
	if (obstacle.m_bDoor)
	{
		// Directional trigger permission is authoritative for touch-triggered doors.
		// Event-opened gates (setup/capture gates with no touch trigger) clear their
		// cut once the matching map event has fired AND the live brush has physically
		// moved out of its closed pose.
		if (!obstacle.m_bHasCutClosed && ComputeClosedDoorPane(obstacle, pEnt, obstacle.m_tCutClosed))
			obstacle.m_bHasCutClosed = true;
		const int iTeam = pLocal ? pLocal->m_iTeamNum() : m_iLocalTeam;
		const bool bTeamBlocked = DoorBlockedByTeamOwner(obstacle, iObstacle, iTeam);
		const bool bEventAllowed = (obstacle.m_iEventOpenMask & m_iFiredMapEventMask) != 0;
		const bool bMovedOpen = obstacle.m_bHasCutClosed
			&& IsDoorLeafPhysicallyClear(obstacle.m_tCutClosed.mins, obstacle.m_tCutClosed.maxs, wmin, wmax);
		const bool bNewEventOpened = bEventAllowed && bMovedOpen && !bTeamBlocked && !obstacle.IsLocked()
			&& (obstacle.m_bEventOpened || obstacle.m_uOpenDirections == 0);
		if (obstacle.m_bEventOpened != bNewEventOpened)
		{
			obstacle.m_bEventOpened = bNewEventOpened;
			m_doorPolicyDirty = true;
		}
		if (obstacle.m_bEventOpened && !bTeamBlocked && !obstacle.IsLocked())
			obstacle.m_bActiveCut = false;
		else
			ApplyDoorCutPolicy(obstacle);
		return;
	}
	else
	{
		// Scripted low floor props (e.g. cap_point_base plates) are walkable
		// platforms, not blockers. Cutting their full pane punches a nav hole
		// through control-point capture spots; base geometry already has the top.
		float floorTop = 0.f;
		if (mat[2][2] > 0.999f && (wmax.z - wmin.z) <= m_flStepHeight
			&& IsLowFloorProp(wmin, wmax, pEnt, floorTop))
		{
			obstacle.m_bActiveCut = false;
			if (!obstacle.m_bHasTop)
				obstacle.m_bHasLastWorldBounds = false;
			return;
		}
		bBlocking = true;
	}
	if (!bBlocking)
	{
		obstacle.m_bActiveCut = false;
		return;
	}
	obstacle.m_tCut = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
	obstacle.m_vActiveSubCuts.clear();
	if (!obstacle.m_vLocalSubBounds.empty())
	{
		for (const auto& sub : obstacle.m_vLocalSubBounds)
		{
			Vector smin = { FLT_MAX, FLT_MAX, FLT_MAX }, smax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
			bool bSubOk = true;
			for (int c = 0; c < 8; ++c)
			{
				const Vector local = {
					(c & 1) ? sub.maxs.x : sub.mins.x,
					(c & 2) ? sub.maxs.y : sub.mins.y,
					(c & 4) ? sub.maxs.z : sub.mins.z
				};
				const Vector p = fTransform(local);
				if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
				{
					bSubOk = false;
					break;
				}
				smin.x = std::min(smin.x, p.x); smin.y = std::min(smin.y, p.y); smin.z = std::min(smin.z, p.z);
				smax.x = std::max(smax.x, p.x); smax.y = std::max(smax.y, p.y); smax.z = std::max(smax.z, p.z);
			}
			if (bSubOk && smax.x > smin.x && smax.y > smin.y && smax.z > smin.z)
				obstacle.m_vActiveSubCuts.push_back({ smin - Vector(24, 24, 62), smax + Vector(24, 24, 0) });
		}
		if (!obstacle.m_vActiveSubCuts.empty())
		{
			obstacle.m_bActiveCut = true;
			return;
		}
	}
	obstacle.m_bActiveCut = true;
}
