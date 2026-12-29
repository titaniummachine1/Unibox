#pragma once
#include "../../SDK/Vars.h"

namespace Vars::Misc::Movement::NavEngineV2
{
	CVar(Enabled, "Nav engine v2 enabled", false);
	CVar(Draw, "Draw nav v2 mesh", true);
	CVar(DrawPath, "Draw nav v2 path", true);
	CVar(DrawLinks, "Draw nav v2 traversal links", true);
	CVar(CellSize, "Nav v2 Recast voxel size", 10.f, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 10.f, 16.f, 1.f, "%ghu");
	CVar(TileBudgetMs, "Nav v2 legacy budget (unused)", 4.f, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 0.5f, 12.f, 0.5f, "%.1fms");
	CVar(DrawDistance, "Nav v2 graph draw distance", 1536.f, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 0.f, 8192.f, 128.f, "%ghu");
	CVar(FilterPlayable, "Filter nav v2 to gameplay-anchor components", false);
	CVar(Animate, "Animate nav v2 mesh", true);
	CVar(FillOpacity, "Nav v2 fill opacity", 12, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 0, 100, 1, "%i%%");
	CVar(BoundaryOpacity, "Nav v2 boundary opacity", 80, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 0, 100, 1, "%i%%");
	CVar(InternalOpacity, "Nav v2 internal edge opacity", 22, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 0, 100, 1, "%i%%");
	CVar(LinkOpacity, "Nav v2 link opacity", 90, SLIDER_MIN | SLIDER_MAX | SLIDER_CLAMP, 0, 100, 1, "%i%%");
	CVar(StandardColor, "Nav v2 standard color", Color_t(0, 255, 110, 255), VISUAL);
	CVar(CrouchColor, "Nav v2 crouch color", Color_t(255, 205, 53, 255), VISUAL);
	CVar(SlopeColor, "Nav v2 slope color", Color_t(0, 255, 110, 255), VISUAL);
	CVar(JumpColor, "Nav v2 jump color", Color_t(255, 150, 40, 255), VISUAL);
	CVar(DropColor, "Nav v2 drop color", Color_t(255, 120, 60, 255), VISUAL);
	CVar(CutGhostColor, "Nav v2 cut ghost color", Color_t(150, 150, 150, 255), VISUAL);
	CVar(LinkColor, "Nav v2 link color", Color_t(255, 165, 35, 255), VISUAL);
}
