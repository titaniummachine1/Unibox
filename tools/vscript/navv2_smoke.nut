// NavEngine V2 live objective/waypoint smoke helper for TF2 (listen server, sv_cheats 1).
// Works on ANY map without recompiling (ctf_2fort, cp_degrootkeep, pl_badwater, cp_process_final, ...).
//
// Usage in TF2 console:
//   sv_cheats 1
//   script_execute navv2_smoke
//   script NavV2Smoke_Dump()                 // list spawns, CPs, flags, payload carts
//   script NavV2Smoke_ToCP(0)                // teleport player to CP 0
//   script NavV2Smoke_ToFlag()               // teleport player to closest enemy/neutral flag
//   script NavV2Smoke_ToCart()               // teleport player to first payload cart
//   script NavV2Smoke_ToggleDoor("doorName") // open/close a named func_door to test live gating
//   script NavV2Smoke_StartTour(8.0)         // auto-step through map objectives every 8s, checking movement
//   script NavV2Smoke_StopTour()             // stop active tour

if (!("NavV2Smoke" in getroottable()))
{
    ::NavV2Smoke <- {
        targets = [],
        idx = 0,
        lastStart = null,
        active = false,
        interval = 8.0,
        passed = 0,
        failed = 0,
        minMove = 96.0,
        thinkName = "navv2_smoke_think"
    };
}

function NavV2Smoke_GetPlayer()
{
    local ent = null;
    while ((ent = Entities.FindByClassname(ent, "player")) != null)
    {
        if (ent.IsValid() && !IsPlayerABot(ent))
            return ent;
    }
    return Entities.FindByClassname(null, "player");
}

function NavV2Smoke_SafeOrigin(ent, zOffset = 12.0)
{
    local o = ent.GetOrigin();
    return Vector(o.x, o.y, o.z + zOffset);
}

function NavV2Smoke_CollectTargets()
{
    local list = [];
    local ent = null;
    while ((ent = Entities.FindByClassname(ent, "team_control_point")) != null)
    {
        if (ent.IsValid())
            list.append({ kind = "CP", name = ent.GetName(), pos = NavV2Smoke_SafeOrigin(ent, 16.0) });
    }
    ent = null;
    while ((ent = Entities.FindByClassname(ent, "item_teamflag")) != null)
    {
        if (ent.IsValid())
            list.append({ kind = "FLAG", name = ent.GetName(), pos = NavV2Smoke_SafeOrigin(ent, 16.0) });
    }
    ent = null;
    while ((ent = Entities.FindByClassname(ent, "mapobj_cart_dispenser")) != null)
    {
        if (ent.IsValid())
            list.append({ kind = "CART", name = ent.GetName(), pos = NavV2Smoke_SafeOrigin(ent, 96.0) });
    }
    if (list.len() == 0)
    {
        ent = null;
        while ((ent = Entities.FindByClassname(ent, "info_player_teamspawn")) != null)
        {
            if (ent.IsValid())
            {
                list.append({ kind = "SPAWN", name = ent.GetName(), pos = NavV2Smoke_SafeOrigin(ent, 12.0) });
                if (list.len() >= 4) break;
            }
        }
    }
    return list;
}

function NavV2Smoke_Dump()
{
    local list = NavV2Smoke_CollectTargets();
    printl("[NavV2Smoke] Found " + list.len() + " targets on map:");
    for (local i = 0; i < list.len(); i++)
    {
        local t = list[i];
        printl("  [" + i + "] " + t.kind + " '" + t.name + "' @ ("
            + t.pos.x.tointeger() + ", " + t.pos.y.tointeger() + ", " + t.pos.z.tointeger() + ")");
    }
}

function NavV2Smoke_Teleport(pos, label)
{
    local p = NavV2Smoke_GetPlayer();
    if (p == null)
    {
        printl("[NavV2Smoke] FAIL no player found");
        return false;
    }
    p.SetAbsVelocity(Vector(0, 0, 0));
    p.SetAbsOrigin(pos);
    printl("[NavV2Smoke] TP -> " + label + " @ ("
        + pos.x.tointeger() + ", " + pos.y.tointeger() + ", " + pos.z.tointeger() + ")");
    return true;
}

function NavV2Smoke_ToCP(index)
{
    local i = 0;
    local ent = null;
    while ((ent = Entities.FindByClassname(ent, "team_control_point")) != null)
    {
        if (i == index)
            return NavV2Smoke_Teleport(NavV2Smoke_SafeOrigin(ent, 16.0), "CP " + i + " '" + ent.GetName() + "'");
        i++;
    }
    printl("[NavV2Smoke] CP " + index + " not found");
    return false;
}

function NavV2Smoke_ToFlag()
{
    local ent = Entities.FindByClassname(null, "item_teamflag");
    if (ent == null)
    {
        printl("[NavV2Smoke] No item_teamflag on map");
        return false;
    }
    return NavV2Smoke_Teleport(NavV2Smoke_SafeOrigin(ent, 16.0), "FLAG '" + ent.GetName() + "'");
}

function NavV2Smoke_ToCart()
{
    local ent = Entities.FindByClassname(null, "mapobj_cart_dispenser");
    if (ent == null)
    {
        printl("[NavV2Smoke] No payload cart on map");
        return false;
    }
    return NavV2Smoke_Teleport(NavV2Smoke_SafeOrigin(ent, 96.0), "CART '" + ent.GetName() + "'");
}

function NavV2Smoke_ToggleDoor(doorName, open = true)
{
    local action = open ? "Open" : "Close";
    EntFire(doorName, action, "", 0.0, null);
    printl("[NavV2Smoke] EntFire '" + doorName + "' " + action);
}

function NavV2Smoke_Tick()
{
    if (!NavV2Smoke.active)
        return -1;
    local p = NavV2Smoke_GetPlayer();
    if (p == null)
        return 1.0;

    if (NavV2Smoke.lastStart != null)
    {
        local moved = (p.GetOrigin() - NavV2Smoke.lastStart).Length2D();
        if (moved >= NavV2Smoke.minMove)
        {
            NavV2Smoke.passed++;
            printl("[NavV2Smoke] PASS leg moved " + moved.tointeger() + " hu");
        }
        else
        {
            NavV2Smoke.failed++;
            printl("[NavV2Smoke] FAIL leg only moved " + moved.tointeger() + " hu (< " + NavV2Smoke.minMove.tointeger() + ")");
        }
    }

    if (NavV2Smoke.idx >= NavV2Smoke.targets.len())
    {
        printl("[NavV2Smoke] DONE passed=" + NavV2Smoke.passed + " failed=" + NavV2Smoke.failed);
        NavV2Smoke.active = false;
        return -1;
    }

    local t = NavV2Smoke.targets[NavV2Smoke.idx];
    NavV2Smoke.idx++;
    NavV2Smoke_Teleport(t.pos, t.kind + " '" + t.name + "'");
    NavV2Smoke.lastStart = t.pos;
    return NavV2Smoke.interval;
}

function NavV2Smoke_StartTour(intervalSec = 8.0)
{
    local list = NavV2Smoke_CollectTargets();
    if (list.len() == 0)
    {
        printl("[NavV2Smoke] No objectives found on this map.");
        return;
    }
    NavV2Smoke.targets = list;
    NavV2Smoke.idx = 0;
    NavV2Smoke.lastStart = null;
    NavV2Smoke.passed = 0;
    NavV2Smoke.failed = 0;
    NavV2Smoke.interval = intervalSec;
    NavV2Smoke.active = true;

    local mgr = Entities.FindByName(null, NavV2Smoke.thinkName);
    if (mgr == null)
    {
        mgr = SpawnEntityFromTable("info_target", { targetname = NavV2Smoke.thinkName });
    }
    AddThinkToEnt(mgr, "NavV2Smoke_Tick");
    printl("[NavV2Smoke] Started tour of " + list.len() + " targets (interval=" + intervalSec + "s)");
}

function NavV2Smoke_StopTour()
{
    NavV2Smoke.active = false;
    printl("[NavV2Smoke] Stopped.");
}

printl("[NavV2Smoke] Loaded. Run NavV2Smoke_Dump() or NavV2Smoke_StartTour(8.0).");
