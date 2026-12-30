#pragma once

namespace NavDoorWake
{
	// Game events that can change door/round state wake the few known door
	// blockers immediately instead of waiting for the next lazy pose poll.
	void Notify();
}
