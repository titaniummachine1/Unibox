#pragma once

#include "RollingCommandWindow.h"
#include <array>
#include <cstddef>

// Owns only the unsent command sequence. The caller owns datagrams, the
// verified input ring, prediction, and the decision to neutralize an aged
// command. A prepared batch stays immutable until confirmed or cancelled.
template <typename Command, std::size_t Capacity>
class FakePeekRollingState
{
	static_assert(Capacity >= 2);
	using Window = RollingCommandWindow<Command, Capacity>;

public:
	using Edit = typename Window::Edit;
	struct Batch
	{
		std::array<Command, Capacity> commands = {};
		int firstSequence = 0;
		int lastSequence = 0;
		std::size_t count = 0;
		bool commit = false;
		bool endSession = false;
	};

	bool Begin(int lastReleased, std::size_t depth)
	{
		if (m_active || !depth || depth >= Capacity || !m_window.Begin(lastReleased))
			return false;
		m_depth = depth;
		m_active = true;
		m_prepared = false;
		return true;
	}

	bool Append(int sequence, const Command& command)
	{
		return m_active && !m_prepared && m_window.Append(sequence, command);
	}

	const typename Window::Entry* At(std::size_t index) const
	{
		return m_window.At(index);
	}

	bool ReplaceUnsent(const Edit* edits, std::size_t count)
	{
		return m_active && !m_prepared && m_window.ReplaceOriginals(edits, count);
	}

	// Build, but do not apply, the path to retain after releasing the oldest
	// command. The destination keeps its own sequence and non-path fields.
	template <typename CopyPath>
	bool BuildShifted(Edit* edits, std::size_t count, CopyPath copyPath) const
	{
		if (!m_active || !edits || !m_window.Size() || count != m_window.Size() - 1)
			return false;
		for (std::size_t i = 0; i < count; ++i)
		{
			const auto* from = m_window.At(i);
			const auto* to = m_window.At(i + 1);
			edits[i] = { to->sequence, to->original };
			if (!copyPath(from->original, edits[i].command))
				return false;
		}
		return true;
	}

	bool PrepareAged(Batch& batch)
	{
		if (!m_active || m_prepared || m_window.Size() <= m_depth)
			return false;
		// The released baseline is the original command, not its speculative
		// replacement. The caller applies any anchor neutralization.
		batch = {};
		batch.count = 1;
		batch.firstSequence = batch.lastSequence = m_window.At(0)->sequence;
		batch.commands[0] = m_window.At(0)->original;
		Remember(batch);
		return true;
	}

	bool PrepareCommit(const Edit* edits, std::size_t count, Batch& batch)
	{
		if (!m_active || m_prepared || !m_window.StageAll(edits, count))
			return false;
		batch = {};
		batch.count = count;
		batch.firstSequence = m_window.At(0)->sequence;
		batch.lastSequence = m_window.At(count - 1)->sequence;
		batch.commit = batch.endSession = true;
		for (std::size_t i = 0; i < count; ++i)
			batch.commands[i] = m_window.At(i)->staged;
		Remember(batch);
		return true;
	}

	// Release the baseline rather than a speculative path when shutting down.
	// The caller still owns any neutralization and packet-size checks.
	bool PrepareDrain(Batch& batch)
	{
		if (!m_active || m_prepared || !m_window.Size())
			return false;
		batch = {};
		batch.count = m_window.Size();
		batch.firstSequence = m_window.At(0)->sequence;
		batch.lastSequence = m_window.At(batch.count - 1)->sequence;
		batch.endSession = true;
		for (std::size_t i = 0; i < batch.count; ++i)
			batch.commands[i] = m_window.At(i)->original;
		Remember(batch);
		return true;
	}

	bool ConfirmSent(const Batch& batch)
	{
		if (!m_prepared || batch.firstSequence != m_first || batch.lastSequence != m_last
			|| batch.count != m_count || batch.commit != m_commit || batch.endSession != m_endSession
			|| !m_window.ConfirmSent(m_count, m_last))
			return false;
		m_prepared = false;
		if (m_endSession)
			m_active = false;
		return true;
	}

	void CancelPrepared()
	{
		m_prepared = false;
		m_window.RestoreOriginals();
	}

	bool StopEmpty()
	{
		if (!m_active || m_prepared || m_window.Size())
			return false;
		m_active = false;
		return true;
	}

	std::size_t Size() const { return m_window.Size(); }
	int LastReleased() const { return m_window.LastReleased(); }
	bool Active() const { return m_active; }

private:
	void Remember(const Batch& batch)
	{
		m_first = batch.firstSequence;
		m_last = batch.lastSequence;
		m_count = batch.count;
		m_commit = batch.commit;
		m_endSession = batch.endSession;
		m_prepared = true;
	}

	Window m_window = {};
	std::size_t m_depth = 0;
	std::size_t m_count = 0;
	int m_first = 0, m_last = 0;
	bool m_active = false, m_prepared = false, m_commit = false, m_endSession = false;
};
