#pragma once

#include <array>
#include <cstddef>

// Bookkeeping only: neither this window nor its acknowledgment map sends
// commands or makes any claim that a packet was received by the server.
template <typename Command, std::size_t Capacity>
class RollingCommandWindow
{
	static_assert(Capacity > 0);

public:
	struct Entry
	{
		int sequence = 0;
		Command original = {};
		Command staged = {};
	};

	struct Edit
	{
		int sequence = 0;
		Command command = {};
	};

	bool Begin(int lastReleased)
	{
		if (lastReleased < 0 || m_size != 0)
			return false;
		m_lastReleased = lastReleased;
		m_started = true;
		return true;
	}

	bool Append(int sequence, const Command& command)
	{
		if (!m_started || m_size == Capacity || sequence <= 0)
			return false;
		const int last = m_size ? At(m_size - 1)->sequence : m_lastReleased;
		if (sequence <= last || sequence - last != 1)
			return false;
		auto& entry = m_entries[(m_head + m_size) % Capacity];
		entry.sequence = sequence;
		entry.original = command;
		entry.staged = command;
		++m_size;
		return true;
	}

	const Entry* At(std::size_t index) const
	{
		return index < m_size ? &m_entries[(m_head + index) % Capacity] : nullptr;
	}

	bool Stage(int sequence, const Command& command)
	{
		for (std::size_t i = 0; i < m_size; ++i)
		{
			auto& entry = m_entries[(m_head + i) % Capacity];
			if (entry.sequence == sequence)
			{
				entry.staged = command;
				return true;
			}
		}
		return false;
	}

	// Replace a complete speculative path atomically. A stale or incomplete
	// plan must not leave half of the current unsent window modified.
	bool StageAll(const Edit* edits, std::size_t count)
	{
		if (!edits || !count || count != m_size)
			return false;
		for (std::size_t i = 0; i < count; ++i)
			if (edits[i].sequence != At(i)->sequence)
				return false;
		for (std::size_t i = 0; i < count; ++i)
			m_entries[(m_head + i) % Capacity].staged = edits[i].command;
		return true;
	}

	// Replace only unsent entries after a datagram has been handed off.
	bool ReplaceOriginals(const Edit* edits, std::size_t count)
	{
		if (!edits || count != m_size)
			return false;
		for (std::size_t i = 0; i < count; ++i)
			if (edits[i].sequence != At(i)->sequence)
				return false;
		for (std::size_t i = 0; i < count; ++i)
		{
			auto& entry = m_entries[(m_head + i) % Capacity];
			entry.original = entry.staged = edits[i].command;
		}
		return true;
	}

	void RestoreOriginals()
	{
		for (std::size_t i = 0; i < m_size; ++i)
		{
			auto& entry = m_entries[(m_head + i) % Capacity];
			entry.staged = entry.original;
		}
	}

	// Call only after the caller has successfully handed off the exact prefix.
	bool ConfirmSent(std::size_t count, int lastSequence)
	{
		if (!count || count > m_size || At(count - 1)->sequence != lastSequence)
			return false;
		m_lastReleased = lastSequence;
		m_head = (m_head + count) % Capacity;
		m_size -= count;
		return true;
	}

	std::size_t Size() const { return m_size; }
	int LastReleased() const { return m_lastReleased; }

private:
	std::array<Entry, Capacity> m_entries = {};
	std::size_t m_head = 0;
	std::size_t m_size = 0;
	int m_lastReleased = 0;
	bool m_started = false;
};

template <std::size_t Capacity>
class RollingPacketAcks
{
	static_assert(Capacity > 0);
	struct Entry { int packet = 0; int command = 0; };

public:
	bool Record(int packet, int lastCommand)
	{
		if (packet <= 0 || lastCommand <= 0 || packet <= m_lastPacket || lastCommand <= m_lastCommand)
			return false;
		m_entries[static_cast<std::size_t>(packet) % Capacity] = { packet, lastCommand };
		m_lastPacket = packet;
		m_lastCommand = lastCommand;
		return true;
	}

	// Exact matches only. A later datagram's ACK does not itself prove that an
	// earlier movement datagram was received or its commands were processed.
	bool Lookup(int packet, int& lastCommand) const
	{
		if (packet <= 0)
			return false;
		const auto& entry = m_entries[static_cast<std::size_t>(packet) % Capacity];
		if (entry.packet != packet)
			return false;
		lastCommand = entry.command;
		return true;
	}

private:
	std::array<Entry, Capacity> m_entries = {};
	int m_lastPacket = 0;
	int m_lastCommand = 0;
};
