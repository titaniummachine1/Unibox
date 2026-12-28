#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <deque>

namespace ItemRental
{
	constexpr uint32_t STATUS_MESSAGE = 1701;
	constexpr uint32_t REQUEST_MESSAGE = 1703;
	constexpr size_t HEADER_SIZE = 18;
	constexpr size_t REPLY_OFFSET = 0x1E;
	constexpr double REPLY_TIMEOUT = 15.0;
	constexpr double TIMEOUT_DELAY = 600.0;
	constexpr double DENIED_DELAY = 3600.0;

	using Payload_t = std::array<uint8_t, HEADER_SIZE + sizeof(uint32_t)>;

	struct Reply_t
	{
		uint32_t m_uItemDef;
		uint32_t m_uStatus;
	};

	enum class EResult
	{
		Foreign,
		Accepted,
		Denied
	};

	inline Payload_t MakePayload(uint16_t uItemDef)
	{
		Payload_t aPayload;
		aPayload.fill(0xFF);
		const uint16_t uVersion = 1;
		const uint32_t uItem = uItemDef;
		std::memcpy(aPayload.data(), &uVersion, sizeof(uVersion));
		std::memcpy(aPayload.data() + HEADER_SIZE, &uItem, sizeof(uItem));
		return aPayload;
	}

	inline bool ParseReply(const void* pData, size_t uSize, Reply_t& tReply)
	{
		if (!pData || uSize < REPLY_OFFSET + sizeof(Reply_t))
			return false;
		std::memcpy(&tReply, static_cast<const uint8_t*>(pData) + REPLY_OFFSET, sizeof(tReply));
		return true;
	}

	class CQueue
	{
	private:
		std::deque<uint16_t> m_vWaiting;
		uint16_t m_uActive = 0;
		bool m_bRequested = false;
		double m_dSentAt = 0.0;
		double m_dBlockedUntil = 0.0;

		void Block(double dUntil)
		{
			Reset();
			m_dBlockedUntil = dUntil;
		}

	public:
		uint16_t GetActive() const { return m_uActive; }

		void Reset()
		{
			m_vWaiting.clear();
			m_uActive = 0;
			m_bRequested = false;
		}

		bool Add(uint16_t uItemDef, double dNow)
		{
			if (m_uActive && dNow - m_dSentAt >= REPLY_TIMEOUT)
				Block(dNow + TIMEOUT_DELAY);
			if (!uItemDef || uItemDef == UINT16_MAX || dNow < m_dBlockedUntil)
				return false;
			if (m_uActive != uItemDef && std::find(m_vWaiting.begin(), m_vWaiting.end(), uItemDef) == m_vWaiting.end())
				m_vWaiting.push_back(uItemDef);
			return true;
		}

		uint16_t Next(double dNow)
		{
			if (m_uActive || m_vWaiting.empty())
				return 0;
			m_uActive = m_vWaiting.front();
			m_vWaiting.pop_front();
			m_bRequested = false;
			m_dSentAt = dNow;
			return m_uActive;
		}

		EResult OnStatus(const Reply_t& tReply, double dNow)
		{
			if (!m_uActive || m_bRequested || tReply.m_uItemDef != m_uActive)
				return EResult::Foreign;
			if (tReply.m_uStatus)
			{
				Block(dNow + DENIED_DELAY);
				return EResult::Denied;
			}
			m_bRequested = true;
			m_dSentAt = dNow;
			return EResult::Accepted;
		}

		EResult OnRequest(const Reply_t& tReply, double dNow)
		{
			if (!m_uActive || !m_bRequested)
				return EResult::Foreign;
			if (tReply.m_uStatus)
			{
				Block(dNow + DENIED_DELAY);
				return EResult::Denied;
			}
			m_uActive = 0;
			m_bRequested = false;
			return EResult::Accepted;
		}
	};
}
