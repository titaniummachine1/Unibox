#pragma once

#include <algorithm>
#include <array>
#include <cstdlib>
#include <optional>

namespace command_clock
{
inline constexpr int MAX_SAMPLES    = 24;
inline constexpr int MIN_SAMPLES    = 4;
inline constexpr int STEP_SAMPLES   = 3;
inline constexpr int OUTLIER_TICKS  = 4;
inline constexpr int MAX_PACKET     = 24;
inline constexpr int LAG_SAMPLES    = 8;

class Window
{
public:
    void Push(int value) noexcept
    {
        values[next] = value;
        next         = (next + 1) % MAX_SAMPLES;
        count        = std::min(count + 1, MAX_SAMPLES);
    }

    int Size() const noexcept
    {
        return count;
    }

    int Recent(int age) const noexcept
    {
        return values[(next - 1 - age + 2 * MAX_SAMPLES) % MAX_SAMPLES];
    }

    void Keep(int newest) noexcept
    {
        count = std::min(count, newest);
    }

    int Median() const noexcept
    {
        std::array<int, MAX_SAMPLES> sorted{};
        for (int i = 0; i < count; ++i)
            sorted[i] = Recent(i);
        std::nth_element(sorted.begin(), sorted.begin() + count / 2, sorted.begin() + count);
        return sorted[count / 2];
    }

    float Mean(int limit) const noexcept
    {
        const int median = Median();
        int sum = 0, used = 0;
        for (int i = 0; i < count; ++i)
        {
            const int value = Recent(i);
            if (std::abs(value - median) > limit)
                continue;
            sum += value;
            ++used;
        }
        return static_cast<float>(sum) / static_cast<float>(used);
    }

private:
    std::array<int, MAX_SAMPLES> values{};
    int next{ 0 };
    int count{ 0 };
};

class Clock
{
public:
    void Reset() noexcept
    {
        *this = Clock{};
    }

    void Acknowledged(int server_tick, int command) noexcept
    {
        if (server_tick <= 0 || command <= 0)
            return;
        if (server_tick < last_tick || command < last_command)
            Reset();
        if (server_tick == last_tick)
            return;

        last_tick    = server_tick;
        last_command = command;
        delays.Push(server_tick - command);
        if (delays.Size() <= 2 * STEP_SAMPLES)
            return;

        const int median = delays.Median();
        int above = 0, below = 0;
        for (int i = 0; i < STEP_SAMPLES; ++i)
        {
            above += delays.Recent(i) - median > OUTLIER_TICKS;
            below += median - delays.Recent(i) > OUTLIER_TICKS;
        }
        if (above == STEP_SAMPLES || below == STEP_SAMPLES)
            delays.Keep(STEP_SAMPLES);
    }

    void Sent(int command) noexcept
    {
        if (command <= 0 || command == last_sent)
            return;
        if (last_sent > 0 && command > last_sent)
            packets.Push(std::min(command - last_sent, MAX_PACKET));
        last_sent = command;
    }

    std::optional<float> ExecutionTick(int command, int queued, bool sending, int held) const noexcept
    {
        if (command <= 0 || delays.Size() < STEP_SAMPLES || packets.Size() < MIN_SAMPLES)
            return std::nullopt;
        const float packet  = packets.Mean(OUTLIER_TICKS);
        const float waiting = sending ? static_cast<float>(held) : std::max({ 1.0f, static_cast<float>(held), packet - 1.0f - static_cast<float>(queued) });
        return static_cast<float>(command) + delays.Mean(OUTLIER_TICKS) - (packet - 1.0f) * 0.5f + waiting;
    }

private:
    Window delays;
    Window packets;
    int last_tick{ 0 };
    int last_command{ 0 };
    int last_sent{ 0 };
};

class Backlog
{
public:
    void Observe(int server_tick, int simulated_tick) noexcept
    {
        if (server_tick < last_tick)
            *this = Backlog{};
        if (server_tick == last_tick)
            return;
        last_tick = server_tick;
        leads.Push(simulated_tick - server_tick);
    }

    float Pending() const noexcept
    {
        return leads.Size() < LAG_SAMPLES ? 0.0f : leads.Mean(MAX_PACKET) - static_cast<float>(leads.Recent(0));
    }

private:
    Window leads;
    int last_tick{ 0 };
};
}
