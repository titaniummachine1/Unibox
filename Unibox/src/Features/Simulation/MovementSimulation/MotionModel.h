#pragma once

#include "../../../SDK/Definitions/Types.h"
#include "TargetInput.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace motion_model
{
enum class Strategy
{
    Decay,
    Hold,
    Dodge,
    DodgeView,
    Drift,
    Turn,
    Strafe,
    Brake,
    AirTurn,
    Coast,
    InputCycle,
    AirHold,
    Count
};

constexpr int STRATEGY_COUNT        = static_cast<int>(Strategy::Count);
constexpr int MAX_SAMPLES           = 200;
constexpr int MAX_RUNS              = 16;
constexpr int MIN_RUNS              = 3;
constexpr int DODGE_WINDOW_TICKS    = 180;
constexpr int DRIFT_WINDOW_TICKS    = 100;
constexpr int DRIFT_MIN_TICKS       = 33;
constexpr int FLIP_LEAD_TICKS       = 4;
constexpr int DRIFT_HANDOFF_TICKS   = 14;
constexpr float MAX_GROUND_TURN    = 5.0f;
constexpr int FORECAST_INTERVAL     = 3;
constexpr int MAX_FORECASTS         = 24;
constexpr float MIN_SWING_FRACTION  = 0.35f;
constexpr float ERROR_KEEP          = 0.97f;
constexpr float PRIOR_WEIGHT        = 4.0f;
constexpr float PRIOR_SPEED_ERROR   = 0.3f;
constexpr float SWITCH_MARGIN       = 0.82f;
constexpr float BASE_POSITION_ERROR = 2.0f;

constexpr std::array<int, 5> HORIZONS = { 8, 16, 28, 44, 64 };
constexpr int HORIZON_COUNT           = static_cast<int>(HORIZONS.size());
constexpr int LAST_HORIZON            = HORIZONS.back();

constexpr int HIT_SAMPLES           = 32;
constexpr float HIT_PRIOR_WEIGHT    = 16.0f;
constexpr float HIT_PRIOR_SPEED     = 150.0f;
constexpr float HIT_PRIOR_IDLE      = 35.0f;
constexpr float HIT_PRIOR_GROUND    = 115.0f;
constexpr float HIT_PRIOR_AIR       = 75.0f;

struct Sample
{
    Vec3 velocity{ 0.0f, 0.0f, 0.0f };
    int ticks{ 1 };
    float cap{ 0.0f };
    bool grounded{ false };
    float yaw{ 0.0f };
};

class SampleHistory
{
    std::array<Sample, MAX_SAMPLES> samples_{};
    int head_{ 0 };
    int size_{ 0 };

public:
    void Push(const Sample &sample)
    {
        head_           = (head_ + MAX_SAMPLES - 1) % MAX_SAMPLES;
        samples_[head_] = sample;
        size_           = std::min(size_ + 1, MAX_SAMPLES);
    }

    void Clear()
    {
        head_ = size_ = 0;
    }

    int Size() const
    {
        return size_;
    }

    const Sample &operator[](int idx) const
    {
        return samples_[(head_ + idx) % MAX_SAMPLES];
    }
};

inline Vec3 Rotate(const Vec3 &vector, float yaw)
{
    const float sine   = std::sin(Math::Deg2Rad(yaw));
    const float cosine = std::cos(Math::Deg2Rad(yaw));
    return Vec3(vector.x * cosine - vector.y * sine, vector.x * sine + vector.y * cosine, 0.0f);
}

struct Plan
{
    Strategy strategy{ Strategy::Decay };
    Vec3 drift{ 0.0f, 0.0f, 0.0f };
    Vec3 swing{ 0.0f, 0.0f, 0.0f };
    int start{ 0 };
    int first_switch{ 0 };
    int period{ 0 };
    float damping{ 1.0f };
    float turn{ 0.0f };
    target_input::Pattern input{};

    bool HasWish(int tick) const
    {
        return strategy >= Strategy::Dodge && strategy <= Strategy::Brake && tick >= start;
    }

    Vec3 WishVelocity(int tick, float view_yaw) const
    {
        if (strategy == Strategy::Turn)
            return Rotate(drift, view_yaw);
        if (strategy == Strategy::Drift || period <= 0)
            return drift;
        const int flips       = tick < first_switch ? 0 : 1 + (tick - first_switch) / period;
        const float amplitude = std::pow(damping, static_cast<float>(flips));
        const Vec3 wish     = drift + swing * (flips & 1 ? -amplitude : amplitude);
        return strategy == Strategy::DodgeView || strategy == Strategy::Strafe ? Rotate(wish, view_yaw) : wish;
    }
};

inline float TurnRate(const SampleHistory &samples)
{
    float delta = 0.0f;
    int ticks = 0;
    for (int i = 0; i + 1 < samples.Size() && ticks < 8; ++i)
    {
        const Sample &a = samples[i], &b = samples[i + 1];
        const float change = std::remainder(a.yaw - b.yaw, 360.0f);
        if (!b.grounded || a.ticks < 1 || !std::isfinite(change) || std::fabs(change) > MAX_GROUND_TURN * a.ticks)
            break;
        ticks += a.ticks;
        delta += change;
    }
    return ticks >= 5 ? delta / ticks : 0.0f;
}

inline bool AnalyzeTurn(const SampleHistory &samples, Plan &plan)
{
    if (samples.Size() < 3 || !samples[0].grounded || !(samples[0].cap > 0.0f))
        return false;
    const auto &last = samples[0];
    if (last.velocity.Length2D() < 0.85f * last.cap)
        return false;
    const Vec3 velocity = Rotate(last.velocity, -last.yaw);
    const float heading = Math::Rad2Deg(std::atan2(velocity.y, velocity.x));
    const float key = std::round(heading / 45.0f) * 45.0f;
    if (std::fabs(heading - key) > 15.0f)
        return false;
    const float turn = TurnRate(samples);
    if (!turn)
        return false;
    plan.strategy = Strategy::Turn;
    plan.drift = Rotate(Vec3(last.cap, 0.0f, 0.0f), key);
    plan.turn = turn;
    return true;
}

inline int RemainingTicks(const std::array<int, MAX_RUNS> &sorted_runs, int count, int elapsed)
{
    int longer = 0;
    while (longer < count && sorted_runs[longer] <= elapsed)
        longer++;
    return longer < count ? sorted_runs[longer + (count - longer - 1) / 2] - elapsed : 1;
}

inline bool AnalyzeAirTurn(const SampleHistory &samples, Plan &plan)
{
    Vec3 recent(0, 0, 0), older(0, 0, 0);
    int ticks = 0, split = 0;
    for (int i = 0; i < samples.Size() && ticks < 10; ++i)
    {
        const Sample &s = samples[i];
        if (s.grounded || s.ticks <= 0 || s.velocity.Length2D() < 80.0f)
            break;
        (split ? older : recent) += s.velocity * static_cast<float>(s.ticks);
        ticks += s.ticks;
        if (!split && ticks >= 4)
            split = ticks;
    }
    if (!split || ticks - split < 3)
        return false;
    const float cross = older.x * recent.y - older.y * recent.x;
    const float dot   = older.x * recent.x + older.y * recent.y;
    const float rate  = Math::Rad2Deg(std::atan2(cross, dot)) * 2.0f / ticks;
    if (std::fabs(rate) < 0.35f || std::fabs(rate) > 8.0f)
        return false;
    plan.strategy = Strategy::AirTurn;
    plan.turn     = rate;
    return true;
}

inline bool AnalyzeBrake(const SampleHistory &samples, float interval, float friction, float stop_speed, Plan &plan)
{
    std::array<int, MAX_RUNS> runs{};
    int count = 0, elapsed = -1, run = 0, coast = 0, ticks = 0;
    for (int i = 0; i + 1 < samples.Size() && ticks < DODGE_WINDOW_TICKS; ++i)
    {
        const Sample &a = samples[i], &b = samples[i + 1];
        if (!b.grounded || a.ticks <= 0)
            break;
        const float dt = interval * 0.5f * (a.ticks + b.ticks);
        const float speed = b.velocity.Length2D();
        const float kept = speed > 0.0f ? std::max(0.0f, 1.0f - friction * dt * std::max(speed, stop_speed) / speed) : 0.0f;
        const float impulse = (a.velocity - b.velocity * kept).Length2D();
        ticks += a.ticks;
        if (impulse < std::max(12.0f, a.cap * dt * 2.0f))
        {
            coast += a.ticks;
            if (coast >= 5 && run)
            {
                if (elapsed < 0)
                    elapsed = run;
                else if (run >= 5 && count < MAX_RUNS)
                    runs[count++] = run;
                run = 0;
            }
        }
        else
        {
            if (run)
                run += coast;
            run += a.ticks;
            coast = 0;
        }
    }
    if (count < 2)
        return false;
    std::sort(runs.begin(), runs.begin() + count);
    if (elapsed > runs[count - 1] + 8)
        return false;
    plan.strategy = Strategy::Brake;
    plan.start    = RemainingTicks(runs, count, elapsed);
    return true;
}

inline bool AnalyzeStrafe(const SampleHistory &samples, float interval, float friction, Plan &plan)
{
    if (samples.Size() < 6 || !samples[0].grounded || !(samples[0].cap > 0.0f))
        return false;
    std::array<int, MAX_RUNS> runs{};
    int count = 0, ticks = 0, last_flip = 0, elapsed = 0, side = 0, current = 0;
    float forward = 0.0f;
    const float cap = samples[0].cap;
    for (int i = 0; i + 1 < samples.Size() && ticks < DODGE_WINDOW_TICKS && count < MAX_RUNS; ++i)
    {
        const auto &a = samples[i], &b = samples[i + 1];
        if (!b.grounded || a.ticks < 1 || std::fabs(a.cap - cap) > 1.0f)
            break;
        const float dt = interval * 0.5f * (a.ticks + b.ticks);
        const Vec3 v = Rotate(a.velocity, -a.yaw);
        const Vec3 impulse = Rotate(a.velocity - b.velocity * (1.0f - friction * dt), -a.yaw);
        const float lateral = std::fabs(impulse.y) > cap * 0.085f ? impulse.y : std::fabs(v.y) > cap * 0.55f ? v.y : 0.0f;
        const int sign = (lateral > 0.0f) - (lateral < 0.0f);
        if (sign && sign != side)
        {
            if (!side)
                current = sign;
            else if (!last_flip)
                elapsed = last_flip = ticks;
            else
            {
                const int duration = ticks - last_flip;
                if (duration < 4)
                    return false;
                runs[count++] = duration;
                last_flip = ticks;
            }
            side = sign;
        }
        forward += v.x * a.ticks;
        ticks += a.ticks;
    }
    if (count < MIN_RUNS)
        return false;
    std::sort(runs.begin(), runs.begin() + count);
    const int period = runs[count / 2];
    if (elapsed > runs[count - 1] + period / 2)
        return false;
    float deviation = 0.0f;
    for (int i = 0; i < count; ++i)
        deviation += std::abs(runs[i] - period);
    const bool diagonal = std::fabs(forward) > 0.4f * cap * ticks;
    const float speed = diagonal ? cap * 0.70710678f : cap;
    plan.strategy = Strategy::Strafe;
    plan.drift.x = diagonal ? std::copysign(speed, forward) : 0.0f;
    plan.swing.y = speed * current;
    plan.first_switch = RemainingTicks(runs, count, elapsed);
    plan.period = period;
    plan.damping = std::clamp(1.0f - deviation / (count * period), 0.0f, 1.0f);
    plan.turn = TurnRate(samples);
    return true;
}

inline bool AnalyzeDrift(const SampleHistory &samples, Plan &plan)
{
    Vec3 travelled(0.0f, 0.0f, 0.0f);
    int ticks = 0;
    for (int i = 0; i < samples.Size() && ticks < DRIFT_WINDOW_TICKS; i++)
    {
        const Sample &sample = samples[i];
        if (!sample.grounded)
            break;
        if (i + 1 < samples.Size() && std::fabs(std::remainder(sample.yaw - samples[i + 1].yaw, 360.0f)) > MAX_GROUND_TURN * sample.ticks)
            break;
        travelled += sample.velocity * static_cast<float>(sample.ticks);
        ticks += sample.ticks;
    }
    if (ticks < DRIFT_MIN_TICKS)
        return false;

    plan          = Plan{};
    plan.strategy = Strategy::Drift;
    plan.drift    = travelled / static_cast<float>(ticks);
    plan.drift.z  = 0.0f;
    plan.start    = DRIFT_HANDOFF_TICKS;
    return true;
}

inline bool AnalyzeDodge(const SampleHistory &samples, bool view_relative, Plan &plan)
{
    std::array<Vec3, MAX_SAMPLES> velocities;
    int count = 0, window = 0;
    Vec3 mean(0.0f, 0.0f, 0.0f);
    for (; count < samples.Size() && window < DODGE_WINDOW_TICKS && samples[count].grounded; count++)
    {
        velocities[count] = view_relative ? Rotate(samples[count].velocity, -samples[count].yaw) : samples[count].velocity;
        mean += velocities[count] * static_cast<float>(samples[count].ticks);
        window += samples[count].ticks;
    }
    if (count < MIN_RUNS * 2)
        return false;
    mean = mean / static_cast<float>(window);

    float xx = 0.0f, xy = 0.0f, yy = 0.0f;
    for (int i = 0; i < count; i++)
    {
        const float weight = static_cast<float>(samples[i].ticks) / static_cast<float>(window);
        const float dx     = velocities[i].x - mean.x;
        const float dy     = velocities[i].y - mean.y;
        xx += dx * dx * weight;
        xy += dx * dy * weight;
        yy += dy * dy * weight;
    }
    const float variance = (xx + yy) * 0.5f + std::sqrt((xx - yy) * (xx - yy) * 0.25f + xy * xy);
    const float spread   = std::sqrt(std::max(variance, 0.0f));
    if (spread <= 0.0f || spread < samples[0].cap * MIN_SWING_FRACTION)
        return false;

    const float angle = 0.5f * std::atan2(2.0f * xy, xx - yy);
    const Vec3 axis(std::cos(angle), std::sin(angle), 0.0f);
    auto project = [&](int idx)
    {
        return (velocities[idx].x - mean.x) * axis.x + (velocities[idx].y - mean.y) * axis.y;
    };

    std::array<int, MAX_RUNS> runs{};
    std::array<float, 2> level_sum{}, level_ticks{};
    int run_count = 0, side = 0, elapsed = 0;
    bool complete = false;
    for (int i = count - 1; i >= 0; i--)
    {
        const float value = project(i);
        const int now     = value > spread * 0.3f ? 1 : value < spread * -0.3f ? -1 : side;
        if (now != side)
        {
            if (side && complete)
            {
                if (run_count == MAX_RUNS)
                {
                    std::move(runs.begin() + 1, runs.end(), runs.begin());
                    run_count--;
                }
                runs[run_count++] = elapsed;
            }
            complete = side != 0;
            side     = now;
            elapsed  = 0;
        }
        elapsed += samples[i].ticks;
        if (std::fabs(value) > spread * 0.7f)
        {
            level_sum[value > 0.0f] += value * static_cast<float>(samples[i].ticks);
            level_ticks[value > 0.0f] += static_cast<float>(samples[i].ticks);
        }
    }
    if (run_count < MIN_RUNS || !level_ticks[0] || !level_ticks[1])
        return false;

    const float high      = level_sum[1] / level_ticks[1];
    const float low       = level_sum[0] / level_ticks[0];
    const float centre    = (high + low) * 0.5f;
    const float amplitude = (high - low) * 0.5f;

    float average = 0.0f, deviation = 0.0f;
    for (int i = 0; i < run_count; i++)
        average += static_cast<float>(runs[i]) / static_cast<float>(run_count);
    for (int i = 0; i < run_count; i++)
        deviation += (static_cast<float>(runs[i]) - average) * (static_cast<float>(runs[i]) - average) / static_cast<float>(run_count);
    std::sort(runs.begin(), runs.begin() + run_count);

    plan          = Plan{};
    plan.strategy = view_relative ? Strategy::DodgeView : Strategy::Dodge;
    plan.period   = std::max(runs[run_count / 2], 2);
    plan.damping  = std::clamp(1.0f - std::sqrt(deviation) / average, 0.0f, 1.0f);
    plan.drift    = mean + axis * centre;
    plan.drift.z  = 0.0f;
    plan.swing    = axis * (amplitude * static_cast<float>(side));

    const float newest   = (project(0) - centre) * static_cast<float>(side);
    const float previous = (project(1) - centre) * static_cast<float>(side);
    if (elapsed > FLIP_LEAD_TICKS && newest < amplitude * 0.85f && newest < previous - amplitude * 0.08f * static_cast<float>(samples[0].ticks))
    {
        plan.swing        = plan.swing * -1.0f;
        plan.first_switch = std::max(plan.period - samples[0].ticks, 1);
    }
    else
        plan.first_switch = plan.start = std::max(RemainingTicks(runs, run_count, elapsed) - FLIP_LEAD_TICKS, 0);
    return true;
}

struct Forecast
{
    int tick{ 0 };
    int pending{ 0 };
    std::array<std::array<Vec3, HORIZON_COUNT>, STRATEGY_COUNT> points{};
    std::array<bool, STRATEGY_COUNT> valid{};
};

class Scoreboard
{
    struct Error
    {
        float sum{ 0.0f };
        float baseline{ 0.0f };
        float weight{ 0.0f };
    };

    std::array<std::array<Error, HORIZON_COUNT>, STRATEGY_COUNT> errors_{};
    std::array<Forecast, MAX_FORECASTS> forecasts_{};
    int next_{ 0 };
    int last_tick_{ -1 };
    int last_forecast_{ -1 };
    Vec3 last_origin_{ 0.0f, 0.0f, 0.0f };

    static float PriorSqr(int horizon, float cap, float interval)
    {
        const float error = PRIOR_SPEED_ERROR * cap * interval * HORIZONS[horizon];
        return error * error;
    }

public:
    void Clear()
    {
        *this = Scoreboard{};
    }

    void CancelPending()
    {
        for (auto &forecast : forecasts_)
            forecast.pending = 0;
        last_forecast_ = -1;
    }

    void Observe(int tick, const Vec3 &origin)
    {
        if (last_tick_ >= 0 && tick > last_tick_)
        {
            for (Forecast &forecast : forecasts_)
            {
                while (forecast.pending)
                {
                    const int horizon = HORIZON_COUNT - forecast.pending;
                    const int due     = forecast.tick + HORIZONS[horizon];
                    if (due > tick)
                        break;
                    forecast.pending--;
                    if (due <= last_tick_)
                        continue;
                    const float fraction = static_cast<float>(due - last_tick_) / static_cast<float>(tick - last_tick_);
                    const Vec3 actual  = last_origin_ + (origin - last_origin_) * fraction;
                    const float baseline = (forecast.points[0][horizon] - actual).Length2DSqr();
                    for (int i = 0; i < STRATEGY_COUNT; i++)
                    {
                        if (!forecast.valid[i])
                            continue;
                        Error &error = errors_[i][horizon];
                        error.sum    = error.sum * ERROR_KEEP + (forecast.points[i][horizon] - actual).Length2DSqr();
                        error.baseline = error.baseline * ERROR_KEEP + baseline;
                        error.weight = error.weight * ERROR_KEEP + 1.0f;
                    }
                }
            }
        }
        last_tick_   = tick;
        last_origin_ = origin;
    }

    bool WantsForecast(int tick) const
    {
        return last_forecast_ < 0 || tick - last_forecast_ >= FORECAST_INTERVAL;
    }

    void Add(Forecast forecast)
    {
        forecast.pending  = HORIZON_COUNT;
        last_forecast_    = forecast.tick;
        forecasts_[next_] = forecast;
        next_             = (next_ + 1) % MAX_FORECASTS;
    }

    float Score(Strategy strategy, float cap, float interval) const
    {
        float score = PRIOR_WEIGHT, baseline = PRIOR_WEIGHT;
        for (int i = 0; i < HORIZON_COUNT; i++)
        {
            const Error &error = errors_[static_cast<int>(strategy)][i];
            const float scale  = std::max(PriorSqr(i, cap, interval), 1.0f);
            score += error.sum / scale;
            baseline += error.baseline / scale;
        }
        return score / baseline;
    }
};

class HitRecord
{
    struct Expected
    {
        int tick{ 0 };
        int pending{ 0 };
        bool ground{ false };
        std::array<Vec3, HORIZON_COUNT> points{};
    };

    struct Misses
    {
        std::array<Vec3, HIT_SAMPLES> samples{};
        int size{ 0 };
        int next{ 0 };

        void Push(const Vec3 &miss)
        {
            samples[next] = miss;
            next          = (next + 1) % HIT_SAMPLES;
            size          = std::min(size + 1, HIT_SAMPLES);
        }
    };

    std::array<std::array<Misses, HORIZON_COUNT>, 2> misses_{};
    std::array<Expected, MAX_FORECASTS> expected_{};
    int next_{ 0 };
    int last_tick_{ -1 };
    int last_expected_{ -1 };
    Vec3 last_origin_{ 0.0f, 0.0f, 0.0f };

    template <typename Worth> float At(bool ground, int horizon, float ticks, float prior, Worth worth) const
    {
        const Misses &misses = misses_[ground][horizon];
        const float scale    = ticks / static_cast<float>(HORIZONS[horizon]);
        float sum            = prior * HIT_PRIOR_WEIGHT;
        for (int i = 0; i < misses.size; i++)
            sum += worth(misses.samples[i] * scale);
        return sum / (static_cast<float>(misses.size) + HIT_PRIOR_WEIGHT);
    }

public:
    void Clear()
    {
        *this = HitRecord{};
    }

    void CancelPending()
    {
        for (auto &expected : expected_)
            expected.pending = 0;
        last_tick_ = last_expected_ = -1;
    }

    void Observe(int tick, const Vec3 &origin)
    {
        if (last_tick_ >= 0 && tick > last_tick_)
        {
            for (Expected &expected : expected_)
            {
                while (expected.pending)
                {
                    const int horizon = HORIZON_COUNT - expected.pending;
                    const int due     = expected.tick + HORIZONS[horizon];
                    if (due > tick)
                        break;
                    expected.pending--;
                    const float fraction = static_cast<float>(due - last_tick_) / static_cast<float>(tick - last_tick_);
                    misses_[expected.ground][horizon].Push(last_origin_ + (origin - last_origin_) * fraction - expected.points[horizon]);
                }
            }
        }
        last_tick_   = tick;
        last_origin_ = origin;
    }

    bool WantsForecast(int tick) const
    {
        return last_expected_ < 0 || tick - last_expected_ >= FORECAST_INTERVAL;
    }

    void Expect(int tick, bool ground, const std::array<Vec3, HORIZON_COUNT> &points)
    {
        last_expected_   = tick;
        expected_[next_] = { tick, HORIZON_COUNT, ground, points };
        next_            = (next_ + 1) % MAX_FORECASTS;
    }

    static float PriorError(bool ground, float ticks, float speed, float interval)
    {
        const float moving = std::clamp(speed / HIT_PRIOR_SPEED, 0.0f, 1.0f);
        return std::max((HIT_PRIOR_IDLE + ((ground ? HIT_PRIOR_GROUND : HIT_PRIOR_AIR) - HIT_PRIOR_IDLE) * moving) * interval * ticks, BASE_POSITION_ERROR);
    }

    template <typename Prior, typename Worth> float Expectation(bool ground, float ticks, float speed, float interval, Prior prior, Worth worth) const
    {
        if (ticks <= 0.0f)
            return worth(Vec3(0.0f, 0.0f, 0.0f));
        const float assumed = prior(PriorError(ground, ticks, speed, interval));
        int horizon         = 0;
        while (horizon < HORIZON_COUNT - 1 && ticks > static_cast<float>(HORIZONS[horizon]))
            horizon++;
        const float later = At(ground, horizon, ticks, assumed, worth);
        if (!horizon || ticks >= static_cast<float>(HORIZONS[horizon]))
            return later;
        const float from = static_cast<float>(HORIZONS[horizon - 1]);
        const float share = (ticks - from) / (static_cast<float>(HORIZONS[horizon]) - from);
        return At(ground, horizon - 1, ticks, assumed, worth) * (1.0f - share) + later * share;
    }
};

inline Strategy Choose(const Scoreboard &scores, const std::array<bool, STRATEGY_COUNT> &available, float cap, float interval)
{
    Strategy best = Strategy::Decay;
    if (cap <= 0.0f)
        return best;
    float best_score = scores.Score(best, cap, interval) * SWITCH_MARGIN;
    for (int i = 0; i < STRATEGY_COUNT; i++)
    {
        const Strategy strategy = static_cast<Strategy>(i);
        if (!available[i] || strategy == Strategy::Decay)
            continue;
        if (const float score = scores.Score(strategy, cap, interval); score < best_score)
        {
            best       = strategy;
            best_score = score;
        }
    }
    return best;
}
}
