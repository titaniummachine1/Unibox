#pragma once

// Newest first. Velocity is the displacement over the packet's ticks, divided
// by that interval. Yaw is the eye angle at the END of the interval.
namespace target_input
{
struct Sample
{
    float x, y, speed, yaw, cap;
    int ticks;
    bool ground, blocked;
};

struct Physics
{
    float dt, friction, stop_speed, accelerate, air_cap;
    float back_scale{ 0.9f }, back_min{ 100 };
    float air_accelerate{ 10 }, jump_speed{ 289 }, gravity{ 800 };
};

// Eight view-relative directions in 45 degree increments, plus key release.
constexpr int release = 8;
inline float yaw(int key) { return (key > 4 ? key - 8 : key) * 45.0f; }
inline bool mirrored(int a, int b) { return a > 0 && a < release && a + b == 8 && a != b; }
struct Pattern
{
    int key[4]{}, duration[4]{};
    int count{}, age{};
    float turn{};
    bool air{};
    int flight{};

    bool airborne(int tick) const
    {
        return flight ? (age + tick) % (duration[0] + duration[1] + duration[2]) < flight : air;
    }

    int at(int tick) const
    {
        if (count <= 1)
            return key[0];
        int remaining = age + tick;
        int i = 0;
        while (remaining >= duration[i])
        {
            remaining -= duration[i];
            i = (i + 1) % count;
        }
        return key[i];
    }

    float advance(int action) const
    {
        return air && action == 6 ? -turn : turn;
    }
};

inline float magnitude(float x) { return x < 0 ? -x : x; }
inline float delta(float a, float b)
{
    const float d = a - b;
    return d > 180 ? d - 360 : d < -180 ? d + 360 : d;
}

inline bool valid(const Sample &s, float cap, int max_ticks = 3)
{
    return !s.blocked && s.ticks >= 1 && s.ticks <= max_ticks && magnitude(s.cap - cap) <= 1 &&
           magnitude(s.yaw) <= 360 && magnitude(s.x) < 10000 && magnitude(s.y) < 10000 && s.speed >= 0 && s.speed < 10000;
}

constexpr int max_jump_gap = 5;
constexpr float origin_cell = 0.125f;
struct JumpSample
{
    float z;
    int ticks;
    bool ground, ducked, wall, reset;
};

struct Hop
{
    int delay{ -1 }, grounded{}, limit{};
    struct Takeoff
    {
        int index{}, age{}, ground_prefix{}, landing_suffix{};
    } takeoff[3]{};
};

inline float jump_rise(int ticks, float dt, float jump_speed, float gravity)
{
    return dt * ticks * (jump_speed - gravity * dt * (ticks + 1) * 0.5f);
}

inline int jump_ticks(float dz, int gap, float dt, float jump_speed, float gravity, float tolerance = 0.5f)
{
    if (gap > max_jump_gap || !(dt > 0 && jump_speed > 0 && gravity > 0))
        return 0;
    for (int air = gap; air > 0; --air)
        if (magnitude(dz - jump_rise(air, dt, jump_speed, gravity)) <= tolerance)
            return air;
    return 0;
}

// A single landing snapshot can be up to two units above the floor. If a
// walk tick is hidden before takeoff, require the next observed air interval
// to confirm the rise independently of that uncertain starting height.
template<class Read>
int settled_jump_ticks(int count, int first, Read read, float dt, float jump_speed, float gravity)
{
    if (first < 1 || first + 2 >= count)
        return 0;
    const auto launch = read(first), ground = read(first + 1);
    if (launch.ticks < 2 || launch.ticks > max_jump_gap || ground.ticks < 1 || ground.ticks > max_jump_gap || ground.wall)
        return 0;
    const auto before = read(first + 2), next = read(first - 1);
    if (before.ground || before.ducked || before.reset || before.wall || !(before.z > ground.z) ||
        next.ground || next.ducked || next.reset || next.wall || next.ticks < 1 || next.ticks > max_jump_gap)
        return 0;
    int match = 0;
    for (int air = 1; air < launch.ticks; ++air)
    {
        const float rise = jump_rise(air, dt, jump_speed, gravity);
        const float drop = rise - (launch.z - ground.z);
        const float expected = jump_rise(air + next.ticks, dt, jump_speed, gravity) - rise;
        if (drop > 0 && drop <= 2 && magnitude(next.z - launch.z - expected) <= origin_cell)
        {
            if (match)
                return 0;
            match = air;
        }
    }
    return match;
}

// The velocity fit already found the oldest uninterrupted air sample. Use
// the jump impulse only if every height since launch fits within one network
// cell. Differencing two rounded heights can lose up to 0.125 / dt units/s.
template<class Read>
bool takeoff_velocity(float &velocity, int count, int first, Read read, float dt, float jump_speed, float gravity)
{
    if (first < 0 || first >= count - 1 || !(dt > 0 && jump_speed > 0 && gravity > 0))
        return false;
    const JumpSample ground = read(first + 1);
    if (!ground.ground || ground.ducked || ground.reset || ground.wall)
        return false;
    const JumpSample launch = read(first);
    if (launch.ground || launch.ducked || launch.wall || launch.reset)
        return false;
    float floor = ground.z;
    int ticks = jump_ticks(launch.z - floor, launch.ticks, dt, jump_speed, gravity, origin_cell);
    if (!ticks)
    {
        ticks = settled_jump_ticks(count, first, read, dt, jump_speed, gravity);
        if (!ticks)
            return false;
        floor = launch.z - jump_rise(ticks, dt, jump_speed, gravity);
    }
    for (int i = first - 1; i >= 0; --i)
    {
        const JumpSample s = read(i);
        if (s.ground || s.ducked || s.wall || s.reset || s.ticks < 1 || s.ticks > max_jump_gap)
            return false;
        ticks += s.ticks;
        if (!(magnitude(s.z - floor - jump_rise(ticks, dt, jump_speed, gravity)) <= origin_cell))
            return false;
    }
    velocity = jump_speed - gravity * dt * (ticks + 0.5f);
    return true;
}

// A ground update may arrive several ticks after landing. Extrapolate the
// last falling interval to the two-unit ground probe. Keep the observed tick
// if rounding could put the crossing on either side of a tick boundary.
inline int after_landing(JumpSample older, JumpSample air, JumpSample ground, float dt, float gravity)
{
    if (older.ground || air.ground || !ground.ground || older.reset || air.reset || ground.reset ||
        older.ducked || air.ducked || ground.ducked || older.wall || air.wall || ground.wall ||
        air.ticks < 1 || air.ticks > max_jump_gap || ground.ticks > max_jump_gap || !(older.z > air.z && air.z > ground.z + 2))
        return 0;
    const float step = (air.z - older.z) / air.ticks;
    for (int t = 1; t < ground.ticks; ++t)
    {
        const float h = air.z - ground.z + t * (step - 0.5f * gravity * dt * dt * (air.ticks + t));
        const float error = origin_cell * (1 + float(t) / air.ticks);
        if (h <= 2 + error)
            return h < 2 - error && h >= -2 ? ground.ticks - t : 0;
    }
    return 0;
}

template<class Read>
Hop hop(int count, Read read, int max_gap, float dt, float jump_speed, float gravity)
{
    if (!(dt > 0 && jump_speed > 0 && gravity > 0))
        return {};
    int stays[16]{}, n = 0, elapsed = 0, start = 0, age = 0, latest = -1, departures = 0, suffix = 0;
    JumpSample newer{};
    bool jumped = false;
    Hop out{};
    for (int i = 0; i < count && n < 16; ++i)
    {
        const auto s = read(i);
        if (s.reset || s.ticks > max_gap || (s.ticks < 1 && i + 1 < count))
            break;
        if (s.ground && !newer.ground)
        {
            start = i;
            int air = jump_ticks(newer.z - s.z, newer.ticks, dt, jump_speed, gravity);
            if (!air)
                air = settled_jump_ticks(count, i - 1, read, dt, jump_speed, gravity);
            jumped = air && !newer.ducked && !s.ducked && !newer.wall && !s.wall;
            const int prefix = newer.ticks - air;
            age = elapsed - prefix;
            if (i && departures < 3)
            {
                if (jumped)
                    out.takeoff[departures] = { i, age, prefix, suffix };
                ++departures;
            }
        }
        if (s.ground && !start)
            out.grounded = elapsed + 1;
        if (!s.ground && newer.ground)
        {
            suffix = newer.ticks > 1 && i + 1 < count ? after_landing(read(i + 1), s, newer, dt, gravity) : 0;
            if (!start)
                out.grounded += suffix;
            if (jumped)
            {
                if (!n)
                    latest = age;
                const int stay = elapsed - newer.ticks + suffix - age + 1;
                int j = n++;
                while (j && stays[j - 1] > stay)
                    stays[j] = stays[j - 1], --j;
                stays[j] = stay;
            }
        }
        elapsed += s.ticks;
        newer = s;
    }
    if (n < 2)
        return {};
    const int delay = stays[n - 1] - stays[0] == 2 ? stays[0] + 1 : stays[n / 2];
    if (delay > 12 || dt * (latest - delay) > 2 * jump_speed / gravity || (out.grounded > delay + 4 && out.grounded > delay * 2))
        return {};
    out.delay = delay;
    out.limit = n >= 3 ? 3 : 2;
    return out;
}

inline float friction_drop(float speed, const Physics &p, float dt)
{
    return p.friction * dt * (speed > p.stop_speed ? speed : p.stop_speed);
}

inline float coast_scale(const Sample &b, const Physics &p, float dt)
{
    const float drop = friction_drop(b.speed, p, dt);
    return b.speed > drop ? 1 - drop / b.speed : 0;
}

// The lateral projection can contain rounding error on both coordinate axes.
constexpr float side_tolerance = 1.5f * origin_cell;

// Tick zero is takeoff. Subsequent ticks use the previous CategorizePosition
// speed before FinishGravity. While rising slowly, air control is reduced.
inline float turn_step(float speed, int tick, float gain, const Physics &p)
{
    const float vz = p.jump_speed - p.gravity * p.dt * tick;
    speed -= gain * (tick > 0 && vz > 0 && vz <= 250 ? 0.25f : 1.0f);
    return speed < -p.air_cap ? -p.air_cap : speed;
}

// Count walking ticks before release. The packet can start with the landing
// at air speed, or end with the opposite key held after the next takeoff.
inline int ground_press(const Sample &s, float side, int walk, bool holding, float &speed, const Physics &p)
{
    const int air = s.ground ? 0 : s.ticks - walk;
    const int limit = holding ? walk : 0;
    float best = 1e30f, end = speed;
    int held = 0;
    for (int press = 0; press <= limit; ++press)
    {
        float v = speed, sum = p.air_cap * (s.ticks - walk - air);
        for (int t = 0; t < walk; ++t)
        {
            v -= friction_drop(v, p, p.dt);
            if (v < 0)
                v = 0;
            if (t < press)
                v += p.accelerate * p.dt * s.cap;
            if (v > s.cap)
                v = s.cap;
            sum += v;
        }
        for (int t = 0; t < air; ++t)
        {
            v = turn_step(v, t, p.air_accelerate * s.cap * p.dt, p);
            sum += v;
        }
        const float error = magnitude(sum - side * s.ticks) * p.dt;
        if (error < best)
        {
            best = error;
            end = v;
            held = press;
        }
    }
    speed = end;
    return best <= side_tolerance ? held : -1;
}

// A packet near the air cap can still include part of the turn. Fit the
// switch across both bounding packets and the intervening displacements.
template<class Read, class Lateral>
int air_reversal(int older, int newer, int begin, int end, int sign, Read read, Lateral lateral, const Physics &p, int expected = -1)
{
    if (end - begin > 4 * max_jump_gap)
        return -1;
    const float gain = p.air_accelerate * read(older).cap * p.dt;
    const int low = expected < 0 ? begin : expected - 2;
    const int high = expected < 0 ? end - 1 : expected + 2;
    int best = -1;
    float error = 1e30f;
    for (int held = low; held <= high; ++held)
    {
        int tick = begin;
        float speed = p.air_cap, sum = 0;
        for (int t = held; t < begin && speed > -p.air_cap; ++t)
            speed = turn_step(speed, t, gain, p);
        for (int i = older; i >= newer; --i)
        {
            const Sample s = read(i);
            float packet = 0;
            for (int t = 0; t < s.ticks; ++t, ++tick)
            {
                if (tick >= held)
                    speed = turn_step(speed, tick, gain, p);
                packet += speed;
            }
            const float residual = magnitude(packet - sign * lateral(s) * s.ticks) * p.dt;
            if (residual > side_tolerance)
                break;
            sum += residual;
            if (i == newer && sum < error)
            {
                best = held;
                error = sum;
            }
        }
    }
    return best;
}

template<class Read, class Direction>
Pattern hop_strafe(int count, Read read, Direction direction, const Physics &p, const Hop &hop)
{
    const int delay = hop.delay;
    const auto &takeoff = hop.takeoff;
    if (delay < 1 || delay > 12 || takeoff[0].index < 1 || takeoff[1].index <= takeoff[0].index ||
        takeoff[2].index <= takeoff[1].index || takeoff[2].index >= count ||
        !(p.dt > 0 && p.air_cap > 0 && p.air_accelerate > 0 && p.accelerate > 0 && p.friction > 0))
        return {};
    const int span = takeoff[2].age - takeoff[0].age;
    const int packets = takeoff[2].index - takeoff[0].index;
    const int cadence = (span + packets / 2) / packets;
    const int max_ticks = cadence >= 4 ? max_jump_gap : cadence >= 3 ? 4 : 3;
    const int max_air_ticks = cadence >= 2 ? max_ticks + 1 : max_ticks;
    const Sample newest = read(0);
    if (!(newest.cap > 0) || !valid(newest, newest.cap, max_air_ticks))
        return {};
    const auto eye = direction(newest.yaw);
    const auto lateral = [&](const Sample &s) { return s.y * eye.x - s.x * eye.y; };
    const auto capped = [&](const Sample &s) {
        return !s.ground && magnitude(magnitude(lateral(s)) - p.air_cap) * p.dt * s.ticks <= side_tolerance;
    };
    const int age = takeoff[0].age;
    for (int i = 0; i <= takeoff[2].index; ++i)
    {
        const Sample s = read(i);
        if (!valid(s, newest.cap, max_air_ticks) || magnitude(delta(newest.yaw, s.yaw)) > 2 || magnitude(s.x * eye.x + s.y * eye.y) > p.air_cap)
            return {};
        if (s.ticks > max_ticks)
        {
            if (i == takeoff[2].index || !capped(s))
                return {};
            const Sample previous = read(i + 1);
            if (!capped(previous) || lateral(previous) * lateral(s) <= 0)
                return {};
        }
    }
    Pattern out{};
    for (int n = 2; n > 0; --n)
    {
        const int period = takeoff[n].age - takeoff[n - 1].age;
        int first = 0, last = 0, reversal = 0, aligned = 0, flight = 0, held = 0, ticks = -takeoff[n].ground_prefix;
        bool reversed = false;
        float speed = p.air_cap;
        for (int i = takeoff[n].index - 1; i >= takeoff[n - 1].index; --i)
        {
            const Sample a = read(i);
            ticks += a.ticks;
            const float side = lateral(a);
            if (a.ground)
            {
                if (!reversed)
                    return {};
                const int walk = flight ? a.ticks : takeoff[n].landing_suffix;
                if (!flight)
                    flight = held = ticks - walk;
                const int press = ground_press(a, -first * side, walk, held == ticks - walk, speed, p);
                if (press < 0)
                    return {};
                held += press;
                aligned += a.ticks - walk;
                continue;
            }
            // A late ground release can carry the old direction through
            // the first few air ticks, even at the opposite speed cap.
            if (ticks - a.ticks < 4 || !capped(a))
                continue;
            aligned += a.ticks;
            if (!first)
                first = side > 0 ? 1 : -1;
            if (first * side > 0)
            {
                if (reversed)
                    return {};
                last = i;
                reversal = ticks;
            }
            else if (!reversed)
            {
                const int turn = air_reversal(last, i, reversal - read(last).ticks, ticks, first, read, lateral, p);
                if (turn >= 0)
                {
                    aligned += ticks - a.ticks - reversal;
                    reversal = turn;
                }
                reversed = true;
            }
        }
        if (!reversed || reversal < 6 || flight - reversal < 6 || aligned * 4 < flight * 3 || magnitude(float(period - flight + 1 - delay)) > 1)
            return {};
        const auto &next = takeoff[n - 1];
        if (held == ticks && next.ground_prefix)
        {
            const Sample launch = read(next.index - 1);
            const int press = ground_press(launch, -first * lateral(launch), next.ground_prefix, true, speed, p);
            if (press < 0)
                return {};
            held += press;
        }
        const int key = first > 0 ? 2 : 6;
        int coast = period - held;
        if (n == 1)
        {
            if (out.key[0] != key || out.flight != flight || magnitude(float(out.duration[0] - reversal)) > 2 || magnitude(float(out.duration[2] - coast)) > 1)
                return {};
            reversal += (out.duration[0] - reversal) / 2;
            coast = (out.duration[2] + coast + 1) / 2;
            if (coast >= delay)
                coast = delay - 1;
        }
        out = { { key, 8 - key, release }, { reversal, flight + delay - 1 - coast - reversal, coast }, coast ? 3 : 2, age, 0, true, flight };
    }
    if (age < 1 || age > out.flight + delay - 1 || newest.ground != (age >= out.flight))
        return {};
    if (age - newest.ticks >= 4 && !newest.ground)
    {
        const int sign = out.key[0] == 2 ? 1 : -1;
        if (air_reversal(0, 0, age - newest.ticks, age, sign, read, lateral, p, out.duration[0]) < 0)
            return {};
    }
    return out;
}

template<class Direction>
int ground_key(const Sample &a, const Sample &b, const Physics &p, Direction forward)
{
    const float dt = (a.ticks + b.ticks) * 0.5f * p.dt;
    const float keep = coast_scale(b, p, dt);
    const float vx = b.x * keep, vy = b.y * keep;
    const float dx = a.x - vx, dy = a.y - vy;
    const float noise = origin_cell / (p.dt * a.ticks);
    float best = dx * dx + dy * dy;
    // Adjacent velocity estimates share a quantized endpoint. It can produce
    // a false release every few ticks at full speed. Summing displacements
    // cancels that endpoint; the remaining XY uncertainty is sqrt(2) cells.
    const float sx = a.x * a.ticks + b.x * b.ticks, sy = a.y * a.ticks + b.y * b.ticks;
    const float full = a.cap * (a.ticks + b.ticks) - 1.41421356f * origin_cell / p.dt;
    const bool cruising = full > 0 && sx * sx + sy * sy >= full * full && b.speed - b.speed * keep > noise;
    if (cruising && best < 2 * noise * noise)
        best = 2 * noise * noise;
    else if (best <= noise * noise)
        return release;
    constexpr float axis[] = { 1, 0.70710678f, 0, -0.70710678f, -1, -0.70710678f, 0, 0.70710678f };
    int action = release;
    const float gain = p.accelerate * dt * a.cap;
    const float cap2 = a.cap * a.cap;
    for (int k = 0; k < release; ++k)
    {
        const float x = forward.x * axis[k] - forward.y * axis[(k + 6) % 8];
        const float y = forward.y * axis[k] + forward.x * axis[(k + 6) % 8];
        const float missing = a.cap - vx * x - vy * y;
        const float push = missing <= 0 ? 0 : missing < gain ? missing : gain;
        float ex = vx + x * push, ey = vy + y * push;
        if (ex * ex + ey * ey > cap2)
        {
            // Project out excess radial speed at the cap. The tangential
            // residual still distinguishes a turn from holding the old key.
            const float excess = (ex * a.x + ey * a.y) / cap2 - 1;
            if (excess > 0)
                ex -= excess * a.x, ey -= excess * a.y;
        }
        if (p.back_scale < 1 && ex * ex + ey * ey > p.back_min * p.back_min)
        {
            const float back = -p.back_scale * a.cap - (ex * forward.x + ey * forward.y);
            if (back > 0)
                ex += back * forward.x, ey += back * forward.y;
        }
        ex -= a.x;
        ey -= a.y;
        const float error = ex * ex + ey * ey;
        if (error < best)
            best = error, action = k;
    }
    return best <= (gain + 2 * noise) * (gain + 2 * noise) ? action : -1;
}

// A new direction or release can be visible in acceleration while the old
// velocity still dominates the fit. Require two independent gaps of evidence.
template<class Read, class Direction>
int transition(int count, Read read, Direction direction, const Physics &p)
{
    if (count < 4 || !(p.dt > 0 && p.accelerate > 0 && p.friction > 0))
        return -1;
    const Sample a = read(0), b = read(1), c = read(2);
    if (!(a.cap > 0) || !a.ground || !b.ground || !c.ground || !valid(a, a.cap) || !valid(b, a.cap) || !valid(c, a.cap) ||
        magnitude(delta(a.yaw, b.yaw)) > 5 * a.ticks || magnitude(delta(b.yaw, c.yaw)) > 5 * b.ticks)
        return -1;
    const int key = ground_key(a, b, p, direction(a.yaw));
    if (key < 0 || key != ground_key(b, c, p, direction(b.yaw)))
        return -1;
    const float noise = origin_cell / p.dt;
    if (key == release)
        return c.speed - a.speed > 2 * noise && a.speed < b.speed && b.speed < c.speed ? key : -1;
    const auto wish = direction(a.yaw + yaw(key));
    const float along = (a.x - c.x) * wish.x + (a.y - c.y) * wish.y;
    const float before = c.x * wish.x + c.y * wish.y;
    return along > 3 * noise && before < 0.75f * c.speed ? key : -1;
}

// A run that reaches the oldest sample is incomplete. Use only runs bounded
// by two changes, allowing different dwell times for each key in the cycle.
struct Run { int key, ticks; };

inline Pattern cycle(const Run *runs, int complete, float turn)
{
    for (int n = 2; n <= 4 && complete >= 2 * n; ++n)
    {
        Pattern out{};
        out.count = n;
        out.age = runs[0].ticks;
        out.turn = turn;
        bool matched = true;
        for (int i = 0; i < n; ++i)
        {
            const Run &a = runs[n - i], &b = runs[2 * n - i];
            if (a.key != b.key || a.ticks < 5 || b.ticks < 5 || magnitude(float(a.ticks - b.ticks)) > 3)
            {
                matched = false;
                break;
            }
            out.key[i] = a.key;
            out.duration[i] = (a.ticks + b.ticks + 1) / 2;
            // Two similar pairs occur by chance in jittery strafes. Use a
            // third repetition as a cross-check when history reaches it.
            if (n == 2 && complete >= 6 && mirrored(runs[0].key, runs[1].key))
            {
                const Run &c = runs[3 * n - i];
                if (c.key != a.key || c.ticks < 5 || magnitude(float(c.ticks - out.duration[i])) > 3)
                {
                    matched = false;
                    break;
                }
            }
        }
        if (matched && out.key[0] == runs[0].key && out.age <= out.duration[0] + 2)
            return out;
    }
    return {};
}

template<class Read, class Direction>
Pattern ground(int count, Read read, Direction direction, const Physics &p)
{
    if (count < 10 || !(p.dt > 0 && p.accelerate > 0 && p.friction > 0))
        return {};
    Sample a = read(0);
    const float cap = a.cap;
    if (!(cap > 0) || !valid(a, cap) || !a.ground)
        return {};
    Run runs[10]{};
    int n = 0, ticks = 0, turn_ticks = 0;
    float angle = 0;
    for (int i = 1; i + 1 < count && ticks < 210; ++i)
    {
        const Sample b = read(i);
        const float change = delta(a.yaw, b.yaw);
        if (!valid(b, cap) || !b.ground || magnitude(change) > 5 * a.ticks)
            break;
        const auto eye = direction(a.yaw - change * (a.ticks - 1) / (2 * a.ticks));
        const int key = ground_key(a, b, p, eye);
        if (key < 0)
            break;
        if (turn_ticks < 10)
            angle += change, turn_ticks += a.ticks;
        if (n && runs[n - 1].key != key)
        {
            // An interval straddling a switch can resemble a third key. Split
            // those ticks around the switch, or bridge a single noisy packet.
            if (n >= 2 && runs[n - 1].ticks <= 3)
            {
                const int gap = runs[n - 1].ticks;
                if (runs[n - 2].key == key)
                {
                    runs[n - 2].ticks += gap;
                    runs[--n] = {};
                }
                else
                {
                    int newer = (gap + 1) / 2;
                    // The first packet after a reversal still averages over
                    // the old acceleration. One tick of net impulse toward
                    // the new key puts the switch at the packet boundary.
                    const int next = runs[n - 2].key;
                    if (gap > 1 && runs[n - 1].key == release && magnitude(float(next - key)) == 4)
                    {
                        const auto packet = read(i - 2); // a is read(i - 1).
                        const auto wish = direction(packet.yaw + yaw(next));
                        const float keep = coast_scale(a, p, (a.ticks + gap) * 0.5f * p.dt);
                        const float impulse = (packet.x - a.x * keep) * wish.x + (packet.y - a.y * keep) * wish.y;
                        if (packet.ticks == gap && impulse > 0.5f * p.accelerate * cap * p.dt)
                            newer = gap;
                    }
                    runs[n - 2].ticks += newer;
                    runs[n - 1].ticks = gap - newer;
                }
            }
            else if (n == 10)
                break;
            else
                ++n;
        }
        if (!n)
            n = 1;
        runs[n - 1].key = key;
        runs[n - 1].ticks += a.ticks;
        ticks += a.ticks;
        a = b;
    }
    return cycle(runs, n - 2, turn_ticks ? angle / turn_ticks : 0);
}

// A held side key drives lateral speed toward the server's projected air
// speed cap. A view turn alone cannot establish that the player is strafing.
template<class Read, class Direction>
Pattern air(int count, Read read, Direction direction, const Physics &p)
{
    if (count < 4 || !(p.dt > 0 && p.air_cap > 0))
        return {};
    Sample a = read(0);
    const float cap = a.cap;
    if (!valid(a, cap) || a.ground || !(cap > 0))
        return {};
    int runs[3]{}, run = 0, ticks = 0, aligned = 0, recent = 0;
    float angle = 0, last = 0;
    Pattern out{};
    out.air = true;
    for (int i = 1; i < count; ++i)
    {
        const Sample b = read(i);
        const float change = delta(a.yaw, b.yaw);
        if (!valid(b, cap) || (a.ground && b.ground) || magnitude(change) > 12 * a.ticks)
            break;
        if (!change)
        {
            if (a.ticks != 2 || i + 1 >= count || !(last * delta(b.yaw, read(i + 1).yaw) < 0))
                break;
            ++runs[run];
            if (++run == 3)
                break;
            ++runs[run];
            last = -last;
            a = b;
            continue;
        }
        if (change * last < 0 && ++run == 3)
            break;
        if (!ticks)
            out.key[0] = change > 0 ? 2 : 6;
        const auto eye = direction(a.yaw - change * (a.ticks - 1) / (2 * a.ticks));
        const float side = (a.y * eye.x - a.x * eye.y) * (change > 0 ? 1 : -1);
        if (!a.ground && magnitude(side - p.air_cap) <= side_tolerance / (p.dt * a.ticks))
        {
            aligned += a.ticks;
            if (ticks < 5)
                recent += a.ticks;
        }
        runs[run] += a.ticks;
        ticks += a.ticks;
        angle += magnitude(change);
        last = change;
        a = b;
    }
    if (!ticks || aligned * 4 < ticks * 3 || angle < 0.35f * ticks)
        return {};
    out.turn = angle / ticks;
    const float difference = magnitude(float(runs[1] - runs[2]));
    if (run == 3 && runs[1] >= 6 && runs[2] >= 6 && (difference <= 2 || difference <= runs[1] / 5))
    {
        out.duration[0] = out.duration[1] = (runs[1] + runs[2] + 1) / 2;
        if (runs[0] <= out.duration[0] + read(0).ticks)
        {
            out.count = 2;
            out.key[1] = 8 - out.key[0];
            out.age = runs[0] < out.duration[0] ? runs[0] : out.duration[0];
            return out;
        }
    }
    if (run == 0 && ticks >= 9 && recent >= 2)
    {
        out.count = 1;
        return out;
    }
    return {};
}
} // namespace target_input
