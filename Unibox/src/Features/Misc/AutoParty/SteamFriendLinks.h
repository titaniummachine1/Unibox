#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

// GOsteam's existing control protocol, not a replacement Steam client.
namespace SteamFriendLinks
{
struct Link
{
    uint32_t account = 0;
    std::string url;
};

struct Result
{
    uint32_t self = 0;
    uint32_t added = 0;
    std::string localLink;
    std::string error; // Sanitized: never contains an invite token or daemon reply.
    bool daemonUnavailable = false; // Manual commands may request Steam's browser instead.
};

uint32_t LinkAccount(std::string_view url);
uint32_t GroupHost(std::vector<uint32_t> accounts, uint32_t self, int maximum);
// Blocking, bounded local I/O. Call from a joined worker, never the game thread.
Result Exchange(uint32_t self, bool createLink, Link redeem = {});
}
