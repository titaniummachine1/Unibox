#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "Ws2_32.lib")
#else
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#include "SteamFriendLinks.h"
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace SteamFriendLinks
{
uint32_t LinkAccount(std::string_view url)
{
    constexpr std::string_view prefix = "https://s.team/p/";
    constexpr std::string_view alphabet = "bcdfghjkmnpqrtvw";
    if (url.size() > 256 || url.substr(0, prefix.size()) != prefix) return 0;
    url.remove_prefix(prefix.size());
    const auto slash = url.find('/');
    if (slash == std::string_view::npos || !slash || slash > 9) return 0;
    const auto token = url.substr(slash + 1);
    if (token.empty() || token.size() > 128) return 0;
    for (const unsigned char c : token)
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_')) return 0;
    uint64_t account = 0;
    size_t digits = 0;
    for (const char c : url.substr(0, slash))
    {
        if (c == '-') continue;
        const auto digit = c >= '0' && c <= '9' ? static_cast<size_t>(c - '0') : alphabet.find(c);
        if (digit == std::string_view::npos || ++digits > 8) return 0;
        account = (account << 4) | digit;
    }
    return digits && account <= UINT32_MAX ? static_cast<uint32_t>(account) : 0;
}

uint32_t GroupHost(std::vector<uint32_t> accounts, uint32_t self, int maximum)
{
    if (!self) return 0;
    accounts.push_back(self);
    std::erase(accounts, 0u);
    std::sort(accounts.begin(), accounts.end());
    accounts.erase(std::unique(accounts.begin(), accounts.end()), accounts.end());
    const size_t index = std::find(accounts.begin(), accounts.end(), self) - accounts.begin();
    const size_t size = static_cast<size_t>(std::clamp(maximum, 1, 6));
    return accounts[index / size * size];
}

namespace
{
#ifdef _WIN32
using Socket = SOCKET;
constexpr Socket invalid = INVALID_SOCKET;
struct Network
{
    WSADATA data{};
    bool ok = WSAStartup(MAKEWORD(2, 2), &data) == 0;
    ~Network() { if (ok) WSACleanup(); }
};
#else
using Socket = int;
constexpr Socket invalid = -1;
#endif

struct Connection
{
    Socket socket = invalid;
    ~Connection()
    {
        if (socket == invalid) return;
#ifdef _WIN32
        closesocket(socket);
#else
        close(socket);
#endif
    }
    bool Transfer(char* data, size_t count, bool writing)
    {
        while (count)
        {
#ifdef _WIN32
            const int n = writing ? send(socket, data, static_cast<int>(count), 0) : recv(socket, data, static_cast<int>(count), 0);
#else
            const auto n = writing ? send(socket, data, count, MSG_NOSIGNAL) : recv(socket, data, count, 0);
#endif
            if (n <= 0) return false;
            data += n;
            count -= static_cast<size_t>(n);
        }
        return true;
    }
};

bool Control(const std::string& command, std::string& reply)
{
    const char* configured = std::getenv("GOSTEAM_CTL");
    const auto directory = configured && *configured ? std::filesystem::path(configured) : std::filesystem::temp_directory_path();
#ifdef _WIN32
    Network network;
    if (!network.ok) return false;
    std::error_code fileError;
    if (std::filesystem::file_size(directory / "gosteam.endpoint", fileError) > 256 || fileError) return false;
#endif
    Connection conn;
#ifdef _WIN32
    std::ifstream endpoint(directory / "gosteam.endpoint");
    std::string address, token, extra;
    if (!(endpoint >> address >> token) || endpoint >> extra || address.size() > 32 || token.size() != 32) return false;
    for (const char c : token)
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    constexpr std::string_view loopback = "127.0.0.1:";
    if (address.compare(0, loopback.size(), loopback) != 0) return false;
    unsigned port = 0;
    const auto parsed = std::from_chars(address.data() + loopback.size(), address.data() + address.size(), port);
    if (parsed.ec != std::errc{} || parsed.ptr != address.data() + address.size() || !port || port > 65535) return false;
    conn.socket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (conn.socket == invalid) return false;
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(static_cast<u_short>(port));
    u_long nonblocking = 1;
    if (ioctlsocket(conn.socket, FIONBIO, &nonblocking)) return false;
    if (connect(conn.socket, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR)
    {
        if (WSAGetLastError() != WSAEWOULDBLOCK) return false;
        fd_set writable, failed;
        FD_ZERO(&writable); FD_ZERO(&failed);
        FD_SET(conn.socket, &writable); FD_SET(conn.socket, &failed);
        timeval timeout{ 2, 0 };
        if (select(0, nullptr, &writable, &failed, &timeout) <= 0 || FD_ISSET(conn.socket, &failed)) return false;
        int error = 0, length = sizeof(error);
        if (getsockopt(conn.socket, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&error), &length) || error) return false;
    }
    nonblocking = 0;
    if (ioctlsocket(conn.socket, FIONBIO, &nonblocking)) return false;
    const DWORD timeout = 5000;
    if (setsockopt(conn.socket, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout))
        || setsockopt(conn.socket, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout))) return false;
    token += '\n';
    char accepted[2]{};
    if (!conn.Transfer(token.data(), token.size(), true) || !conn.Transfer(accepted, sizeof(accepted), false) || std::memcmp(accepted, "ok", 2)) return false;
#else
    const std::string path = (directory / "gosteam.sock").string();
    sockaddr_un addr{};
    if (path.size() >= sizeof(addr.sun_path)) return false;
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
    conn.socket = socket(AF_UNIX, SOCK_STREAM, 0);
    if (conn.socket == invalid) return false;
    const timeval timeout{ 5, 0 };
    if (setsockopt(conn.socket, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout))
        || setsockopt(conn.socket, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout))) return false;
    if (connect(conn.socket, reinterpret_cast<sockaddr*>(&addr), sizeof(addr))) return false;
#endif
    std::string line = command + '\n';
    if (!conn.Transfer(line.data(), line.size(), true)) return false;
    reply.clear();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    char buffer[1024];
    while (reply.size() < 65536 && std::chrono::steady_clock::now() < deadline)
    {
        const int n = static_cast<int>(recv(conn.socket, buffer, sizeof(buffer), 0));
        if (!n)
        {
            while (!reply.empty() && (reply.back() == '\n' || reply.back() == '\r')) reply.pop_back();
            return true;
        }
        if (n < 0) return false;
        reply.append(buffer, static_cast<size_t>(n));
    }
    return false;
}
}

Result Exchange(uint32_t self, bool createLink, Link redeem)
{
    Result result;
    result.self = self;
    try
    {
        std::string reply;
        const uint64_t steamId = 0x0110000100000000ull | self;
        if (!self || !Control("steamid", reply) || reply != std::to_string(steamId))
        {
            result.daemonUnavailable = true;
            result.error = "Matching GOsteam daemon unavailable; check GOSTEAM_CTL";
        }
        else if (createLink)
        {
            if (Control("friend invite 200", reply) && reply.compare(0, 3, "ok ") == 0 && LinkAccount(std::string_view(reply).substr(3)) == self)
                result.localLink = reply.substr(3);
            else result.error = "GOsteam could not create a friend-invite link";
        }
        else if (redeem.account && redeem.account != self && LinkAccount(redeem.url) == redeem.account)
        {
            if (!Control("friend list", reply) || reply.compare(0, 6, "error:") == 0) result.error = "GOsteam friend roster unavailable";
            else
            {
                std::istringstream rows(reply);
                std::string row;
                while (std::getline(rows, row))
                {
                    uint64_t id = 0;
                    std::string relationship;
                    std::istringstream fields(row);
                    if (!(fields >> id >> relationship)) continue;
                    if (id != (0x0110000100000000ull | redeem.account)) continue;
                    if (relationship == "friend") { result.added = redeem.account; return result; }
                    if (relationship == "blocked" || relationship == "ignored" || relationship == "ignored-friend") return result;
                }
                if (Control("friend add " + redeem.url, reply) && (reply == "ok" || reply.compare(0, 3, "ok ") == 0))
                    result.added = redeem.account;
                else result.error = "GOsteam could not redeem the friend invite";
            }
        }
    }
    catch (...) { result.error = "GOsteam friend-link I/O failed"; }
    return result;
}
}
