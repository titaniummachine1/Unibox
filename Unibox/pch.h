#pragma once
// Precompiled header for the fast build. Compiled once, then memory-mapped by
// every file that opts in (Unibox\PchAdoption.props).
//
// RULES: only stable headers that every file may see with identical settings.
// Nothing with per-file state, static data or implementation macros goes here.

// Project hub (SDK, signatures, netvars, math).
#include "src/SDK/SDK.h"

// (ImGui stays out: some files enable its math operators before including it.)

// Standard library.
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <cctype>
#include <cerrno>
#include <cfenv>
#include <cfloat>
#include <charconv>
#include <climits>
#include <cmath>
#include <compare>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <cwchar>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

