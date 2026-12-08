// Portable environment lookup for tests: _dupenv_s on MSVC/Windows, std::getenv elsewhere.
#pragma once

#include <cstdlib>
#include <optional>
#include <string>

namespace rg_test {
inline std::optional<std::string> get_env(const char* name) {
#ifdef _WIN32
    char* buf = nullptr;
    std::size_t len = 0;
    if (_dupenv_s(&buf, &len, name) != 0 || buf == nullptr) return std::nullopt;
    std::string out = buf;
    std::free(buf);
    return out;
#else
    const char* v = std::getenv(name);
    if (v == nullptr) return std::nullopt;
    return std::string(v);
#endif
}
inline std::string env_or(const char* name, const std::string& fallback) {
    const auto v = get_env(name);
    return v ? *v : fallback;
}
} // namespace rg_test
