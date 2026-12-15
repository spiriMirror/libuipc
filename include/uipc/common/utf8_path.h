#pragma once
#include <filesystem>
#include <string>
#include <string_view>

namespace uipc::detail
{
// Python and the string-based I/O APIs pass UTF-8. On Windows a narrow
// filesystem path otherwise interprets those bytes in the system code page.
inline std::filesystem::path path_from_utf8(std::string_view text)
{
#if defined(_WIN32) && defined(__cpp_char8_t)
    return std::filesystem::path{std::u8string{text.begin(), text.end()}};
#elif defined(_WIN32)
    return std::filesystem::u8path(text.begin(), text.end());
#else
    return std::filesystem::path{text};
#endif
}

inline std::string path_to_utf8(const std::filesystem::path& path)
{
#ifdef _WIN32
    const auto bytes = path.u8string();
    return {bytes.begin(), bytes.end()};
#else
    return path.native();
#endif
}
}  // namespace uipc::detail
