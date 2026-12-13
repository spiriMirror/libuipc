#pragma once
#include <fstream>
#include <uipc/common/json.h>
#include <uipc/common/utf8_path.h>

namespace uipc::backend::cuda
{
// A write to a physical state schedules a vertex refresh before the next
// collision pass. Preserve whether that update is pending across restart.
inline bool dump_vertex_update_flag(const std::string& path, bool dirty)
{
    std::ofstream file{uipc::detail::path_from_utf8(path),
                       std::ios::binary | std::ios::trunc};
    file.put(dirty ? '1' : '0');
    file.close();
    return static_cast<bool>(file);
}

inline bool load_vertex_update_flag(const std::string& path, const Json& metadata, bool& staged)
{
    if(!metadata.contains("vertex_update_flags"))
    {
        staged = false;
        return true;
    }
    if(metadata["vertex_update_flags"] != true)
        return false;
    std::ifstream file{uipc::detail::path_from_utf8(path), std::ios::binary};
    char          value;
    if(!file.get(value) || (value != '0' && value != '1')
       || file.peek() != std::char_traits<char>::eof() || file.bad())
        return false;
    staged = value == '1';
    return true;
}
}  // namespace uipc::backend::cuda
