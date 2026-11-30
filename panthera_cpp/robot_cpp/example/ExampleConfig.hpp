#pragma once
#include <cstdlib>
#include <string>
#include <filesystem>
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#endif
// The PowerShell launcher passes an absolute path without changing the user's YAML.
inline std::string pantheraExampleConfig() {
    const char *p = std::getenv("PANTHERA_EXAMPLE_CONFIG");
    if(p && *p) return p;
#ifdef _WIN32
    wchar_t module[32768];
    GetModuleFileNameW(nullptr,module,32768);
    auto local=std::filesystem::path(module).parent_path()/"robot_param"/"Follower.yaml";
    if(std::filesystem::exists(local))return local.u8string();
#endif
    return "../robot_param/Follower.yaml";
}
inline bool pantheraInteractiveApproved(){return std::getenv("PANTHERA_INTERACTIVE_APPROVED")!=nullptr;}
inline std::string pantheraChooseTrajectory(){
#ifdef _WIN32
    wchar_t path[32768]={};OPENFILENAMEW dialog{};dialog.lStructSize=sizeof(dialog);
    dialog.hwndOwner=GetConsoleWindow();dialog.lpstrFile=path;dialog.nMaxFile=32768;
    dialog.lpstrFilter=L"Trajectory JSONL\0*.jsonl\0All files\0*.*\0";
    dialog.lpstrTitle=L"选择回放轨迹";dialog.Flags=OFN_FILEMUSTEXIST|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR;
    if(GetOpenFileNameW(&dialog))return std::filesystem::path(path).u8string();
#endif
    return {};
}
