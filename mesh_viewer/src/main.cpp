#include "app/cli.hpp"

#ifdef _WIN32
#include <windows.h>

#include <string>
#include <string_view>

namespace
{

// Started from Explorer (double click, "Open with") instead of a terminal: no console, or one that
// Windows opened just for this process. That one is closed, the app has its own log panel.
// (Windows 11 24H2 and newer do not open it in the first place: assets/mesh_viewer.manifest.)
bool detach_own_console()
{
    DWORD processes[2];
    const DWORD count = GetConsoleProcessList(processes, 2);
    if (count == 1)
    {
        FreeConsole();
        return true;
    }
    return count == 0 && GetStdHandle(STD_ERROR_HANDLE) == nullptr; // (else: output redirected)
}

} // namespace
#endif

// Options: mesh_viewer --help (src/app/cli.cpp).
int main(int argc, char** argv)
{
#ifdef _WIN32
    // With options it is a script or a shortcut that knows what it does: leave the console alone.
    bool options = false;
    for (int i = 1; i < argc; ++i)
    {
        options = options || std::string_view(argv[i]).starts_with("-");
    }
    const bool detached = !options && detach_own_console();
    std::string error;
    const int code = mesh_tools::viewer::run_cli(argc, argv, &error);
    if (detached && !error.empty())
    {
        MessageBoxA(nullptr, error.c_str(), "mesh_viewer", MB_OK | MB_ICONERROR); // nobody sees stderr
    }
    return code;
#else
    return mesh_tools::viewer::run_cli(argc, argv);
#endif
}
