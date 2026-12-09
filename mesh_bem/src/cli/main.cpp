// mesh_bem command line tool: a thin shell around mesh_tools::bem::app::run_command.
#include <mesh_bem/app/commands.hpp>
#include <mesh_bem/core/types.hpp>

#include <cstdio>
#include <string>

int main(int argc, char** argv)
{
    using namespace mesh_tools::bem;
    if (argc < 2 || std::string(argv[1]) == "help" || std::string(argv[1]) == "--help")
    {
        std::printf("%s", app::help().c_str());
        return argc < 2 ? 1 : 0;
    }
    try
    {
        std::string command = argv[1];
        app::Options options;
        if (command == "run")
        {
            if (argc < 3)
            {
                std::fprintf(stderr, "usage: mesh_bem run config.json\n");
                return 1;
            }
            options = app::options_from_json_file(argv[2]);
            MESH_BEM_CHECK(options.count("command"), "config file needs a \"command\" entry");
            command = options.at("command").back();
            // command line options override the file
            for (auto& [k, v] : app::parse_command_line(argc, argv, 3))
            {
                options[k] = v;
            }
        }
        else
        {
            options = app::parse_command_line(argc, argv, 1);
        }
        std::printf("%s\n", app::run_command(command, options).c_str());
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 2;
    }
}
