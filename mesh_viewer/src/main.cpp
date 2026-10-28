#include "app/application.hpp"
#include "log/log.hpp"

#include <cstdio>
#include <exception>
#include <string_view>

// Usage: mesh_viewer [options] [mesh files...]
//   --screenshot <file.png>  save the 3D view once everything is loaded, then quit
//   --explode                start in the exploded view
//   --nodes                  start with nodes shown
//   --size <W>x<H>           window size (logical pixels), e.g. 2560x1600 for bigger screenshots
//   --filter <Type>          add a filter (e.g. Gradient, Glyphs) on the first mesh; repeat to
//                            chain filters, each on the first output of the previous one
int main(int argc, char** argv)
{
    try
    {
        mesh_tools::viewer::ApplicationConfig config;
        config.window.title = "mesh_viewer";
        for (int i = 1; i < argc; ++i)
        {
            const std::string_view arg = argv[i];
            if (arg == "--screenshot" && i + 1 < argc)
                config.screenshot = argv[++i];
            else if (arg == "--explode")
                config.explode = true;
            else if (arg == "--nodes")
                config.show_nodes = true;
            else if (arg == "--size" && i + 1 < argc)
            {
                int w = 0, h = 0;
                if (std::sscanf(argv[++i], "%dx%d", &w, &h) == 2 && w > 0 && h > 0)
                {
                    config.window.width = w;
                    config.window.height = h;
                }
            }
            else if (arg == "--filter" && i + 1 < argc)
                config.filters.emplace_back(argv[++i]);
            else
                config.files_to_open.emplace_back(arg);
        }

        mesh_tools::viewer::Application app(config);
        return app.run();
    }
    catch (const std::exception& e)
    {
        mesh_tools::logging::error("Fatal error: {}", e.what());
        mesh_tools::logging::Logger::instance().flush();
        return 1;
    }
}
