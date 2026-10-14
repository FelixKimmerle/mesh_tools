#include "app/application.hpp"
#include "log/log.hpp"

#include <exception>

// Usage: mesh_viewer [mesh files...]
int main(int argc, char** argv)
{
    try
    {
        mesh_tools::viewer::ApplicationConfig config;
        config.window.title = "mesh_viewer";
        for (int i = 1; i < argc; ++i)
            config.files_to_open.emplace_back(argv[i]);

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
