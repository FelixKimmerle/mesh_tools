#include "app/cli.hpp"

// Options: mesh_viewer --help (src/app/cli.cpp).
int main(int argc, char** argv)
{
    return mesh_tools::viewer::run_cli(argc, argv);
}
