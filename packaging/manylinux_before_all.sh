#!/bin/sh
# System packages for the mesh-tools wheels in the manylinux_2_28 container (AlmaLinux 8),
# run once per container by cibuildwheel (CIBW_BEFORE_ALL_LINUX): what the viewer needs to build.
# The Vulkan loader is not bundled into the wheels (it comes with the user's graphics driver).
set -eu

dnf install -y --enablerepo=powertools \
    vulkan-headers vulkan-loader-devel \
    libX11-devel libXext-devel libXrandr-devel libXcursor-devel libXi-devel libXScrnSaver-devel \
    libXtst-devel libxkbcommon-devel wayland-devel wayland-protocols-devel mesa-libEGL-devel

# A shader compiler (glslc or glslangValidator): EPEL's glslang, else built from source.
if ! { dnf install -y epel-release && dnf install -y glslang; }; then
    git clone --depth 1 --branch 14.3.0 https://github.com/KhronosGroup/glslang /tmp/glslang
    cmake -S /tmp/glslang -B /tmp/glslang/build -DCMAKE_BUILD_TYPE=Release -DENABLE_OPT=OFF \
        -DGLSLANG_TESTS=OFF -DENABLE_GLSLANG_BINARIES=ON -DCMAKE_INSTALL_PREFIX=/usr/local
    cmake --build /tmp/glslang/build --target install -j "$(nproc)"
fi
glslangValidator --version | head -1
