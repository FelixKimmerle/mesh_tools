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

# libdecor (window decorations on Wayland desktops that leave them to the application, e.g. GNOME):
# SDL is built with libdecor support only if it finds libdecor here; at run time it loads the
# user's own libdecor (libdecor-0.so.0), nothing of this goes into the binaries. AlmaLinux 8 has no
# libdecor package, so it is built from source (its cairo plugin needs cairo and pango).
dnf install -y --enablerepo=powertools cairo-devel pango-devel dbus-devel
/opt/python/cp312-cp312/bin/python -m pip install --quiet meson ninja
# retries: gitlab.freedesktop.org answers with a 500 now and then (curl retries 5xx and timeouts)
curl -sSfL --retry 6 --retry-delay 20 https://gitlab.freedesktop.org/libdecor/libdecor/-/archive/0.2.2/libdecor-0.2.2.tar.gz | tar xz -C /tmp
PATH="/opt/python/cp312-cp312/bin:$PATH" meson setup /tmp/libdecor-0.2.2/build /tmp/libdecor-0.2.2 \
    -Ddemo=false -Dgtk=disabled --prefix=/usr --libdir=lib64 --buildtype=release
PATH="/opt/python/cp312-cp312/bin:$PATH" ninja -C /tmp/libdecor-0.2.2/build install
pkg-config --modversion libdecor-0
