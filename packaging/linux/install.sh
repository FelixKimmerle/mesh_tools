#!/bin/sh
# Adds mesh_viewer to the application menu for the current user: launcher entry, icon and "Open
# with" for mesh files (no default application is changed). Run it from the unpacked release folder;
# the program stays where it is.
#
#     ./install.sh               # install (or update after moving the folder)
#     ./install.sh --uninstall   # remove the menu entry, icon and file types again
set -eu
id=io.github.felixkimmerle.MeshViewer
here=$(cd "$(dirname "$0")" && pwd)
data=${XDG_DATA_HOME:-$HOME/.local/share}
apps="$data/applications"
icons="$data/icons/hicolor/scalable/apps"
mime="$data/mime/packages"

refresh() {
    command -v update-desktop-database >/dev/null 2>&1 && update-desktop-database -q "$apps" || true
    command -v update-mime-database >/dev/null 2>&1 && update-mime-database "$data/mime" || true
    command -v gtk-update-icon-cache >/dev/null 2>&1 && gtk-update-icon-cache -q -t "$data/icons/hicolor" || true
}

if [ "${1:-}" = "--uninstall" ]; then
    rm -f "$apps/$id.desktop" "$icons/$id.svg" "$mime/$id.xml"
    refresh
    echo "mesh_viewer removed from the application menu."
    exit 0
fi

if [ ! -x "$here/mesh_viewer" ]; then
    echo "install.sh: $here/mesh_viewer not found; run this script from the unpacked release folder." >&2
    exit 1
fi
mkdir -p "$apps" "$icons" "$mime"
# The launcher points at this folder (quoted, so paths with spaces work).
escaped=$(printf '%s' "$here" | sed 's/[&|\\]/\\&/g') # & | \ are special in the sed replacement
sed "s|^Exec=mesh_viewer|Exec=\"$escaped/mesh_viewer\"|" "$here/share/$id.desktop" > "$apps/$id.desktop"
cp "$here/share/$id.svg" "$icons/$id.svg"
cp "$here/share/$id.xml" "$mime/$id.xml"
refresh
echo "mesh_viewer added to the application menu ($apps/$id.desktop)."
echo "Run ./install.sh again after moving this folder; ./install.sh --uninstall removes it."
