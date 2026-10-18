#!/usr/bin/env bash
set -euo pipefail
if [[ ${ROS_DISTRO:-} != lyrical ]]; then
    printf '%s\n' 'Source /opt/ros/lyrical/setup.bash first.' >&2
    exit 1
fi
package_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
install_root=$package_dir/third_party/foxglove_bridge_lyrical
mkdir -p "$(dirname "$install_root")"
staging=$(mktemp -d "$(dirname "$install_root")/.bridge-install.XXXXXX")
backup=
cleanup() {
    if [[ -n $backup && -d $backup && ! -d $install_root ]]; then
        mv "$backup" "$install_root"
    fi
    rm -rf "$staging"
}
trap cleanup EXIT
mkdir "$staging/download" "$staging/root"
# Optional exact versions make a recorded installation reproducible.
bridge=ros-lyrical-foxglove-bridge${FOXGLOVE_VERSION:+=$FOXGLOVE_VERSION}
introspection=ros-lyrical-rosx-introspection${ROSX_VERSION:+=$ROSX_VERSION}
(cd "$staging/download" && apt download "$bridge" "$introspection")
manifest=$staging/root/manifest.tsv
printf 'package\tversion\tarchitecture\tsha256\n' > "$manifest"
for name in ros-lyrical-foxglove-bridge ros-lyrical-rosx-introspection; do
    packages=("$staging/download/$name"_*.deb)
    [[ ${#packages[@]} == 1 && -f ${packages[0]} ]]
    archive=${packages[0]}
    [[ $(dpkg-deb -f "$archive" Package) == "$name" ]]
    dpkg-deb --contents "$archive" > /dev/null
    dpkg-deb -x "$archive" "$staging/root"
    printf '%s\t%s\t%s\t%s\n' "$name" "$(dpkg-deb -f "$archive" Version)" \
        "$(dpkg-deb -f "$archive" Architecture)" "$(sha256sum "$archive" | cut -d ' ' -f 1)" >> "$manifest"
done
# Retain exact archives for offline replay and verification.
mv "$staging/download" "$staging/root/packages"
if [[ -e $install_root ]]; then
    backup=$staging/previous
    mv "$install_root" "$backup"
fi
mv "$staging/root" "$install_root"
printf 'Installed and recorded Bridge packages: %s/manifest.tsv\n' "$install_root"
