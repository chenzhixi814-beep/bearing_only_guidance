#!/usr/bin/env bash
set -euo pipefail

if [[ ${ROS_DISTRO:-} != lyrical ]]; then
    printf '%s\n' 'Source /opt/ros/lyrical/setup.bash before running this script.' >&2
    exit 1
fi

package_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
install_root=$package_dir/third_party/foxglove_bridge_lyrical
download_dir=$(mktemp -d)

(
    cd "$download_dir"
    apt download ros-lyrical-foxglove-bridge ros-lyrical-rosx-introspection
)

mkdir -p "$install_root"
for package in ros-lyrical-foxglove-bridge ros-lyrical-rosx-introspection; do
    packages=("$download_dir"/"$package"_*.deb)
    if [[ ! -f ${packages[0]} ]]; then
        printf 'Download missing for %s\n' "$package" >&2
        exit 1
    fi
    dpkg-deb -x "${packages[0]}" "$install_root"
done

find "$download_dir" -maxdepth 1 -type f -delete
rmdir "$download_dir"
printf 'Foxglove Bridge installed in %s\n' "$install_root/opt/ros/lyrical"
