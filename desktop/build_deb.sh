#!/bin/bash
set -euo pipefail
umask 022

package_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
examples_dir=$(dirname -- "$package_dir")
output_dir=${1:-.}
mkdir -p -- "$output_dir"
staging=$(mktemp -d -t rosbag-unpacker.XXXXXXXX)
trap 'rm -r -- "$staging"' EXIT

install -Dm755 "$package_dir/rosbag-unpacker" "$staging/usr/bin/rosbag-unpacker"
desktop_dir="$staging/usr/share/applications"
lib_dir="$staging/usr/lib/rosbag-unpacker"
install -d "$desktop_dir" "$lib_dir" "$staging/DEBIAN"
install -m644 "$package_dir/rosbag-unpacker.desktop" "$desktop_dir/"
install -m644 "$examples_dir/rosbag_unpacker.py" "$examples_dir/rosbag_unpack.py" "$lib_dir/"

cat > "$staging/DEBIAN/control" <<'EOF'
Package: rosbag-unpacker
Version: 1.0.4
Architecture: all
Section: utils
Priority: optional
Maintainer: ROS 2 Bag Unpacker <root@localhost>
Depends: python3, python3-tk, python3-numpy, ros-humble-rclpy, ros-humble-rosidl-runtime-py, ros-humble-rosbag2-py, ros-humble-rosbag2-storage-default-plugins, ros-humble-rosbag2-storage-mcap, ros-humble-std-msgs, ros-humble-geometry-msgs, ros-humble-nav-msgs, ros-humble-sensor-msgs, ros-humble-audio-common-msgs
Recommends: xdg-utils, zenity
Description: Desktop unpacker for ROS 2 recordings
 Detects and extracts driver controls, voice, vehicle telemetry, camera
 frames, and LiDAR clouds from ROS 2 bag files.
EOF

chmod 0755 "$staging"
dpkg-deb --root-owner-group --build "$staging" "$output_dir/rosbag-unpacker_1.0.4_all.deb"
