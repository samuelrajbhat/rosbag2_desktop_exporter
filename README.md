# ROS 2 Bag Unpacker for Ubuntu

A desktop ROS 2 bag exporter for SQLite (`.db3`) and MCAP (`.mcap`)
recordings. Use the graphical file picker to inspect a bag and extract driver
controls to CSV, voice to WAV, camera frames to JPEG or PNG, LiDAR point clouds
to PCD, and vehicle telemetry to JSON Lines.

Open a CARLA recording folder to export the paired `action` and
`teleop_vehicle` bags with their original timestamps. The app decodes files
using ROS 2 Humble and can run with the simulator closed.

## Install the desktop app

Download `rosbag-unpacker_1.0.4_all.deb` from the GitHub release or [build it
locally](#run-or-rebuild-from-source) into `dist/`. The installer targets
Ubuntu 22.04 with the ROS 2 Humble APT repository enabled. If it reports missing
`ros-humble-*` packages, follow the repository setup steps and run
`sudo apt update` before retrying. [ROS 2 Humble Ubuntu setup](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst)

### Install using Ubuntu Software

1. In **Files**, open the project's `dist` folder or the folder where you saved
   the installer, then double-click `rosbag-unpacker_1.0.4_all.deb`.
2. If it opens in Archive Manager, right-click the file and choose
   **Open With Other Application → Software Install**.
3. Click **Install** and enter your administrator password when prompted.
   If **Software Install** is unavailable, use the terminal command below.

### Install using the terminal

From the project directory, run the following command. APT installs the app
and resolves dependencies from the configured package repositories. If you
saved the installer separately, use the path to that file. [Ubuntu package installation guide](https://ubuntu.com/project/docs/contributors/bug-fix/install-built-packages/)

```bash
sudo apt install ./dist/rosbag-unpacker_1.0.4_all.deb
```

## Open the graphical app

Press **Super**, search for **ROS 2 Bag Unpacker**, and open it from the
Applications menu. The launcher sets up ROS 2 automatically.

Use **Open file** for `metadata.yaml`, a SQLite `.db3` file, or an `.mcap`
file. To read every part of a split bag, open its folder or `metadata.yaml`.

Use **Open folder** for a single bag, a paired recording, or an archive of runs.
You can select a directory through a symbolic link such as `ros2_bags_LIVE`.
For an archive, the app finds bags in nested recording folders and puts the
newest exportable bags first. Select the action or vehicle bags you want, then choose
**Extract selected**.

To open an exact location, paste a file or folder path under **Source
recording** and click **Load path** or press **Enter**. The field accepts
paths beginning with `~/` and local `file://` URLs copied from a file manager.

| Recorded data | Export |
| --- | --- |
| Driver controls | CSV with wheel inputs and applied commands |
| Voice | WAV clips for supported PCM formats, plus a CSV of the original audio chunks. Other audio formats are saved as raw bytes. |
| Vehicle and intersection telemetry | JSON Lines per topic or one combined CSV per bag |
| Compressed cameras | Original JPEG or PNG frames with a timestamp index |
| LiDAR | Binary PCD point clouds with a timestamp index |

Exports default to `~/rosbag_exports`. Each export has a `manifest.json`
listing the topics exported or skipped. The indexes keep message and bag
timestamps for alignment. The stamped audio stream takes priority when the
bag also contains the duplicate unstamped stream.

### Export telemetry as one CSV

Choose **Combined CSV** under **Telemetry export** to create
`vehicle_telemetry.csv` in each selected vehicle bag's export folder. Each
vehicle row uses the shared ROS source timestamp for state, odometry, pose,
and acceleration. If a field is missing at that timestamp, its cell is empty.
Columns use the topic as a prefix, such as `state.speed_kmh` and
`accel.accel.linear.x`. Array fields, such as covariance, are stored in one
cell as JSON.

Standalone positions without a source timestamp join a stamped pose or
odometry sample only when the vehicle and XYZ coordinates match and the bag
timestamps are within 25 ms. Unmatched samples use their bag timestamp.
Scene-wide topics appear in rows with a blank `vehicle` value.

## Run or rebuild from source

Run these commands from this directory. The app uses Python 3, Tk, NumPy,
and ROS 2 Humble, including the message packages and bag storage plugins
listed in [the package builder](desktop/build_deb.sh).

```bash
source /opt/ros/humble/setup.bash
python3 rosbag_unpacker.py
python3 -m unittest discover -s tests
bash desktop/build_deb.sh dist
```

For terminal use, run `python3 rosbag_unpacker.py --list BAG_PATH` or
`python3 rosbag_unpacker.py BAG_PATH --output EXPORT_FOLDER --telemetry-format csv`.
Omit `--telemetry-format csv` for JSON Lines. Set
`ROSBAG_UNPACKER_BAGS_DIR` to change the file picker's starting location.
