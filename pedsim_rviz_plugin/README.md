RViz displays for visualization of tracked persons and groups
-------------------------------------------------------------

Author: ©2013-2015 Timm Linder, Social Robotics Laboratory, Albert-Ludwigs-University Freiburg, Germany

E-mail: linder@cs.uni-freiburg.de

Originally `spencer_tracking_rviz_plugin`, adapted to use `pedsim_msgs` and ported to RViz2. The message types were defined within the consortium of the SPENCER FP-7 European Research Project (http://www.spencer.eu).

## Displays

Only the tracked persons display is built and registered in this version:

- **Tracked persons** — [pedsim_msgs/TrackedPersons](../pedsim_msgs/msg/TrackedPersons.msg)

See the [screenshots](screenshots) folder for example images.

### Not ported

Sources for the displays below are still in `src/` and `include/`, but they are **not compiled** (commented out in [`CMakeLists.txt`](CMakeLists.txt)) and not registered in [`plugins_description.xml`](plugins_description.xml). They will not appear in RViz:

- [ ] Detected persons
- [ ] Tracked groups
- [ ] Social relations
- [ ] Social activities
- [ ] Human attributes
- [ ] Python send msgs test (`scripts/send_test_msgs.py`)

To bring one back you need to uncomment its header in `pedsim_rviz_plugin_headers_to_moc`, add its `.cpp` to `pedsim_rviz_plugin_source_files`, and add a `<class>` entry to `plugins_description.xml`.

Because of this, the RViz configs `airport.rviz`, `airport_activities.rviz`, `social_contexts_activities.rviz` and `sources_and_sinks.rviz` in `pedsim_simulator/rviz/` will report an unknown display when loaded — they still contain a `TrackedGroups` display. Use `pedsim.rviz` (the one `house_demo_launch.py` loads by default), which does not.

## Installation

Build it as part of the workspace, as described in the [root README](../README.md). The plugin is discovered automatically once you have sourced `install/setup.bash` and started `rviz2`.

## Usage

Add the display by clicking "Add" in the RViz "Displays" panel and picking **pedsim_rviz_plugin -> TrackedPersons**. Adjust the topic name to point at `/pedsim_visualizer/tracked_persons`, which [`pedsim_visualizer`](../pedsim_visualizer) publishes.

Useful properties:

- **Style** — `Simple`, `Cylinders`, `Person meshes` or `Bounding boxes`.
- **Animation speed scale** — multiplies the walking animation rate of the person meshes. The animation is also scaled by each person's walking speed, so `0` freezes the mesh.

## Known issues

- RViz may crash with a segfault when exiting. This can usually be ignored.
- The covariance visual logs a warning, and the `Person meshes` style has been reported to crash RViz2.
