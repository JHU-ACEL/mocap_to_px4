# mocap_to_px4
This repo is a ROS 2 package to incorporate mocap4r2_optitrack_driver along with a coordinate transformation script to publish to px4.

This assumes the "Up Axis" in the Streaming pane of motive is the default "Y" (not "Z"). 

This is just the ros2 package, and requires other dependencies to actually run (such as MicroXRCE DDS Agent, a ROS environment, etc).
