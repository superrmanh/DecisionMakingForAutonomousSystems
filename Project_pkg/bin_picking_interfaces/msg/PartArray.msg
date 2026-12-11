# Parts found in one bin, with the measured bin geometry
std_msgs/Header header             # frame_id: map
string bin_name
geometry_msgs/Pose bin_pose        # centre of the inner floor, z up
geometry_msgs/Vector3 bin_floor_size   # inner floor size (x, y) and wall height (z) [m]
geometry_msgs/Vector3 bin_rim_size     # inner rim size (x, y); z unused
Part[] parts
