# One diseased leaf as the perception gateway knows it (coarse estimate from the band scan).
string leaf_id
string side                              # "left" | "right"
geometry_msgs/PoseStamped coarse_cut     # base_footprint; orientation as /cut_targets: +x = petiole direction (away from the stem)
float32 confidence
float32 lift_z_m                         # lift height that puts the TCP at the cut point (for band grouping)
string[] classes                         # detection classes covering the leaf
