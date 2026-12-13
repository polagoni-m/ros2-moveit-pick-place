# One object estimated from the RGB-D stream (or from ground truth in oracle mode).
string id                          # unique per detection call, e.g. "red_0", "red_1", "green_0"
string color                       # colour class: "red", "green" or "blue"
string shape                       # "box", "cylinder" or "unknown"
geometry_msgs/Pose pose            # world frame; position = geometric centre, yaw = major axis
geometry_msgs/Vector3 dimensions   # x = length along major axis, y = width, z = height (m)
int32 num_points                   # points in the cluster (0 for oracle)
float32 confidence                 # 0..1 heuristic
