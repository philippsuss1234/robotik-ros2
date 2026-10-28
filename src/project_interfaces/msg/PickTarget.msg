# Stable detection ID and object class from Student 2.
string detection_id
string class_id
# Probability in [0, 1].
float64 confidence
# Student 4 supplies the TCP grasp pose, metres and unit quaternion.
# Header stamp is the source image time, not the conversion time.
geometry_msgs/PoseStamped grasp_pose
