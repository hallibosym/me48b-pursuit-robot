# A fixed security camera saw the person.
std_msgs/Header header
string camera
string room                     # region name from building.yaml ("" if outside all)
geometry_msgs/Point position    # ground-plane position estimate in map frame
float64 score
