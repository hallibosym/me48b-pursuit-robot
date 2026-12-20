# Person measurements from one robot sensor, expressed in the map frame.
std_msgs/Header header          # frame_id = map, stamp = sensor time
string sensor                   # "camera" | "lidar" | "thermal"
geometry_msgs/Point origin      # sensor position in map frame
float64[] ranges                # range to each candidate [m]; NaN = bearing-only
float64[] bearings              # absolute bearing in map frame [rad]
float64[] scores                # detector confidence 0..1
