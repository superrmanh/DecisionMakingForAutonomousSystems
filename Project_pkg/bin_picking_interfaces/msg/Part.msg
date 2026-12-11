# A tracked part inside a bin
string name                        # knowledge-base name, e.g. alucast_part_3
string class_id                    # part type, e.g. AlucastPart
geometry_msgs/Pose pose            # part frame in the map frame (z up when the part rests flat)
float64 position_sigma             # standard deviation of the position estimate [m]
float64 rotation_sigma             # standard deviation of the orientation estimate [rad]
float64 score                      # registration confidence in [0, 1]
float64 visible_fraction           # share of the template surface seen in the last view
int32 hits                         # frames in which the part was detected
