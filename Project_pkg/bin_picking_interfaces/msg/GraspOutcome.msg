# Result of one pick attempt, used as a training sample by the part selector
std_msgs/Header header
string part_name
string bin_name
bool success
string failure_reason              # empty on success
int32 feasible_candidates          # grasp candidates that passed the width filter
int32 free_candidates              # feasible candidates without collisions
