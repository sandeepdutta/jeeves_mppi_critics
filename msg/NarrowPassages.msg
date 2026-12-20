# The narrow passages of one global plan (empty: the plan has none). header.frame_id is the frame of
# all passage coordinates (the zone map's); header.stamp is when they were computed.
std_msgs/Header header
# Stamp of the plan the passages belong to
builtin_interfaces/Time plan_stamp
NarrowPassage[] passages
