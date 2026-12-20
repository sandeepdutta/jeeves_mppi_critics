# One narrow stretch of a global plan, found by the NarrowPassageMarker smoother plugin and scored by
# NarrowPassageCritic. All positions are in the frame of the NarrowPassages header (the zone map's
# frame), m; angles rad.

# The stretch as a straight line (after passage_centering)
float32[] x
float32[] y
float32[] yaw
# Mean direction over the first / last 0.2 m of the stretch
float32 in_axis
float32 out_axis
# Narrowest free width along the stretch (lethal to lethal across the plan)
float32 width
# Mean passage_centering offset applied (+ = left of the plan)
float32 shift
# The plan's own entry point, before centering
float32 plan_x0
float32 plan_y0
# Free corridor common to the whole stretch, as lateral offsets from the entry
float32 free_lo
float32 free_hi
# The plan before the entry, up to approach_distance along it, farthest first: position, smoothed
# direction and distance along the plan to the entry
float32[] lead_x
float32[] lead_y
float32[] lead_yaw
float32[] lead_s
# curved_passages: the curved line of the stretch, its exit (points, headings and distance from the
# stretch's last point), and the robot footprint's clearance from the walls along each line
bool has_curve
float32[] cx
float32[] cy
float32[] cyaw
float32[] exit_x
float32[] exit_y
float32[] exit_yaw
float32[] exit_s
float32 clear_straight_forwards
float32 clear_straight_reversing
float32 clear_curved_forwards
float32 clear_curved_reversing
