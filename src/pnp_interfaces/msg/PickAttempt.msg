# Outcome of one pick-and-place cycle as seen by the task node.
# The evaluator independently checks success against simulator ground truth.
string target_id                   # detection id of the selected object
string target_color
string bin                         # bin the object was assigned to
bool success                       # behaviour tree reached the end of PickAndPlace
string failure_stage               # "" on success, otherwise the first failing stage:
                                   # grasp_generation | plan_pregrasp | approach | grasp_empty |
                                   # grasp_width | retreat | plan_place | place_lower |
                                   # release | timeout
float64 planning_time_s            # summed MoveIt planning time in this cycle
float64 perception_time_s          # time spent in the detect service for this cycle
float64 cycle_time_s               # sim time from the detection request to the end of the cycle
float64 cycle_wall_time_s          # same interval in wall-clock time
int32 planning_attempts            # number of planner calls (incl. retries)
int32 grasp_candidates             # analytic candidates generated
int32 feasible_grasps              # candidates surviving width + finger-clearance filtering
int32 grasps_tried                 # candidates sent to the planner
float64 expected_grasp_width_m     # object width across the fingers, from the detection
float64 measured_grasp_width_m     # finger opening after closing (0 if never closed)
int32 escapes                      # collision-free-start escapes used (vertical, unchecked)
DetectedObject target              # the detection used for grasp planning
