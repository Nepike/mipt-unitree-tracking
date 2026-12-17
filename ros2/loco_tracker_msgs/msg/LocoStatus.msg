# LocoTracker status: published on loco/status 10 times a second and on every state change.
# Angles in rad, + = left (counter-clockwise seen from above); distances in m. See docs/ros2-node.md.

uint8 IDLE=0          # tracking off
uint8 STARTING=1      # switching on: taking rt/arm_sdk over (with the waist)
uint8 TRACKING=2      # target visible or seen less than 1.5 s ago, the robot follows it
uint8 SEARCHING=3     # target lost, the robot turns where it went
uint8 LOST=4          # target not found, the robot stands and waits
uint8 BLOCKED=5       # another node holds rt/arm_sdk: the legs cannot turn, the robot waits
uint8 STOPPING=6      # switching off: legs stop, waist back to centre, rt/arm_sdk released
uint8 FAULT=7         # safety stop; loco/enable true to start again

std_msgs/Header header
uint8 state
string state_name
string phase          # internal mode for debugging: WAIST, RETURN, FADE, LEGS, ENGAGE, SEARCH, ...
bool enabled          # tracking switched on (also while stopping)
bool turn_ready       # the robot can turn to the target now: TRACKING, SEARCHING or LOST
bool use_waist        # the waist (rt/arm_sdk) is allowed
bool arm_sdk_owned    # LocoTracker publishes to rt/arm_sdk right now
bool target_visible   # the last target point is fresh
bool facing           # the robot faces the target: visible and |bearing| <= facing_tol_deg
bool sign_verified    # the sign of the target points was confirmed by a turn in this session
float32 bearing       # target relative to the chest direction (pelvis + waist); NaN if never seen
float32 distance      # horizontal distance to the target; NaN if unknown
float32 waist_yaw     # waist angle
float32 body_yaw      # pelvis heading relative to home (not wrapped)
string error          # code of the last error or warning, empty if none
