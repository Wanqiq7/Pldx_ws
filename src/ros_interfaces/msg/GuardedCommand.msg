# Single-writer guarded MPC stream. No authorization can cross streams.
# sequence orders all actions, permit is the GRANT sequence (zero before first grant).
uint8 GRANT=1
uint8 REVOKE=2
uint8 COMMAND=3
uint8 DENY=4
uint8 STOP=5
# A request for a different reference was refused. Clear held motion but
# do not retire an unrelated current permit.
uint8 MISMATCH=6
uint8 kind
uint64 stream
uint64 sequence
uint64 permit
uint64 instance
uint64 epoch
uint64 generation
uint32 trajectory_id
# Refused input on DENY/MISMATCH only. trajectory_id still names the gate's permit.
uint32 rejected_id
int64 rejected_reference_ns
# ROS time, half-open [issued_ns, until_ns). stamp_ns is the decision time.
int64 reference_ns
int64 issued_ns
int64 until_ns
int64 stamp_ns
# Source steady clock for local diagnostics only.
int64 mono_ns
float64 progress
# Planar Twist in the same frame and units as /cmd_vel_mpc.
# Only COMMAND (including a permitted zero) can set velocities.
float64 x
float64 y
float64 yaw
