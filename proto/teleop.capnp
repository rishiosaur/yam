@0xd7a2c5e19b3f4a01;

# PROTOCOL V2 (bimanual). One LeaderState per UDP datagram (standard capnp
# unpacked serialization) at ~200 Hz, carrying BOTH leader arms. Receivers
# must treat the stream as latest-wins: keep the sample with the highest seq.
#
# ROBOT ORDERING CONTRACT (per arm): jointPositions[i] corresponds exactly to
# that follower arm's motor i+1 (motors 1-6, base to wrist); gripper drives
# motor 7. Device->joint mapping and calibration are applied publisher-side.

struct ArmState {
  present         @0  :Bool;           # false = this arm's CAN adapter isn't connected/configured; ignore the arm
  paused          @1  :Bool;           # push-to-talk released: values latched at the release pose (resting state!)

  jointPositions  @2  :List(Float64);  # 6 entries, radians; index i <-> follower motor i+1
  jointVelocities @3  :List(Float64);  # 6 entries, rad/s (zeroed while paused)
  jointStale      @4  :List(Bool);     # 6 entries, true = no fresh encoder data (hold, don't track!)

  gripper         @5  :Float64;        # 0.0 open .. 1.0 closed -> follower motor 7
  gripperStale    @6  :Bool;
  buttons         @7  :UInt8;          # handle bitmask: bit0 zero (consumed leader-side), bit1 push-to-talk

  # Debug/telemetry, ordered by raw encoder device id 0-6:
  rawCounts       @8  :List(Int16);    # raw encoder counts (4096/rev), pre-calibration
  rawInputs       @9  :List(UInt8);    # per-device input bitmasks
  jointDevices    @10 :List(UInt8);    # 6 entries: which device id feeds each joint slot

  # Cartesian target for receiver-side IK: FK of the streamed joint targets,
  # i.e. always consistent with jointPositions (clutch/hold included).
  eeValid         @11 :Bool;           # true = eePos/eeQuat carry a target this sample
  eePos           @12 :List(Float64);  # 3: grasp_site x,y,z in the ARM BASE frame, metres
  eeQuat          @13 :List(Float64);  # 4: grasp_site orientation, wxyz — ALWAYS filled when eeValid
  eeOrientationPinned @14 :Bool;       # IK should pin orientation to eeQuat; false = position-only, wrist floats
}

struct LeaderState {
  seq     @0 :UInt32;   # increments per published sample; wraps
  tMonoUs @1 :UInt64;   # publisher monotonic clock, microseconds
  tWall   @2 :Float64;  # publisher unix time, seconds (informational)

  right   @3 :ArmState;
  left    @4 :ArmState;
}
