# NERO_* switches for the Nero code paths in autoware_universe-nero-g1 (and the bridge-side
# parking/pull-out), exactly as nero-jetson runs them. Each line's comment says what it does.
# Unset = the stock Autoware behaviour; delete or comment out a line to switch that change off.
#
# Sourced by ~/.autoware_env.sh on the vehicle, which the Autoware launcher GUI sources before every
# launch (nero-autoware-launcher-gui command_builder.DEFAULT_ENV_SETUP). Change it here, by PR, never
# by hand on the car: the vehicle picks it up at the next build from autoware.repos.
#
# Taken verbatim from nero-jetson ~/.autoware_env.sh on 2026-10-26 (after the 17:27 kit install),
# minus the RMW/CycloneDDS lines, which are machine settings and stay in that file.

# camstack_1110 (QUEUE CAMSTACK; carries camfront_1109 + camwall_1110's camera0 add-on): the forward wide camera (fzcam 11-002b) is
# camera0 of the driving stack. (Here at the top, not appended at the end, so that the next packages' appended lines never conflict with it.)
# NERO_CAMERA0_INPUT=<raw|h265>:<topic>: camera0_node (C++, fisheye -> pinhole, ONE frame per lidar cycle at the lidar's phase) + tensorrt_yolox
#   (rois0; with NERO_CAMERA0_MODEL also the 16-class mask0 that camwall's NERO_MOT_UNKNOWN_CAM_STILL reads). raw = the camera driver's
#   sensor_msgs/Image (yuv422 / nv12 / bgr8 ...: the driver needs publish_raw); h265 only with NERO_CAMERA0_DECODER = a hardware decoder.
# NERO_ROI_CLUSTER_FUSION=1: camera boxes of pedestrians (score >= 0.5, not cut by the image border; two-wheelers / vehicles never) label the
#   UNKNOWN lidar clusters they match (IoU > 0.65, inside); vehicle boxes never label; nothing is ever dropped.
# NERO_FUSION_CAMERA_GATE=1.0: a dead / late camera (no cluster message fused with camera boxes for 1.0 s) = no wait in the fusion (the car's
#   timing); without it a silent camera holds every cluster message 20 ms.
# NERO_CAMERA0_CONTAINER=<the driver's container>: load camera0_node into it (intra-process: the raw frames by pointer, no 30 Hz DDS copy).
#   =driver (the car, 2026-11-11): Autoware starts NO camera0_node; the camera driver's launch (nero-jetson-bridge run_stream_cameras.sh,
#   started by the launcher for streaming) reads these lines, publishes the NERO_CAMERA0_INPUT camera raw at 30 Hz and loads camera0_node
#   into that camera's container, so it lives and dies with the driver. Commenting NERO_CAMERA0_INPUT turns both sides off.
# NERO_ROI_OBJECT_CONFIRM=1: side node camera0/confirmed/objects (the CenterPoint objects a camera box confirms): nothing reads it -> off.
# DEPLOY_CHECKLIST first: the live raw topic + encoding + the driver's container, the YOLOX seg16cls engine built on the Orin, the Orin cost.
# A wrong / silent topic = a dead camera = the car (camwall's rules and the fusion fall back by themselves).
# Rollback: comment the camstack lines (no rebuild).
# [2026-11-16 camera names] The forward wide camera fzcam 11-002b is front_wide since the camera driver's 2026-11-08 role map
#   (nero-drivers-g1 f448be6; nero-jetson-bridge cameras_stream.yaml since cc2fe82, 2026-11-16 04:03). Before that the streaming map
#   named it cross_left (recordings before 2026-11-16 04:03); cross_left is now the front-left corner camera fzcama 12-002c.
export NERO_CAMERA0_INPUT=raw:/sensing/camera/front_wide/image_raw   # camstack_1110; front_wide = fzcam 11-002b, the forward wide camera (2026-11-16)
export NERO_CAMERA0_MODEL=yolox-sPlus-opt-pseudoV2-T4-960x960-T4-seg16cls   # camstack_1110 (camwall_1110's model)
export NERO_ROI_CLUSTER_FUSION=1   # camstack_1110 (camfront_1109's pedestrian labels)
export NERO_FUSION_CAMERA_GATE=1.0   # camstack_1110
export NERO_CAMERA0_CONTAINER=driver   # camstack_1110: camera0_node inside the camera driver's container (front_wide's), loaded by run_stream_cameras.sh
#export NERO_ROI_OBJECT_CONFIRM=1

# intersection (session 2 + 4)
export NERO_IX_ADJACENT_FIX=1 NERO_IX_EGO_ACC=0.35 NERO_IX_MERGE=1.0,2.0,2.0,6.0
export NERO_IX_CREEP=2.0,0.5,2.0,0.3,2.0,0.5,1.5 NERO_IX_CREEP_COMMIT_M=2.0
# dynamic_obstacle_stop (session 4)
export NERO_DOS_CREEP=2.0,0.5,2.0,0.3,2.0
# session 5: keep right, lane change direction / adjacency, static avoidance
export NERO_KEEP_RIGHT=1 NERO_KEEP_RIGHT_EARLY=1
export NERO_SOA_FIX_10794=1 NERO_SOA_NO_CHATTER=1 NERO_SOA_APPROVAL_KEEPS_SAFETY=1 NERO_SOA_HOLD_IN_LANE=1
export NERO_SOA_START_SAFE_CYCLES=10 NERO_SOA_STILL_SHARP_S=3 NERO_SOA_BUMP_V=1.0 NERO_SOA_GAP=0.4,1.0,0.25,10,3

# ---- overtake v6 2026-10-25 (static_obstacle_avoidance; v4's items of 2026-10-22 + the oncoming-late items of v5 + the pass-start yield;
#      DELIVERY.md in /work/vehicle-enhancement/passstart/package on NeroStation)
export NERO_SOA_CLOSE_VEHICLE_POLICY=auto          # plan the move from standstill next to a car (upstream #12105)
export NERO_SOA_AMBIGUOUS_IN_LANE=1                # a stopped car in our lane on the oncoming side may be overtaken
export NERO_SOA_AMBIGUOUS_STOP_LINE_M=20           # ... but not within 20 m before a stop line / junction
export NERO_SOA_AMBIGUOUS_QUEUE_M=15               # ... and not when queued behind another vehicle (15 m, as Apollo)
export NERO_SOA_SIDE_BY_SPACE=1                    # pass a stopped car / still object on the side that has room
export NERO_SOA_UNKNOWN_STABLE_S=3.0               # a still UNKNOWN is judged by its place, not its track id
export NERO_SOA_SAME_SIDE_RULE_HARMLESS=1          # the same-side rule vetoes only objects that limit the move
export NERO_SOA_ONCOMING_PAUSE=0.5                 # oncoming car during the shift: back 0.5 m inside the lane, stop before the parked car
export NERO_SOA_ONCOMING_COMMITTED=1.0,3.0         # beside / past it: go through a car that slows, stop at once for one that keeps coming
export NERO_SOA_ONCOMING_CORRIDOR=1                # do not pull out into an oncoming-lane corridor blocked by a standing object
export NERO_SOA_ONCOMING_START_YIELD=1             # unsafe in the last metres before the pull-out (a car just seen): wait in the lane
# [nero 2026-10-24] minor-road stop lines (intersection module, package minorroad_1024): where the robot's footprint at
# [nero 2026-10-24] the map stop line already touches the major road, the module still checks the crossing traffic and
# [nero 2026-10-24] holds the robot at the stop line (was: no check at all, "occlusion stop line is null")
export NERO_IX_PEEK_INVALID_KEEP_CHECK=2.0
# [nero 2026-10-24] silent junctions (intersection module, package silentjunction_1024): where the robot's footprint
# [nero 2026-10-24] never touches the first attention lane's centre line, the module still checks every attention lane,
# [nero 2026-10-24] stops before it and commits only once in the last one (was: no check at all, "failed to generate intersection_stoplines")
export NERO_IX_NO_CENTERLINE_KEEP_CHECK=1
# pullaway_1024 (2026-10-24): intersection module - a vehicle in an attention lane that starts from standstill is also
# checked as accelerating at 3.0 m/s2 along its lane (for up to 4 s while it keeps speeding up), not only at its current
# speed. Remove this line (and restart Autoware) to switch it off.
export NERO_IX_PULLAWAY_ACC=3.0
export NERO_KEEP_RIGHT_LANES=60,40
# [nero 2026-10-24] parking in the registered spot (package parking_1024): Autoware's Parking scenario
# [nero 2026-10-24] (freespace planner); every line below acts only while Autoware parks
export NERO_COSTMAP_POINTS_FLOOR=1
export NERO_FREESPACE_HALF_CELL=1
export NERO_FREESPACE_GOAL_SLIDE_M=0.8   # freespace_planner: izpark_1214 2026-12-14 (car 17:03:52 #16 "dumb": an object in the home spot, "goal blocked up to 0.60 m" -> "Invalid start or goal pose", stood in the lane): a blocked goal slides up to 0.8 m out (first free pose; the sim with the car's lidar spot needs 0.70 m); keeps the parked robot within mission_planner's 1.0 m arrival check. Was 0.6
export NERO_FREESPACE_STRAIGHT_IN=1.2,0.25   # freespace_planner: izpark-14 2026-12-17 (needs universe izpark_1217): 2nd field = the straight piece into the goal is planned 0.25 m past it when that is free (the controller stops ~0.3 m short; every park that went round a block ended 0.28-0.32 m short, now 0.09-0.19 m). Rollback: 1.2
export NERO_FREESPACE_STRAIGHT_IN_STOP=1
export NERO_FREESPACE_STRAIGHT_IN_WAIT_S=10
export NERO_FREESPACE_REPARK_DEG=3
export NERO_FREESPACE_PREDICTED_HOLD_S=8,3
# izpark-14 2026-12-17 (needs universe izpark_1217): PREDICTED_HOLD_S 2nd field 3 = for road users slower than 3 m/s (people) the hold also looks through the following segments in the same gear (the final straight into the spot is its own segment: a person about to cross behind the spot was judged only once it began). Only earlier holds. Rollback: 8
export NERO_MISSION_ARRIVAL_WAIT_PARKING=1
# [nero 2026-10-25] pull-out from the registered spot (package pullout_1025, on top of parking_1024): every line acts
# [nero 2026-10-25] only while the robot starts in its parking lot / Autoware drives in its Parking scenario
export NERO_MISSION_PARKING_START_M=4
export NERO_FREESPACE_STRAIGHT_FWD_MIN_M=1.2
export NERO_FREESPACE_PREDICTED_HOLD_MOVING=1
export NERO_PO_FIX_10726=1   # mrm_1025: planner cycle at a lane-change wait (MRM 10-25 12:43)
# tjswing_1025 (T-junction priority rule, 2026-10-25): oncoming cars that must yield at a T junction are judged from their motion
export NERO_IX_PRIORITY_FROM_SIGNS=1
export NERO_IX_PRIORITY_CAN_STOP=1.5
# Ahmed's 13:2x rule (braking alone, without turning, does not make the robot yield; answered 10-25 "loosen it up"); commented out = tjviolator_1024
export NERO_IX_PRIORITY_SWING=12
export NERO_IX_STANDSTILL_REJUDGE=1.5,0.5
export NERO_SOA_GAP_FAST=1 NERO_SOA_REAR_START_YIELD=1 NERO_SOA_RETURN_AWAY=1   # yieldmrm_1026: the gap search without repeated work (the MRMs of 10-25 20:29 / 20:47) + wait in the lane for a car coming up behind + return away from it
export NERO_FREESPACE_MIN_SEGMENT=1.5,1.0,0.5,20 NERO_FREESPACE_STALL_S=5 NERO_FREESPACE_PARKED_BOX=0.6,0.9,15 NERO_FREESPACE_START_ESCAPE=1,3   # parkfix_1025b: parking moves the car can start, stall guard, parked by footprint, leave from a pose inside the margin (only once it stayed blocked 3 s)

# ---- 2026-10-27 ready set (universe feature/vehicle-planning-2026-10-27; packages from NeroStation /work/vehicle-enhancement/<job>/package)
# ixghost_1026: a flat UNKNOWN (never reported >= 0.2 m tall) reporting < 3.5 m/s is not a collision target of the intersection module
export NERO_IX_UNKNOWN_FLAT=0.2,3.5
export NERO_SOA_RETURN_NO_NEED=1 NERO_SOA_LANE_BLOCKED=1 NERO_SOA_RETURN_CLEAR=1   # narrowweave_1026 (= returnshift_1026 fixed + the clear way back): returns / passes clear of standing objects
export NERO_CRUISE_CUTIN_YIELD=3.0,12,1.2,2.0,2.0,2 NERO_CRUISE_CUTIN_STEEP=40,90,3.0,6.0,2.5   # cutin_1027: obstacle_cruise eases off for a car squeezing in beside / just ahead, brakes for a car turning in from the side that can no longer stop (QUEUE CUT)
export NERO_OSD_NOT_IN_WAY=3.0,1.1,30,0.2,0.3,1.0,0.5 NERO_CRUISE_YIELD_GAIN=0.2,0.5   # mergeahead_1027: obstacle_slow_down no longer slows for a moving vehicle that is not in the way (separating / keeping its lane beside), cutin_1027's squeeze yield brakes at its maximum only if that buys clearance (QUEUE SPD / CUTY)
export NERO_CRUISE_CUTIN_EARLY=1.5,0.5,0.5,0.05,0.5,1.0,2.5 NERO_CRUISE_CUTIN_TAPER=0.1,0.05   # cutinyield_1027: obstacle_cruise's squeeze yield starts early and shallow for a faster car moving in from beside (measured against its own lane), and asks only the braking that buys clearance (no crawl for a car that passes and pulls away; QUEUE C56M)
export NERO_IX_SIGHT=70,1.5,2.0,0.8,0.4,3.0,12.0,0.5,0.5   # leftsight_1027: at a stop-sign turn across a priority lane, wait for a car the lidar grid sees before perception publishes it; never stop inside that lane for a car it can clear (QUEUE LTP)
# give-way off (Ahmed 2026-11-01 13:5x: "turn off the giveway its not ready yet"): export NERO_SOA_CORRIDOR_GIVEWAY=6.0,12.0,0.3,1.0   # corridor_1027: static avoidance gives way to a car standing in / coming down the free width of a narrow street (keep right, wait or pass slowly, then go on)
export NERO_SOA_PATH_FROM_EGO=0.1,0.3   # pathstep_1028: static avoidance never steps its plan sideways under the robot (a jump > 0.1 m or the robot > 0.3 m off starts the plan from the robot)
export NERO_IX_CROSSING_HOLD=2.0,12.0,2.0,1.0,0.5,0.5,0.5,0.5,25,3.0,5.0,2.0   # crosshold_1028: at a stop-sign lane without a mapped crossing road, hold at the line while traffic is predicted across the robot's way
export NERO_SOA_ROUTE_LC=28   # lca_1028: a car parked near a lane end is left to the route's own lane change; a double change is held in lane while the strict check says unsafe
export NERO_SCSEL_FAR_STOP=0.72,0.8,0.7,0.45,1.0,5.56,2.4,0.5,0.65   # farstop_1028: a stop the comfort profile can still make is braked earlier and gentler; stops needing more keep today's braking
export NERO_USB2_HUB=1   # usb2_hub (sensor kit sensing.launch.xml): run the external USB hub (PCAN, Xsens, Kingston) at USB 2.0; its USB 3 link jams the GNSS
export NERO_SOA_PROJ_FAST=1   # trajgap_1028: static avoidance projects its NERO loops' points without copying the path per call (the same numbers; the five-fixes build fell under 5 Hz -> MRMs)
export NERO_SOA_DRIVABLE_MERGE=1   # soa14_1111: static avoidance on an approved lane change merges the drivable lanes by lanelet id where the stock combine would make the manager cut the path behind the robot (the 93795 standstill MRMs)
# give-way off (Ahmed 2026-11-01 13:5x: "turn off the giveway its not ready yet"): export NERO_SOA_CORRIDOR_GIVEWAY_TWOWAY=0.7,2.78,2.5,0.8,1.1   # twoway_1029: corridor_1027's give-way on an ordinary two-way street: no slow-down for an oncoming car whose line stays >= 0.7 m off the robot's keep-right body (keep right for 1.2 m where it can), the pass speed from the room it leaves; only real parked rows; the one-lane corridor unchanged
export NERO_SOA_DECEL_SOFT=1 NERO_MOT_REBIRTH=2,0.5,3.0,1.0   # tbx_1029: a parked car whose box comes late is passed with a shift that keeps the hard margin instead of a hard static-avoidance stop; the tracker continues a standing UNKNOWN as the vehicle it becomes (one object, published sooner)
export NERO_IX_CROSSING_HOLD_YIELD=2.0,0.5,12   # crosswait_1029: crosshold_1028's slow-mover wait lets the robot go when the vehicle stopped near the mouth (2 s) or is behind it pointing away; one that moves again holds / stops the robot again (QUEUE STK1846)
export NERO_VEL_LIMIT_CLEAR_DEFAULT=1   # vlz_1029: autoware_external_velocity_limit_selector, a clear on an empty table: the first clear after an Autoware start (the bridge's link watchdog at the engage) gives max_vel instead of the never-set 0 km/h (upstream #11463; QUEUE VLZ)
export NERO_POSE_INIT_GATE=2.3,0.1 NERO_NDT_ALIGN_YAW_WINDOW=1.0,30   # linit_1029: an operator / reinitializer init whose NDT align is unreliable, or worse than a healthy running localization, is refused and the localization kept; a set-pose keeps its heading (+-30 deg)
export NERO_NDT_GNSS_RESEED=3.0,1.0   # ndtlost_1203 (QUEUE NDTLOST-1129): localization ndt_scan_matcher: a scan whose NDT result is > 3.0 m (x/y) or > 1.0 m (height) from the RTK fix (/sensing/gnss/pose_with_covariance, sigma <= 0.10 m) is aligned again from the fix (only the part that disagrees); the RTK-seeded match is used only when it converges near the fix and scores at least as well, and a jump > 1 m resets the EKF through /initialpose3d (11-29 18:07:56: a map height seam, then 26 s dead reckoning to 14.6 m off RTK, never recovered). 3.0 m, not 2.0: healthy NDT-vs-RTK reaches 2.37 m (antenna lever arm GNSSLEVER-1129 + NDT stamp lag SCANLAG-1129); back to 2.0 once both are fixed. Without an RTK fix it does nothing. Rollback: comment this line out
export NERO_E1R_NEAR_WEAK=1.5,3,0.07,10   # aebnear_1028: the front E1R drops returns < 1.5 m from it that are weak (intensity <= 3) AND isolated (<= 10 other returns within 7 % of their range): dust / near-range noise, never a surface (the 10-27 20:47:49.7 phantom AEB stop; QUEUE AEBD). Sensing only.
export NERO_MOT_SPAWN_PRUNE=1   # flatos_1029: a new UNKNOWN track inside a moving vehicle's box at its measurement time is a piece of that vehicle (its left-behind rear) and is removed
export NERO_CP_SHUFFLE_FIX=1   # cpshuffle_1031: perception lidar_centerpoint: the network sees every lidar point of the frame (upstream #11711 shuffle index check); today it sees ~12 % of them plus zeros and stale points of earlier frames (ghosts at old places): cars recognised much further out (10-27 20:47 replay: an oncoming car first at 56 m instead of 18 m, confident boxes x1.8, beyond 30 m x3.3)
export NERO_IX_CROSSING_HOLD_CREEP=0.5,2.0,1,1 NERO_IX_CROSSING_HOLD_VANISHED=2.0,1.0 NERO_IX_CROSSING_HOLD_AGAIN_COMMIT=1   # latecrosser_1031: intersection module, crosshold: after a hold the robot leaves at <= 0.5 m/s until its nose is 2.0 m past the line (a crossing car published late can still be stopped for clear of its line), except where only the creep would hold it in a stream gap or a driver stands waiting for it; a moving vehicle that vanishes beside the robot's way is judged as moving on for <= 2.0 s; a moving robot committed for a car is not stopped inside that car's way
export NERO_MOT_UNKNOWN_MOVER=3.0,0.3,0.5,4,1.0,0.5,3.0,0.6,2   # oncomingtrack_1031 + crossmover_1101: multi_object_tracker: an oncoming car the clustering already sees as an UNKNOWN is tracked by its own measured positions (4 on a straight line within 0.5 s, >= 3 m/s, against the robot's heading) and reaches the planners moving at its speed from there; CenterPoint's later CAR continues the same track (10-27 20:47:43 / 47: from 31 / 36 m instead of 10.7 m). crossmover_1101 (fields 7-9): the same for a car crossing the robot's way (60-120 deg, >= 3 m/s, steady leading end, 2 passing tests): published moving instead of ~0 m/s (10-29 15:51:49 51377 'why didnt it stop')
export NERO_SOA_RETURN_CLEAR_PLACE=1.0,1.0,2.0,1,0.4   # kerbhold_1031: behavior_path_planner static_obstacle_avoidance: narrowweave's RETURN_CLEAR hold remembers the standing object it held for by PLACE (any track id, the largest outline seen there) until the robot's rear is 1 m past it, checks it also once back in the lane, eases toward the lane instead of staying out, never steps toward a car alongside (10-27 20:47 #7: a kerb fragment changed id, the hold let go, return 0.32 m from it, operator + obstacle_stop STOP)
export NERO_GROUND_BAND_ROAD=1.30,0.15,0.3,0.15,0.3,2.0,30,40 NERO_GROUND_BAND_ROAD_DEBUG=1   # rampground_1031: perception ground_segmentation scan_ground_filter: on a ramp / crest the obstacle band ends at the road ahead + the crop height (0.52) as on level ground, not at the tilted body: within 30 m and 40 deg ahead, points > 0.67 m over the road with nothing under them are not obstacles (10-27 20:48:03.8 obstacle_stop 17 m for a branch over the lane); _DEBUG=1: a log line per frame where it acts (first drive)
export NERO_MOT_FLIP_DEFER=1.0,-0.5,1.0,0.2,1.0   # flipspeed_1030: multi_object_tracker: a vehicle track whose speed suddenly turns reverse is not turned 180 deg at once; it stands at its heading until 0.2 s of measured positions show it moving (then as stock): no runaway ghost on a standing truck (10-29 17:07 #5 obstacle_cruise 0 km/h)
export NERO_PID_SLOPE_STOP=0.02,0.25,1.33,3.0   # slopestop_1029: pid_longitudinal_controller, a stop on a down-grade (measured pitch below -2 %, full from -4 %) adds 1.33 x g sin(grade) to the brake while stopping (and in the last 3 m while the robot runs ahead of the plan): it no longer speeds up through its stop point (10-29 51377)
# give-way off (Ahmed 2026-11-01 13:5x: "turn off the giveway its not ready yet"): export NERO_SOA_CORRIDOR_GIVEWAY_CRAMPED=1.5,0.3,1.0,2.5,4.0,1.2,6.0,0.2,30,1,1,0.5   # weave_1029: the give-way keeps right ONCE per stream of oncoming cars (stays 6 s after the last, one smooth return), only for cars heading within 30 deg of head-on, no early wait for far / slow cars, no hard stop on box jitter, never a line out into the oncoming lane while giving way
# give-way off (Ahmed 2026-11-01 13:5x: "turn off the giveway its not ready yet"): export NERO_SOA_CORRIDOR_GIVEWAY_PARKED=1   # weave_1029: while keeping right for an oncoming car, parked cars on the right keep the module's own margins (never inside its hard margin)
export NERO_SOA_AMBIGUOUS_FRAGMENT=0.5,1.0,0.1   # retaa_1030: a standing car first reported as an UNKNOWN fragment keeps the fragment's standing history (a target at once, moved distance from its own place); the fragment's line counts as approved for it only if it keeps the car's hard margin + 0.1 m, else the module shifts, or stops before it (firm, >= -2.0 m/s2) until a line does (QUEUE RETAA)
export NERO_IX_PRIORITY_NO_EXIT=1.3   # neverslow_1030: intersection module, at a stop-sign T mouth whose every way on is a turn, a car faster than all of them, not braking, that cannot stop at its line is a violator from first sight: the robot stops 1.3 m clear of its straight path (10-29 15:55 #3, 0.51 m)
export NERO_IX_CROSSING_HOLD_FOLLOWER=1.2,25   # followturn_1030: intersection module, crosshold: a car behind the robot along its own trail through a stop-sign turn (within 1.2 m of the trail, heading within 25 deg of it) is a follower, not a crosser: no stop mid-turn for the car following it (10-29 15:57 #5, 3.0 s at -3.4)
export NERO_IX_CROSSING_HOLD_STOOD=2.0,0.1,1.0,1.3   # besidebus_1030: intersection module, crosshold: a vehicle that stood beside the robot's approach counts as moving (crosser, no-start, slow mover, re-arm) only once both ends of its box move beyond its own noise: no stop mid-turn for a standing bus whose tracker box / speed jitters (10-29 20:47 #17, stopped at +0.5 m)
# give-way off (Ahmed 2026-11-01 13:5x: "turn off the giveway its not ready yet"): export NERO_SOA_CORRIDOR_GIVEWAY_ROWSIDE=1   # cgwside_1101: static avoidance corridor give-way: a parked object standing between an oncoming car and the robot's lane does not push that car toward the robot (a parked car far beside a turn exit was taken as an oncoming car and the plan left the lanes)
export NERO_IX_YIELD_INTENT=2.0,6.0,0.5,0.3,1.5,1.0,0.3,6,1.0,0.5,2.5,6.0,0.5,0.3   # yieldsignal_1101 + yieldroll_1103: intersection module: a car that braked and now stands / crawls clear of the robot's way while the robot waits is letting it go: the robot leaves without the 1.5 s collision hold (mapped junctions) or crosswait's 2 s wait (stop-sign mouths); judged again every cycle, revoked the moment that car speeds up (QUEUE YSIG). yieldroll_1103 (fields 11-14): the same also while the module's own stop still brings the robot to its line (<= 2.5 m/s, within 6 m), and a car whose own positions stay within 0.3 m for 0.5 s stands (its reported speed trails a hard stop by ~1.2 s) (11-02 13:31 #28)
export NERO_VAL_BODY=0.25,1.0,10,0.8,0,0,0.3,25,3,2.5,0,25,0.1,0.5,3,7,45   # valrange_1101: perception obstacle_pointcloud_based_validator: a CenterPoint vehicle box whose 0.52 m obstacle band is empty (ground filter / raised road / far range) is still validated by its lower body in the raw lidar cloud (>= 10 points 0.25-1.0 m over its own bottom, >= 7 from 45 m, spread >= 0.8 m; within 25 m >= 0.3 m in height; beyond 25 m also >= 3 points 0.1-0.5 m over its bottom = bumper / sills / wheels, which a bar or branch over the road does not have), and only if a vehicle box stood within 2.5 m in one of the previous 3 frames (one-frame boxes on a kerb / shrub / cabinet never validate); boxes the stock count keeps are unchanged. Far oncoming and standing cars reach the tracker from about CenterPoint's first frames (10-29 trips: median 42.0 m instead of 34.6 m). The validator then runs inside /pointcloud_container (raw cloud intra-process)
export NERO_PID_START_LEAD=0.6,3.0,6.0,-1.5,2.0   # pulloff_1101 + yieldroll_1103: pid_longitudinal_controller, a departure from a stop in LaneDriving: the velocity target is the plan's own speed 0.6 s ahead (faded out by 3 m/s; only when higher than the car's target; not with a stop point within 6 m); a departure the plan takes back stops at <= -1.5 m/s2; a place where a lead departure was cut short gets the car's start until the robot has left (QUEUE PULLOFF). yieldroll_1103 (5th field): a stop point that jumps away (>= 2 m, beyond 6 m) while the robot still rolls toward it starts such a departure too, with the plan's speed 2.0 s ahead faded out by 3 m/s and the plan's braking tail not fed forward (QUEUE RREL)
export NERO_PID_ROLLING_RESET=1   # pulloff_1101: pid_longitudinal_controller, upstream #10684 (d1b44201c): a release while still rolling no longer keeps the brake on for ~1.2-1.7 s (QUEUE PULLOFF)
export NERO_MPC_CONVERGE_WINDOW=0.3   # pulloff_1101: mpc_lateral_controller, the steering-steadiness window before the robot may start moves from 1.0 s to 0.3 s (same 0.01 rad test) in LaneDriving; Parking keeps 1.0 s (QUEUE PULLOFF)
# stagewatch_1102 (trajstall, QUEUE TRJ2, 2026-11-02): a read-only observer of the planning chain. When the trajectory
# stalls (the 11-01 MRMs) it names the stage and what the planning processes' threads did: [NERO_STAGE_WATCH] lines in
# /rosout (captures). Publishes nothing. Needs the universe commit (package autoware_nero_stage_watch + the group in
# tier4_planning_launch planning.launch.xml). Rollback: comment this line out (the node is then not launched).
export NERO_STAGE_WATCH=1
export NERO_DBT_VISIBLE_END=0.3   # parkghost_1102: perception detection_by_tracker: a vehicle box made from the tracker's merged clusters may not stand more than 0.3 m in front of the vehicle's visible end on the side facing the lidar (else it slides back along its length, <= 1.5 m), and points of a tracked pedestrian / bicycle / motorcycle are not used for a vehicle's box: a parked car's track is no longer walked forward by its own prediction while CenterPoint misses it (11-02 12:53 phantom across the road, QUEUE GHOSTX)
# bppstall_1103 (bppstall, QUEUE TRJ2, 2026-11-03): behavior_path_planner's cycle without per-call path copies (11-02 13:24-13:28: BPP at
# 3-7 Hz in the 72467 -> 44311 street and at the 153664 lane-change hold -> trajectory-rate WARN -> emergency stops). The same numbers
# (check mode: 0 mismatches). Needs the universe commit (BPP common + static avoidance + lane change). Rollback: comment this line out.
export NERO_BPP_PROJ_FAST=1
# lidphase_1104 (QUEUE LIDPHASE / CONCATPHASE, 2026-11-04): the lidar concat node groups the four scans by their stamps (advanced
# matching, offsets 0, +-0.04 s noise window per lidar) instead of by arrival. With the gPTP lock (nero-ptp4l-lidar, applied 11-04
# 15:49) the four scans start together and group exactly; it also ends the next-scan pairing after a lost scan (car 11-04 17:0x:
# 1 % of groups > 80 ms, 3 missing of 302). Offline on window 074: locked span 0.3 ms / age 114 ms, pairing 0 %; unlocked == the
# car (span 75.7 / age 182.6, no split). Needs launch 9b20dba. Rollback: comment this line out (unset = naive, as before).
# [2026-11-11 PHASELOCK] retired: the LiDARs are PTP-locked on a PPS-disciplined clock and phase-locked so every cloud starts
# on the 100 ms grid; the matching lives in concatenate_and_time_sync_node.param.yaml (advanced, measured offsets, 5 ms).
# This override (+-40 ms, zero offsets) dates from free-running LiDARs. Uncomment only for unsynced LiDARs.
# export NERO_LIDAR_CONCAT_MATCH=advanced,0.04
export NERO_MOT_STAND_SPEED=0,2.0,1,0,0.15,8   # trkup_1110: fields 5-6 (camghost: the start boost re-verified 0.15 m, fires only from a view turned <= 8 deg) | vstoplag_1104: multi_object_tracker: the PUBLISHED speed of a vehicle whose boxes stand is 0 (a hard stop read at once instead of a slowly decaying tail) and a car starting after a stand is published at its measured speed (11-02 #28: a hard stop read ~1.2 s late); output only, the tracker's filter, association and positions untouched
export NERO_MOT_DEDUP_EXPORT=1   # trkup_1110: multi_object_tracker (upstream main 0.53.0 since trkup_1110): a detection stream never re-exports a stamp it already exported (MOTDUP: the window-end message was applied twice)
export NERO_MOT_KEEP_STANDING=20,0.5,0.35,1.0   # trkup_1110: an established standing vehicle track (>= 20 measurements, <= 0.5 m/s) is never absorbed by a younger track and is kept 1.0 s without a box (upstream dropped it after ~0.6 s and re-born it with a false speed)
export NERO_MOT_NEWBORN_REV=8,0.8,2.0   # trkup_1110: a young vehicle track's reverse speed is published only once a detection update kept it (upstream: the first box jump = the speed, 4-19 m/s on standing cars)
export NERO_MOT_UNKNOWN_CONFIRM=5   # trkup_1110: an UNKNOWN track is published only from its 5th measurement (the 0.44.2 count; upstream ~2 published flat ground flickers -> 0.0-0.5 s obstacle_stops), unless the mover rule measured it moving
# trkup_1110: on the upstream tracker NERO_MOT_FAST_BIRTH / SIGN_BELIEF / SPAWN_PRUNE / TURN_ONSET have no code (inert; kept for a rollback to the 0.44.2 tracker)
export NERO_MOT_FAST_BIRTH=3,0.15,0,3.0,30,1.0   # realize_1104: multi_object_tracker: a vehicle track whose measured boxes move >= 3 m/s within 30 deg of their heading, with no published vehicle within half lengths + 1.0 m, is published from 3 distinct detection frames (the last within 0.15 s) instead of the stock count; the filter, association, states and positions are the car's (publication only); needs vstoplag_1104 (QUEUE REALIZE)
export NERO_VAL_MOVER=4,0.7,0.3,3.0,30,1.0,0,0,3,4000,0.35,20,3,0.3,0.8,4.5,2.0 NERO_VAL_PED=5,4000,0.9,6,1.5,0.8,0.25,0.5,8,1.0,0.5,2.2,3.5,0.5,2,0.15   # realize_1104: perception obstacle_pointcloud_based_validator: a CenterPoint vehicle box the point count drops is kept when its own CenterPoint chain moves on a line (>= 4 boxes in 0.7 s, >= 3 m/s, within 30 deg of its heading) on a road-standing raw body that left its place 0.3 s earlier (no twin overlapping it across); a dropped pedestrian / bicycle box with a raw body that walks on a line or stands isolated is kept (people tracked from ~25 m instead of ~12 m); far oncoming / crossing cars reach the tracker 0.3-2 s sooner (QUEUE REALIZE, VALPED)
export NERO_MOT_SIGN_BELIEF=3.0,0.25,0.5,1.0,30,0.1,1.389,10.0,1.3,0.2,0,0,0,4.0,0.8   # signbelief_1106: perception multi_object_tracker: a vehicle track's heading sign (front / back) from the votes of all its boxes and its measured motion (port of upstream #13050) instead of its first box; the only 180 deg turn of a vehicle track (NERO_MOT_FLIP_DEFER then only holds a sudden reverse speed at 0 while 0.2 s of positions decide): parked cars no longer shown backwards for life, no mirrored newborn walked toward the path (11-04 b38, 11-02 GHOSTX)
export NERO_MOT_TURN_ONSET=0.5,3.0,30   # yawlag_1106: perception multi_object_tracker: a vehicle moving forward at >= 3 m/s may start turning in the filter (its turn-rate state keeps a yaw-acceleration noise at zero turn rate, as upstream #11230): the published heading of a turning car follows its turn at CenterPoint's own pace (at-speed census turners ~0.2-0.9 s sooner at 10 / 20 deg), fewer re-births mid-turn; slower vehicles as before (QUEUE YAWLAG)
export NERO_IX_PRIORITY_EVIDENCE=0.5,1.0,1,1   # predleft_1105 (PREDLEFT): intersection module, priority rule: a car's motion from its own positions (hand-over / heading flip / fresh track restart its record, a swing counts only if its positions turn too, turning only toward its turns across the robot, the robot's sign-free right turns too); 4th field 1 = no left turn anticipated from a car that may go straight on (Ahmed 11-03 #80, 11-04 a6, DECISIONS PREDLEFT-ANT (a))
export NERO_IX_PRIORITY_TURN=1.0,6,0,2,1.5,4,1.5   # predleft_1105: a car whose own positions over 1 s turn >= 6 deg toward its turn across the robot (2 messages, only once settled along its lane for 1.5 s: the census of our left turners, 0 false of 33 straight-goers) is a potential violator, checked also after the robot's pass judge line
export NERO_IX_YIELD_REVOKE=0.5,0.4   # yieldrevoke_1103: intersection module: a driver who stopped for the robot (yieldsignal_1101's yield) and then drives on after all is re-judged at once: no creep / priority exemption takes him as yielding again (they cost 0.3-0.5 s), the pull-away model checks him, and the robot stops only where its own stop ends >= 0.5 m short of his way, else it goes on; also after a commit that rested on his yield (QUEUE YREV). Unset = the car.
export NERO_IX_PRIORITY_TURN_EARLY=0.7,6,2.0,15,2,1   # ixturnev_1106 (IXTURNEV, needs predleft_1105): intersection module, priority rule: predleft's turn evidence also from the heading of a car's own positions over 0.7 s (>= 2.0 m moved, within 15 m of its turn line, 2 messages, settled as TURN), and TURN's settled gate counts its computable values as the left-turner census measured it: an oncoming car turning across the robot is read 0.1-0.3 s sooner (census turners; up to ~0.7 s for a car first seen within ~40 m), no straight-goer more (Ahmed 11-05 "be dynamic if he starts going in our lane then start braking")
export NERO_IX_ADJACENT_OWN=1.0   # ixovt_1107 (IXOVT): intersection module: a car that passed the robot and cut in ahead (came along its own lane) is no crossing conflict through its exit
export NERO_BS_DETECT_NON_VRU=0,2.0,1.0,0.5,60,1.2,0.3,1.5,0.5   # ixlpass_1107: blind_spot module, LEFT turns: a car / truck / bus passing the robot on its left (oncoming lane / the left part of its lane) holds the robot at its line until it has crossed the turn path (QUEUE IXLPASS)
export NERO_CRUISE_KERB=1.0,2.5,1.5,2.0,1.2,4.0,0.35   # kerbout_1106: motion_velocity_planner obstacle_cruise brakes / holds for a vehicle that stood at the kerb beside the robot's way and starts to move into it (a pull-out ahead, a reverse-out across; QUEUE KERBOUT); unset = the car
# jolt_1105 (QUEUE PTH, 2026-11-05): lidar motion compensation in 3D. A pothole / bump at 17-20 km/h pitches / rolls the body
# 4-7 deg within one 100 ms sweep; the 2D correction (speed + yaw rate) left the road 4-11 m ahead lifted 0.15-0.5 m -> an UNKNOWN in
# the path (10-29 19:02:24 obstacle_stop -3.4, 10-27 20:53:50 blob) or an AEB cluster (10-29 20:42:00.6 / 18:59:27.8 emergency
# stops). Each lidar's distortion corrector runs upstream's 3D mode (IMU roll / pitch / yaw rate) and the concatenation brings each
# scan from its first point's time to the group's stamp in 3D (IMU). Needs the universe commit (autoware_pointcloud_preprocessor)
# and this sensor kit commit. Rollback: comment this line out (unset = 2D, as before).
export NERO_LIDAR_MOTION_3D=1
# jolt_1105b (QUEUE PTH, 2026-11-05): ground + height filter levelled to the road. The scan ground filter and the obstacle band's
# ceiling (vehicle height 0.52 m) worked in base_link: a body pitched / rolled by a pothole, a bump or braking lifted the road into
# the band or squeezed a real object out of it. Per cloud the road plane is fitted from the cloud's own low points 2-12 m ahead
# (robust line per axis, tilt <= 8 deg, else base_link as before), the points are classified and cut at the ceiling in that road
# frame, and the kept points are output unchanged in base_link. Needs the universe commit (autoware_ground_segmentation +
# tier4_perception_launch: the common crop box passes +1.5 m only with this switch). Rollback: comment this line out (unset = base_link).
# heightband_1108 (2026-11-08 drive: #19 truck seen as its wheels until 7.6 m; parked cars / kerbs / walls as low UNKNOWN fragments,
# 10 of 29 captures): the ceiling is 1.30 m (roof 1.24 m + margin) instead of "1" = vehicle_height 0.52. Rollback: back to 1.
export NERO_GROUND_LEVEL=1.30
export NERO_E1R_NEAR_DUST=1   # aebdust_1106: the same E1R component also drops DENSE dust in front of the bumper (the weak-return stage keeps its core by design): returns < 2.5 m from the E1R, ahead (x > 1.0, |y| <= 2.0, 0.08 < z <= 0.6 base_link) that are on no range-image surface or line, in a neighbourhood that is mostly such returns and not a plane, only in dust frames (a burst of >= 60 weak ones in |y| <= 1.3, mostly weak, held 1 s while >= 3 remain); it publishes its open frames for NERO_AIRY_NEAR_DUST. The 10-29 / 11-04 phantom AEB emergency stops and the obstacle_stop that followed them (QUEUE AEBD2). Needs NERO_E1R_NEAR_WEAK. Sensing only.
export NERO_AIRY_NEAR_DUST=1   # aebdust_1106: the side Airys run the same dust tests as followers of the E1R stage: only within 0.3 s of an open E1R dust frame, only in front of the bumper (x > 1.0, |y| <= 1.5, 0.08 < z <= 0.6 base_link, < 3.5 m from the Airy), only off every surface / line of their own range image (the 11-04 14:46:32 / 18:21:19 obstacle_stop on the left Airy's view of the dust; QUEUE AEBD2). Needs NERO_E1R_NEAR_DUST. Sensing only.
export NERO_E1R_BLOOM=1   # unkshape 2026-12-03 (QUEUE UNKOUTLINE-1203): sensing autoware_near_weak_return_filter (the E1R component) bloom stage: drops the very weak halo (intensity <= 3, <= 0.1 x the core) a saturated reflector (intensity >= 100) smears into the E1R pixels around it (<= 0.11 rad azimuth, <= 0.033 rad elevation) at its own range, only 6-25 m from the sensor and never a column that stands at that range outside the reflector's rows (z 0.35-2.5 m: a person / pole). 11-29 17:38:21: a parked car's UNKNOWN outline followed that halo 0.85 m toward the path -> obstacle_stop -2.57. Needs NERO_E1R_NEAR_WEAK + the universe commit. Rollback: comment this line out.
export NERO_IX_GEOM_CACHE=1   # trjrate_1109b (QUEUE TRJ3): planning behavior_velocity intersection module: the same decisions with less per-cycle work: the per-object attention-lane test on lanelet polygons kept instead of rebuilt, the module's 0.1 m spline of the whole path through an exact copy of the resampler (a binary-search segment lookup instead of a scan from the path end per sample; geometry reused between the junction's instances when their input is bit-identical; moved, not copied three times), the lanelet angle without per-segment allocations. Rollback: comment this line out (unset = the car).
export NERO_BPP_GEOM_FAST=1   # trjrate_1109b (QUEUE TRJ3): planning behavior_path_planner (common utils, static avoidance, goal planner): the same results with the lane geometry kept instead of rebuilt every cycle: expanded lanelets, lanelet polygons (isInLanelet, closest lanelet, closest route lanelet near the pose, point in lane), the combined lane shape static avoidance tests every candidate-path point against, the closest centreline segment; the drivable-area loops with exact box / grid prefilters; resamplePathWithSpline without its quadratic scan. Rollback: comment this line out.
export NERO_RDTC_FAST=1   # trjrate_1109b (QUEUE TRJ3): planning remaining_distance_time_calculator: the same remaining distance with the goal's lanelet found once per route, ego's lanelet on kept polygons (box lower bound), the shortest path reused while ego's lanelet is the same (was every road lanelet's polygon twice per cycle). Rollback: comment this line out.
export NERO_BPP_DEBUG_ON_DEMAND=1   # trjrate_1109b (QUEUE TRJ3): planning behavior_path_planner: the module managers' info / debug / drivable-lanes marker arrays (debug only; nothing reads them but RViz) are built and published only while their topic has a subscriber; a subscriber gets exactly the same messages. Rollback: comment this line out.
export NERO_MOT_STILL_BOX=10,3.0,0.5,1.0,1.5,1.5,0,6.0   # boxyaw_1108: perception multi_object_tracker: the PUBLISHED box of a standing vehicle track at least 6 m long (truck / bus / trailer), or one just born on a standing UNKNOWN, takes the heading its own lidar points give (median of detection_by_tracker's L-shape fits of the last 3 s, at birth also the UNKNOWN's outline; only within 10 deg), united with a measured outline; never closer to the robot's line than today, never smaller; filter state, moving vehicles (> 0.5 m/s), cars < 6 m and every other class untouched (11-08 #19: a parked truck box 4-5 deg off reached 0.47 m from the path, obstacle_stop hard stop at 6 m from 20 km/h). Rollback: comment this line out (unset = the car)
export NERO_SHAPE_UNKNOWN_CHI=0.8,0.5,0.02,1500,0.05,0,1.2   # camwall_1110 (carries wallbox_1108c): perception shape_estimation: an UNKNOWN cluster whose convex hull comes within 1.2 m of the planned trajectory gets the outline of its points (chi-shape, concave where the points leave a gap wider than 0.8 m) instead of the hull, so a work-zone wall on the 1.30 m band (barriers + hoarding, 80325-80351) no longer gets a hull over the open road next to the robot (QUEUE WALL130). Rollback: comment this line out (unset = the convex hull)
export NERO_MOT_UNKNOWN_STILL_FP=0.5,0.3,0.08,2.0,0.5,0.3,2.0,12,0,0,0.12,99,1.2,2.5,0.2   # camwall_1110 (carries wallbox_1108c): perception multi_object_tracker: an UNKNOWN's published footprint moves only with motion its measured outlines show (both ends), so a wall revealed as the robot passes no longer slides toward the path on a false speed; a still one publishes the union of its recent outlines (a corner's sparse tip stays in it), field 15: only outlines the latest one supports within 0.2 m (a one-frame road-ring outline of a hedge is not kept); simplified near the plan only by filling small dents (planner load = the car's) (QUEUE WALL130). Rollback: comment this line out (unset = the car)
export NERO_MOT_UNKNOWN_STILL_FP_GAP=2.0,5   # camwall_1110 (with NERO_MOT_UNKNOWN_STILL_FP): a track measured again after a gap keeps its previous outline (<= 2.0 s old) as motion evidence instead of the filter's false speed; field 2: only for a track measured >= 5 times (a flat road-level ghost no longer gets published through it: 11-08 17:24:15) (QUEUE WALL130). Rollback: comment this line out
export NERO_MOT_UNKNOWN_CAM_STILL=0.6,8,1.5   # camwall_1110: perception multi_object_tracker: a still UNKNOWN (its outlines show no motion) that camera0's 16-class mask sees as wall / barrier / kerb / vegetation (>= 60 % of >= 8 visible samples) with NO person / vehicle / bike pixel or box in it is published standing (twist 0); the decision is kept per track up to 1.5 s; a road user in the image region, no camera data or a dead camera = the car. Removes the hedge / wall false speeds that held the robot at crossings (11-08 17:21:11 / 17:21:26) and let static avoidance drop its shift. Needs camfront_1109 live with NERO_CAMERA0_MODEL (below) (QUEUE WALLCAM). Rollback: comment this line out
export NERO_SOA_UNKNOWN_STILL_CLOCK=1.2,5.0   # camwall_1110: planning static avoidance: a still UNKNOWN keeps its stop clock across module instances, single fast samples below 1.2 m/s are noise until fast for a while (5.0 s cap), so a work-zone wall is not re-judged MOVING each time a new instance starts (QUEUE WALL130). Rollback: comment this line out
export NERO_MERGER_UNKNOWN_HULL=0.64   # camwall_1110: perception object_merger: a concave UNKNOWN outline the overlap test keeps is dropped only when the test on its convex hull passes (the car's own decision) AND known vehicles cover >= 64 % of its outline: a one-frame cluster of a cut-in car + a parked car is absorbed as on the car, walls (<= 57 % covered) stay (11-08 19:13:33.8 stop-now at 20 km/h) (QUEUE WALL130). Rollback: comment this line out
export NERO_DIAG_HZ=10   # diaghz_1111: localization + control: gyro_odometer, NDT initial pose, localization_error_monitor, the controller (MPC + PID force_update) and control_validator send each /diagnostics status at most 10 times per second, and at once whenever its level or message changes (a WARN / ERROR and its clearing are never held back; control_validator is held back only while every check is valid). /diagnostics was 600-1050 arrays per second; these six sent 657 of them. Unset / below 2 = as before. Rollback: comment this line out

# mainlane_1111 (2026-11-11): main-road lane changes (ABLC able to run, SOA hand-off, terminal overrun, rear-gap rule without indicators)
export NERO_ABLC_LANES=1 NERO_ABLC_CENTRE=1.0,3.0,20 NERO_ABLC_WAIT=3.0 NERO_SOA_ABLC_HANDOFF=1.0 NERO_ABLC_CROSS=0.3,0.0

# cpusafe_1112 (2026-11-12): two debug evaluators left out (universe launch switches). Both only publish metrics; nothing on
# the car subscribes to them and the trip bags do not record them. Parked engaged car: processing_time_checker 6.1-6.3 and
# planning_evaluator 3.6-4.2 % of one core. control_evaluator stays (the bridge's dashboard reads its metrics).
# Rollback: comment these lines out (unset = launched as before)
export NERO_PROCESSING_TIME_CHECKER=0 NERO_PLANNING_EVALUATOR=0

# jetson-eff 2026-12-12: /sensing/time_health (drivers nero_time_health, started by the sensor kit's sensing.launch.xml) with
# the bridge's lean executor pattern: no parameter services, no default QoS event handlers, wait set kept, plain calls. Same
# callbacks, same order, same outputs (19 statuses / *_valid flags identical 4 of 4 runs). Orin bench at car rates: 11.0 -> 2.2 %
# of one core. Needs the drivers commit "perf(nero_time_health): NERO_TIME_HEALTH_LEAN"; without it the variable is ignored.
# Rollback: comment it out (unset = rclpy.spin as before).
export NERO_TIME_HEALTH_LEAN=1

# mainlane_1111u (2026-11-11): upstream planning fixes ported behind switches (needs mainlane_1111)
export NERO_SOA_FIX_10669=1 NERO_SOA_FIX_10890=1 NERO_SOA_FIX_11106=1 NERO_SOA_FIX_11302=1 NERO_SOA_FIX_13008=1 NERO_ABLC_FIX_10669=1
# in the code, not turned on yet: path-wide (they reach every module; simulated only on lane-change scenes):
# export NERO_BPP_FIX_10989=1 NERO_BPP_FIX_12039=1 NERO_BPP_FIX_12576=1 NERO_BPP_FIX_11288=1
export NERO_SOA_SQUEEZE=0.3,0.6,1.4,0.8,40,8,1.5,4,1,10,0.65,1.0   # squeeze_1114b: where a still barrier and a standing car queued beside it narrow the way, static avoidance squeezes through: recognised as soon as the queued car is in range (on the other side, within 10 m of the barrier), centred in the gap from then (never under 0.3 m to a queued car), the corner's own outline instead of its one-pose box, 1.4 m/s beside the queued cars; moving cars keep RSS
export NERO_SOA_ENVELOPE_CAP=0.5   # soa1_1116: static avoidance keeps an object's envelope at most 0.5 m past its CURRENT box + class buffer (stock: grow-only union / keep-if-inside up to 5x the box: 11-15 A1-A7 / B1 / B5 go-arounds and stops for parked cars)
export NERO_SOA_FRAG_STAND=1.0   # soa1_1116: standing >= 1.0 s at NERO_SOA_AMBIGUOUS_FRAGMENT's stop while the approved line keeps the vehicle's hard margin (only the +0.1 m tolerance missing) releases the stop (the extra line could never become ready at a standstill: 11-15 B2 stood 12.6 s + 2 takeovers)
export NERO_SOA_SIDE_LANE=2.0,1,1,3.0,1   # soa2_1116: static avoidance, a pass that takes the robot's body out of its lane waits until cars behind / alongside in that lane are 2.0 m clear of it (upstream's default; the 0.4 tuned for in-lane nudges let the robot swing in front of cars at 50-63 km/h: 11-15 B8); an in-lane nudge is not cancelled by a car keeping its own lane; a car appearing from behind mid-shift holds the shift inside the lane (gentle stop before the target unless the hold keeps its hard margin); a wait for such a car is held until the robot has started its shift (no 'overran dead line' pass)
export NERO_SOA_DEFICIT_STOP=0.2   # soa2_1116: static avoidance, a NEED_DECELERATION stop for a hard-margin deficit <= 0.2 m ends before the target at <= -1.5 m/s2 instead of at the module's stop line (11-15 B5: a standing truck's false-speed box, 0.13 m, -2.8 / -4.0 m/s2)
export NERO_SOA_SIDE_RELEASE=1.0   # soaside_1116: soa2's wait for a car behind before an object (NERO_SOA_SIDE_LANE) also ends once that object has needed no shift for 1 s (15 Nov 14:44 fork pole: the robot stood for good)
export NERO_SOA_DRIVABLE_MERGE_AHEAD=50   # lcstub_1115: static avoidance on a just-approved lane change: the soa14 lane merge also when the manager's overlap cut would chop the path ahead of the robot within 50 m (KRS change 1: a 5 m path stub -> -4.6 m/s2 brake for nothing)
export NERO_SOA_ROUTE_LC_PASS=12   # lcpass_1115: static avoidance gives a car on the route-change side to the lane change only when a lane change can pass it (its near end >= 12 m past where the change zone starts); else it swings round it itself (King Rd South start, 11-04 15:09: a car at the right kerb where the left lanes begin -> the robot stood behind it for good)
export NERO_MOT_STAND_HOLD=0.3,0.5,1,0.5,2,0.05,0.2,1,0.05,0.05,0.02,0.05,0.5,1.0,3,1.0,0.3,0.3,1,0   # trkstand_1115: perception multi_object_tracker: the PUBLISHED box of a standing vehicle (CAR / TRUCK / BUS / TRAILER, <= 0.3 m/s) is held from its own CenterPoint boxes (running estimate, centre gain >= 0.05, heading >= 0.02); detection_by_tracker refits no longer turn / shift it (11-08 replays: > 2 deg turns 7.7 -> 1.2 %, union reach 0.44 -> 0.23 m; closed loop: static avoidance active 42.4 / 30.0 -> 24.2 / 22.3 % of moving time, vehicle envelope / box 2.07 / 2.01 -> 1.64 / 1.49). Released at the first publish the car reads >= 0.5 m/s (its first motion keeps the car's time and place), on 0.2 m of forward box motion or 0.5 m of displacement; the held centre is moved to the car's whenever the car's is > 0.3 m nearer the robot or its path. Filter, association, speeds untouched (unset = the car). Rollback: comment this line out
export NERO_MOT_CLASS_HOLD=3.0   # trkstand_1115 (with NERO_MOT_STAND_HOLD): a standing vehicle's class change between CAR / TRUCK / BUS / TRAILER is published only after 3.0 s (6.4 -> 0.58 flips per standing track-minute = the old tracker); a person / bicycle / UNKNOWN label is never delayed. Rollback: comment this line out
# export NERO_MOT_CLASS_CAM=0.3,1.5,3,0.67,1.0,0,0.5,5   # trkstand_1115: OFF (code installed, inert): camera0's class witness for standing CAR / TRUCK / BUS and standing UNKNOWN -> vehicle (outline unchanged). Closed loop on the 11-08 trips it made static avoidance MORE active (19:01: 24.2 / 26.7 % lidar only -> 36.7 % with it; the same three episodes on every camera run) and added class flips (2.1 -> 2.5 per standing track-minute: it disagrees with the lidar class on ~90 tracks per trip), so it fails "the camera must never make the lidar-only numbers worse" (Ahmed 11-15 20:4x); next: cam-1. Do not uncomment without a new closed-loop proof.
# export NERO_MOT_CAM_SPLIT=/perception/object_recognition/tracking/objects_lidar   # cam1_1116: OFF (code installed, inert). With any camera stage of the tracker on: the tracker also publishes its output WITHOUT the camera's decisions on this topic and detection_by_tracker reads it (tier4_perception_launch takes its input from this variable), so a camera class never feeds the tracker back through detection_by_tracker's class-dependent refits (cam-1: the cause of trkstand_1115's 19:01 camera-witness episodes at 19:05:11 / 19:10:28). Unset = the car. Rollback: comment out
# export NERO_MOT_CAM_LENS=921.7319,986.3,0.00562985,-0.01202434,-0.01959571,0.0,0.3,0.0   # cam1_1116: OFF (inert while no camera stage is on). camera0's true focal for the tracker's camera projections: the camera0_rect node remaps the fisheye with f 921.73 but the lens is ~986 px (fit on 15,170 standing vehicles of the 11-08 trips, held out per trip: box centre error 12.5 -> 5.0 px, side bias +-13-19 -> +-1-2 px; datasheet ~1000 px); with the pinhole, objects on the image sides were drawn up to 35 px toward the centre. Unset = the camera_info pinhole
# export NERO_MOT_PERSON_CAM=10,15,2.5,2.0,0.3,4.0,25.0,4.0,0.2,0.1,0.3,0.02,0.3,2.0,0.5,1   # cam1_1116: OFF until DECISIONS CAMPED (the relabel class) and soa-1's B8 replay. A standing lidar PEDESTRIAN / BICYCLE that camera0 sees clearly 4-25 m ahead with a camera vehicle box ON it and no person box / pixels near it (10 of 15 frames in 2.5 s; any person frame on the track ever = never) is published UNKNOWN with its shape unchanged. 11-08 trips: only green waste containers / street furniture relabelled (eye-checked), closed loop within the lidar-only numbers; 11-15 B8 needs Area 2 (static avoidance keeps the line it registered while the container was a pedestrian). Needs the two lines above. Rollback: comment out

# ixfollow_1115 (2026-11-15, QUEUE IXFOLLOW): intersection module, stock collision check: a car queued BEHIND the robot that follows it in
# through the robot's own lane (its predicted paths meet the robot's lane at the robot's rear, or inside the lane behind the robot, heading
# along the lanes the robot came along; the car itself behind the robot now, within 2 m of its route) is no crossing conflict: no stop at the
# robot for the car behind it (11-08 19:19 at 147778, 15:13 at 53079: the car 5.4-5.5 m behind creeping 0.6-0.8 m/s, two stops at the robot).
# Port of upstream autoware_universe #11361 with those two guards; a log line `[NERO_IX] follower path:` per car and cycle it acts.
# Rollback: comment the line out (unset = the car).
export NERO_IX_FOLLOWER_PATH=45
export NERO_IX_SIGHT_EVIDENCE=0.5,1.0,0.3,0.5,1.0,1,35,0.3,5.0   # sightev_1115 (QUEUE SIGHTPH): the sight rule above takes as an unpublished car only what the lidar hits now: the grid's memory (trails of cars driving away, dropped parked cars) is no car, a blob at a place occupied before starts standing and gains no speed there, a near blob must move like a car, blobs matched best-first, standing objects explain their cells 5 s after they vanish
# sideperf_1117 (10amimprovement 2026-11-16, QUEUE SETLOAD): soa2_1116's side-lane check (does the planned body leave the lane) with the SAME answer,
# faster: the lane polygon's edges indexed by bands, a winding number per footprint corner, boost's own call within 0.1 mm of an edge. 11-08 19:15:51:
# static avoidance worst 56 ms vs 156-216 ms. Check mode (=2): 0 mismatches in 128,860 corners.
# Start and check: launch.log `[NERO_SOA_SIDE_FAST] 1 (1: lane polygon edges indexed by band ...` once, then `[NERO_SOA_SIDE_FAST] totals mode 1` every 20 s
# while the side-lane check runs. Rollback: comment the line out (unset = as before).
export NERO_SOA_SIDE_FAST=1
# ablcmover_1117 (10amimprovement 11-17; universe "feat(avoidance_by_lane_change): no target while moving"): an object off the lane centre is not a target of
# avoidance by lane change while it has been moving continuously for >= 0.5 s (standing objects unchanged; a one-sample speed blip does not count). 8 Nov 19:12:13
# the set changed lanes left around a car crossing and driving off ahead, away from the route's right lane (whole trip F6: 19:11 / 19:12 go-arounds gone, 19:10
# starts as the car pulls away; c20 17:28 three go-around stops gone; c03 14:01 identical). Start and check: launch.log `[NERO_ABLC_MOVER] on` the first time
# avoidance by lane change builds its targets. Rollback: comment the line out (unset = as before).
export NERO_ABLC_MOVER=0.5
# bikenoabsorb_1117 (10amimprovement 11-17; universe "feat(multi_object_tracker): a bicycle track never absorbs a car track"): in the tracker's overlap merge a
# pedestrian / bicycle track never absorbs a vehicle track more than 2x its area; both tracks stay (never fewer objects). A parked car half hidden behind a bigger car,
# first detected as a 'bicycle', kept losing its own track and was shown as a 2.1 x 0.9 m 'CAR' with a new id (TRKCUT). Whole trip F7: vehicle re-births 29 -> 26,
# standing time unchanged. Start and check: launch.log `[NERO_MOT_BIKE_NO_ABSORB] on` the first time two tracks overlap. Rollback: comment the line out.
export NERO_MOT_BIKE_NO_ABSORB=2.0
# frontmiss_vru_1214 (frontmiss M0 EMERGENCY, capture 1797263340-7, 12-14 18:48:51: a standing car with its door open lost its body object; the
# door, published as a PEDESTRIAN, removed the body's UNKNOWN in the merger and absorbed its track in the tracker). Universe "fix(perception): a small road
# user never removes a much larger UNKNOWN" (object_merger + multi_object_tracker). /work/ahmed/frontmiss/delivery/DELIVERY.md; set run
# /work/ahmed/repair/READY_TO_INSTALL.md. Start and check: launch.log `[NERO_MERGER] vru_unknown_ratio=on ratio=2.000`. Rollback: comment the lines out.
# HELD 2026-12-19 (mac/app-38; Ahmed: the CenterPoint fine-tune is the fix, no hand-written rule): frontmiss_vru off = the car's merger + tracker. Undo: remove the "# ".
# export NERO_MERGER_VRU_UNKNOWN_RATIO=2.0   # frontmiss_vru: perception object_association_merger remove_overlapped_unknown_objects: a PEDESTRIAN / BICYCLE / MOTORCYCLE is no reason to remove an UNKNOWN whose footprint is > 2.0x its own (also in the NERO_MERGER_UNKNOWN_HULL test). 12-14 18:48:51 the open door of a standing car (PED) removed the car's body. Rollback: comment the line out
# export NERO_MOT_VRU_NO_ABSORB_UNKNOWN=2.0  # frontmiss_vru: perception multi_object_tracker overlap prune: a pedestrian / bicycle / motorcycle track never absorbs an UNKNOWN track > 2.0x its extent. Rollback: comment the line out
# camveh_1214 (camveh-2/-3 2026-12-15, Ahmed 12-14 ~22:40 'add the labels of the camera ... it doesnt make it hesitant'): camera0's YOLOX
# CAR / TRUCK / BUS / BICYCLE / MOTORCYCLE boxes also label lidar clusters (the camera never makes or drops an object); a camera-only
# vehicle track is published UNKNOWN until it has driven. All five together; needs the C++ roi_class_filter (not NERO_CAMERA0_NODE=py).
# /work/ahmed/camveh/delivery/DELIVERY.md. Start check: [NERO_CAMERA0] ... keeps [PEDESTRIAN, CAR, ...], [NERO_RCF_VEHICLE] on, ... Unset = the car.
# HELD 2026-12-19 (mac/app-38): camveh cleared only together with frontmiss_vru (18:36 / 19:04 replays), so off with it = the car's camera labels. Undo: remove the "# ".
# export NERO_CAMERA0_LABEL_CLASSES=PEDESTRIAN,CAR,TRUCK,BUS,BICYCLE,MOTORCYCLE NERO_RCF_VEHICLE=0.7,1.4,0.8,1.1 NERO_SHAPE_CAMERA_HULL=1 NERO_MOT_VRU_NO_ABSORB_VEHICLE=2.0 NERO_MOT_CAM_VEHICLE_PUB=2.0,1.0
# heightkeep_1117 (10amimprovement 11-17; universe "feat(multi_object_tracker): a cluster update keeps a vehicle's full-box height"): a cluster /
# detection_by_tracker update may lower a vehicle track's height only down to 0.9 x its last full-box height. The obstacle cloud is cut 1.3 m above the road,
# so cluster refits are ~1 m tall and pulled parked cars' tracks to the 1.0 m clamp; the next full box of the same car then failed the 3D overlap check and
# the car got a new id (TRKCUT). Whole trip F9: vehicle re-births 24 -> 18, boxes <= 1.05 m 19 % -> 0.1 % offline. Start and check: launch.log
# `[NERO_MOT_HEIGHT_KEEP] on` the first time a vehicle track takes a cluster update. Rollback: comment the line out (unset = as before).
export NERO_MOT_HEIGHT_KEEP=0.9
# standreseed_1117 (10amimprovement 11-17; universe "feat(multi_object_tracker): re-seed a standing car's held heading from agreeing recent boxes"): when
# >= 5 trusted boxes of the last 1 s agree within 5 deg and the standing hold's heading is 6-45 deg off, the held heading turns toward them by 30 % per publish.
# The hold's running mean let noisy far-range headings outweigh steady near ones: 8 Nov 19:07:30 a skewed parked sedan's box turned 9 deg in one publish
# 8.6 m ahead; now it is right ~2 s earlier and turns smoothly (whole trip F10: heading-error box-fit flags 56 vs 62). Start and check: launch.log
# `[NERO_MOT_STAND_RESEED] on` at the tracker start. Rollback: comment the line out (unset = as before).
export NERO_MOT_STAND_RESEED=6,1.0,5,5,45,0.3
# izparked overnight 11-22 (NeroStation izparked-2/-3; universe 11 commits f16df6f7..7aaa6ada on the 17 Nov set): the 21 Nov Izdihar parked-car captures.
# Planning sim, Izdihar e9, 19:41-19:47 route x3 seeds beside the install set alone: no lane change at B5/B6 (was from 71 m, 38 s in the other lane), out of
# the own lane with nothing to pass 7.4 -> <= 0.1 s, over the centre line with an oncoming car 2.7 -> 0.0 s, B7 side gap 0.44 -> 0.82 m, A1 nose-in car passed
# at walking pace with no stop (46 s, was 54-62 s), 0 hard brakes, must-keeps k21f / k38f hold, cost gate PASS. Rollback: comment a line out (unset = as before).
export NERO_ABLC_NEED=0.4,0.2,3,20,30,6            # avoidance by lane change only when the own lane has no room (robot + 0.4 - 0.2 m) or a row of >= 3 objects forces the body over the line (gaps < 20 m); started within max(30 m, 6 s); shared stand clock
export NERO_SOA_INLANE_SOFT=-0.1,0.15              # static avoidance: the soft margin only as far as the body stays 0.1 m inside the own lane (hard margin never cut; fragment-carried vehicles keep hard + 0.15)
export NERO_OSD_ONCOMING_STILL=1.4,135,0            # obstacle_slow_down: a standing vehicle facing the robot within the module's 1.1 m band is passed at <= 1.4 m/s  [sidegap_1125: third field 0 = only a vehicle LEFT of the path / heading line (oncoming side); was 1.4,135]
export NERO_SOA_BLOCKED_PASS=0.2,1.4,0.1,30        # static avoidance: a corridor blocker far ahead (no oncoming car) -> pass the targets on their hard margin + 0.1 within line + 0.2 at <= 1.4 m/s (slow-down <= 0.8 m/s2) instead of waiting / stopping; no hold once every target is passed; a blocker that itself closes the lane = wait, held while a vehicle is still at its place (izparked-3)

# --- izlanechange-2026-11-24 (Izdihar lane changes after the 22 Nov drive; universe c12f7bc79 + bc76f25fb + d1764df95) ---
# Ahmed 23 Nov: lane changes "dangerous and not as stable as needed"; "it shouldnt keep left from a long distance"; "no standing is
# dangerous ... change the lane in a way that guaruntees the lane is free and its not blind"; "make the lane changes more gradual" =
# "the sharpness of the turn when changing the lane"; "the cancelling of the lane change is janky make things smoother".
# Sim (planning sim, car build beside the set): a route change starts 138 / 73 m before the lane end (car ~600 m); the 22 Nov 14:25 car
# hidden behind the escort needs 0 m/s2 (car: change started blind); no standing at a lane end (given up 87 m before it, re-route);
# turn-in 5.6 deg at 20 km/h (car 11); cancel 0.15 m out and back in 3.2 s with no speed dip (car 0.93 m, 6.5 s); Izdihar trip on
# lanelets e16 189.9 s (car 189.9 s), braking as the car, cost gate PASS. Rollback: comment a line out (unset = as before).
export NERO_LC_GIVEUP=1   # mission_planner: a lane change that missed its last place asks for a new route on /planning/nero/lane_change_giveup (lane_change.param.yaml: missed_change); unset = it is not listened to

# --- lcearly_1124 (24 Nov 14:38: early left signal 735 m before the lane left the route + MRM emergency stop at 20 km/h) ---
# Planning sim, map e20, the car's own 390 tracked objects of 24 Nov: lane-change timing FAIL -> PASS (no left request / lamp on the
# three-lane road), 0 MRM; prediction identical output, 2-3x cheaper (car estimate <= 60-75 ms/frame at the peak, was 243).
# Rollback: comment a line out (each line alone = the car of 24 Nov for that part).
export NERO_KEEP_RIGHT_CHAIN=4          # mission planner: keep right through parallel junction chains up to 4 sections deep (the right lane 2096573 -> 2118558 beside 2096571 -> 2118560)
export NERO_MBP_REF_TRIM=1              # map_based_prediction: no copies of cached reference paths, each cut to what the predicted path reaches (identical output)
export NERO_MBP_LANELET_FAST=1          # map_based_prediction: current-lanelet search without per-segment / per-candidate allocations (identical output)
# jetson-eff 2026-12-12 (12-10 19:40 MRM EMERGENCY_STOP x2: map_based_prediction 94-242 ms among parked cars at 74110/42226, lanelets
# e72). lanelet2's nearest-lanelet query asks the R-tree for all 4533 lanelets (no pruning); where its node boxes overlap one query
# costs ms. The grid gives the same 10 nearest with the same distances; ties that can reach the result are proven harmless or use the
# lanelet2 query. Needs NERO_MBP_LANELET_FAST=1. Orin replay of 12-10 outbound (car build vs this): 0 of 8837 frames differ;
# mean 21.6 -> 4.2 ms, p95 91.5 -> 8.0, max 173 -> 16; window 19:38:30-19:42:30 p95 132 -> 5.2 ms. Rollback: comment it out.
export NERO_MBP_NEAREST_GRID=1          # map_based_prediction: nearest lanelets from a grid instead of lanelet2's whole-tree R-tree query (identical output)

# --- sidegap_1125 (people passed at 0.27-0.33 m; 1.4 m/s past parked cars on the own kerb that face the robot; late truck nose) ---
# With the obstacle_slow_down.param.yaml rows of this package (pedestrian / bicycle, car / truck static 1.0 m/s at <= 0.4 m) and
# NERO_OSD_ONCOMING_STILL=1.4,135,0 above. Planning sim, map e20, scenes from the 22-24 Nov captures: the 23 Nov corridor walker -> waits
# standing (closest 0.49 m at 0 m/s, car 0.46 m pulling off); own-kerb facing cars 1.41 -> 2.16 m/s; obstacle_stop / AEB / MRM untouched.
# Rollback: comment these three lines and set NERO_OSD_ONCOMING_STILL back to 1.4,135 (= the car of 24 Nov).
export NERO_OSD_TYPE_PARAMS=1                 # obstacle_slow_down: per-type speed tables really used (upstream #10672); car / truck / pedestrian / bicycle rows of obstacle_slow_down.param.yaml
export NERO_OSD_PERSON=0.3,0.5,0.3,2,8      # obstacle_slow_down: a person beside / first seen near -> never above ego speed, <= 0.3 m/s below it, down to the table; held until the robot's rear has passed him; a pedestrian walking toward the robot within 0.5 m of its band and 8 m of its bumper -> wait; enters after 2 cycles
export NERO_OSD_CLOSE_LEAD=0.3                # obstacle_slow_down: a vehicle whose table speed falls while the robot is already within the prepare distance (box growing into the lane late) is followed down, <= 0.3 m/s below the robot's speed (stock: the first target is kept)

# --- firsttrip_1124 (Ahmed 24 Nov: "the first trip takes 40 seconds and up to a minute to start but later trips take seconds") ---
# behavior_path_planner builds its route handler (lane map + Lanelet2 routing graphs, ~12 s on the Orin) when the lane map arrives,
# in an idle-priority thread, not on the first route. UNIVERSE PART ONLY (Ahmed 25 Nov): the behavior / motion velocity planners
# (autoware_core 1.1.0, upstream) still build on the first route, so the car's first trip goes ~40 -> ~27 s, not 4 s, until a core
# fork carries the rest. A route before the warm-up ends is planned as today. A stop during the warm-up waits <= 3 s, then the
# container ends (exit 0). Start: launch.log `[NERO_PLANNER_MAP_EAGER] route handler built at map arrival`. Rollback: comment out.
export NERO_PLANNER_MAP_EAGER=1

# --- stops2_1125 (junction stops never named their object in any capture: the module loggers never reach /rosout) ---
# Planning sim: car vs set identical (same stops, 0 MRM, out24 on e23 449.3 / 448.7 s); log only. Rollback: comment a line out.
# stops-2 (2026-11-25, batch JXFOLLOW): junction stops say what they stop for. LOG ONLY: one line per stop through the planner
# node's own logger (reaches /rosout and every dashboard capture), at the onset, on a change of target and once per second
# while it holds. Unset / 0 = the car (no line, nothing else changes).
export NERO_IX_STOP_WHY=1   # intersection module (behavior_velocity_planner): [NERO_IX_STOP] decision + every UNSAFE object (id, class, place from ego, speed, heading, passage s)
export NERO_BS_STOP_WHY=1   # blind_spot module: [NERO_BS_STOP] which check holds (vehicle check NERO_BS_DETECT_NON_VRU / stock VRU check / state-machine margin) + the object
# --- ownlane3_1126 (static avoidance re-plans the whole manoeuvre every cycle from the targets' current needs; OWNLANE-1122) ---
# Planning sim iz_e23: n24 row 7.7 -> 4.3 s over the line, route_b2 floor 22.9 -> 2.4 s; load gate + out24 PASS. Rollback: delete the 6 lines (unset = as before).
export NERO_SOA_REPLAN_ANCHOR=0.2,1.0  # <hysteresis m>,<absent s>[,<hold m> default 30]: plan rebuilt every cycle from current needs, WEAVE (b) hold between needs <= 30 m apart, joined to the robot's shift and rate
export NERO_SOA_STEP_DOWN=3            # ownlane: descent to a car's own level beside it (no trigger with the anchor; kept as tested)
export NERO_SOA_FRAG_GRID=8            # ownlane: the fragment rule compares on the module's 0.1 m grid; within 8 m of the car the plain hard margin
export NERO_SOA_INLANE_HOLD=1.0        # ownlane-2: a row car's in-lane verdict held 1 s at the knife edge (INLANEFLIP-1125)
export NERO_SOA_COMF_FROM_PATH=1       # ownlane-2: comfort judged from the registered path's level (skipped with the anchor)
export NERO_SOA_FRAG_PLAN=1            # ownlane-2: a fragment-carried car planned to the fragment rule's level on the grid (SOAFRAG-SIM)
# --- lateavoid_1126 (static avoidance gets room at a turn's exit from the map's own lanelets; LATEAVOID-1123) ---
# Planning sim: 23 Nov #19 stand -> pass on 3/3 seeds (field map e16), mk_s19_turn stand gone; out24 + load gate PASS. Rollback: delete the line (unset = as before).
export NERO_SOA_TURN_EXIT_ROOM=8,0.95  # static_obstacle_avoidance: room at a turn's exit (8 m back, >= 95 % covered by map lanelets); delete = stock
export NERO_SOA_PARKED_HOLD=0.2,0.2,1.0   # static_obstacle_avoidance: a standing vehicle that was an avoidance target within 1.0 s stays "parked" while its shiftable ratio > th_shiftable_ratio - 0.2 and its centre offset >= th_offset_from_centerline - 0.2 (boxchange; delete = stock)
# parkrow_1126 (nerostation/parkrow, 2026-11-26): append to autoware_launch/config/nero/nero_switches.sh. Rollback: delete these lines
# (unset = the car exactly; each line is independent).
export NERO_SOA_CROSSWISE=60,3.0,0.5,12,0.5,12,1.5   # behavior_path_planner static_obstacle_avoidance: a vehicle standing crosswise (>= 60 deg) at the kerb of ego's lane, still >= 3 s (the next car of a row within 12 m: >= 0.5 s), is a target passed on the lane side; return held 12 m past it; passed at <= 1.5 m/s (7th field = DECISIONS PARKROW-PASS)
export NERO_CRUISE_KERB_TOWARD=1                     # motion_velocity_planner obstacle_cruise NERO_CRUISE_KERB: a vehicle standing across the way (>= 45 deg to the path) starts only when its box is nearer the path than where it stood
# turnentry_1126 (nerostation/turnentry, 2026-11-26): append to autoware_launch/config/nero/nero_switches.sh. Rollback: delete these lines
# (unset = the car exactly; each line is independent).
export NERO_SOA_TURN_ENTRY_ROOM=1.6        # behavior_path_planner static_obstacle_avoidance: a right (left) turn lanelet's outer bound is moved out 1.6 m over its first 10 m (+4 m taper) when the approach lane has a neighbour lanelet on that side and that band is >= 95 % covered by other map lanelets (a car parked at the turn's inner corner, 26 Nov 16:04 3f8b)
export NERO_SOA_FRAG_COMFORT=1.0,1.0       # behavior_path_planner static_obstacle_avoidance NERO_SOA_AMBIGUOUS_FRAGMENT: the stop for a carried vehicle re-rated while the robot moves is put no nearer than the -1.0 m/s2 / 1.0 m/s3 stopping distance when that still ends before the vehicle (else the firm -2.0 stop as today; 26 Nov 16:05:09 3abf)
# turnenv_1127 (nerostation/turnenv, 2026-11-27): append to autoware_launch/config/nero/nero_switches.sh. Rollback: delete these lines
# (each independent; unset = the car exactly). Needs turnentry_1126's NERO_SOA_TURN_ENTRY_ROOM for the third line to act.
export NERO_SOA_OWN_ENVELOPE=1          # behavior_path_planner static_obstacle_avoidance: a vehicle standing skewed to the path is enveloped by its own box + envelope_buffer_margin, its kept envelope is the hull of the union (no path frame), instead of a box aligned with the path pose nearest it that grows as the path turns (26 Nov 16:04 3f8b: corner read +0.74..0.97 m into the turn for +0.35 + 0.1)
export NERO_SOA_STOP_SIGN_FIRST=1       # behavior_path_planner static_obstacle_avoidance: a shift for a target past a stop sign waits for the stop at that line (the robot used to shift 13-14 m before the line into the opposite lane's mouth, 26 Nov 16:04 #8)
export NERO_SOA_TURN_ENTRY_HARD=1,0.1   # behavior_path_planner static_obstacle_avoidance: beside a turn-entry room (NERO_SOA_TURN_ENTRY_ROOM) the margin is lateral_margin.hard_margin_for_parked_vehicle + 0.1 m, not + the soft margin (the robot swung 1.9 m into the mouth; the operator passed 3f8b 0.34 m off its corner)
# holdreach_1127 (nerostation/holdreach, 2026-11-27): append to autoware_launch/config/nero/nero_switches.sh. Rollback: delete these lines
# (each independent; unset = the car exactly). Both act only inside NERO_SOA_HOLD_IN_LANE's hold (on the car since October).
export NERO_SOA_HOLD_REACH=1      # behavior_path_planner static_obstacle_avoidance: the in-lane hold's stop is judged on the path it is placed on (the output path) and placed only where it is reachable at <= 1 m/s2 with 1 m to spare (the bar the hold already promised, now on the right path); else no stop (stock). Was: the guard read the candidate path, the stop landed 0.2-0.4 m ahead of the robot (-2.9 .. -4.0 m/s2)
export NERO_SOA_HOLD_CROSSING=1   # behavior_path_planner static_obstacle_avoidance: no in-lane hold when the safety check is unsafe only for objects ahead crossing the robot's path (35-145 deg to it) with the conflict inside the lane (holding in the lane cannot remove it; stop lines / intersection / crosswalk / obstacle_stop handle it)
# anchorfrag_1127 (ANCHORFRAG-1126): behavior_path_planner static_obstacle_avoidance, NERO_SOA_REPLAN_ANCHOR's re-plan against isValidShiftLine's
# drivable-bound check, only while NERO_SOA_FRAG holds the robot: once the bound has refused the anchor's joined plan for 0.5 s, the lowest cut of it
# that keeps every passed target's hard margin is registered (that line's level held to its last point inside the drivable area, then the plan's
# return). Unset = the base. Needs NERO_SOA_REPLAN_ANCHOR on (a no-op without it). Debug (sim): NERO_SOA_ANCHOR_BOUND=0.5,1.
export NERO_SOA_ANCHOR_BOUND=0.5
# anchorped_1127 (ANCHORPED-1127): behavior_path_planner static_obstacle_avoidance, NERO_SOA_REPLAN_ANCHOR's memory: when a pedestrian's lines
# leave the memory (not a target for absent_s, still ahead), the lines filed under other targets that reach its level at its place on the path
# (front constant distance before its near end .. rear constant distance after it) leave with them, not only the lines that touch its own.
# Unset = the base. Needs NERO_SOA_REPLAN_ANCHOR on (a no-op without it). Debug (sim, log only): NERO_SOA_ANCHOR_MEMLOG=1|2.
export NERO_SOA_ANCHOR_PED_PLACE=1
# kerbcruise_1127 (2026-11-27, KERBCRUISE-1123): switch lines added on top of the READY set (anchorped_1127's nero_switches_anchorped.sh).
# motion_velocity_planner obstacle_cruise: a vehicle that left its kerb anchor and keeps an oncoming lane (axis + 1 s motion within 30 deg of a
# non-route road lanelet running against the robot's path, >= 0.5 m/s along it) is no kerb start (23 Nov 15:40:26.02 #7, CAR 3ed4). Unset = the car.
export NERO_CRUISE_KERB_ONCOMING=30,0.5
# behavior_path_planner dynamic_obstacle_avoidance (launched by kerbcruise's autoware_launch params): the lean as a path shift (no drivable-area cut), one lean at a time (none where another module
# already shifts the path), the lean keeps 0.3 m to the own lane's other bound; logs [NERO_DOA]. Unset = the module registers nothing (inert).
export NERO_DOA_PATH_LEAN=0.3,0.05,2.0
# joinoff_1128 (behavior_path_planner start_planner + planner_manager): join the lane from a stand off its centre line with a planned
# path, not a controller swing. Each line independent; delete a line = the base for that part. No autoware_launch parameter changes.
# - start_planner from 0.5 m off the lane centre (replaces th_distance_to_middle_of_the_road 2.0); below 2.0 m it owns the start only
#   with a forward pull-out path, else it hands back to the base lane following / static avoidance for that route.
export NERO_SP_SOFT_ZONE=0.5,2.0
# - the shift pull-out's lane-departure check is skipped for a start already over the lane edge (= allow_check_shift_path_lane_departure
#   _override true, upstream #6512).
export NERO_SP_DEPARTURE_OVERRIDE=1
# - the pull-out path starts AT the robot with its own heading and joins along a smooth quintic (12..4 m per m of offset).
# - joinrest_1128 JOINSMOOTH-1128: the heading join's longest candidate 18 m per m of offset (joinoff_1128: 12): S14 heading peak 10.3 -> 7.3 deg.
export NERO_SP_HEADING_JOIN=18,4,0.18,30,2
# - a route start off every route lanelet (kerb start beyond the lane edge, a stand off the road): a planned forward join from the robot
#   (<= 6 m from the lanelet, 1.5 m/s until inside) or a clean stand with the reason, instead of the goal-around path + MRM.
export NERO_BPP_OFFROUTE_START=1
# joinrest_1128 (behavior_path_planner start_planner; needs joinoff_1128 installed first). Each line independent; delete a line = joinoff_1128
# for that part.
# - RRSHIFT-1128: a hand-back (route re-set) standing beside standing objects that the join to the lane centre would approach (a parked row
#   static avoidance had the robot go around): hold the robot's offset past them, then join; the soft zone plans the heading join only
#   (no geometric arcs, no backward start). <clear_m>,<max_hold_m>,<out_m>
export NERO_SP_HOLD_BESIDE=1.5,60,0.5
# - JOINTRIM-1128: a soft-zone start whose body crosses its lane's bound is start_planner's, with the drivable area made around the join
#   (path_optimizer kept pulling the trajectory into the lane, away from the robot).
export NERO_SP_OVERBOUND=1
# - JOINCROP-1128: the heading join starts at the robot's own point; a join that the lane crop cut back to it is valid (a kerb start
#   aimed > 15 deg at the lane had no forward join).
export NERO_SP_JOIN_FROM_ROBOT=1
# - JOINSMOOTH-1128 (REOFF): a start aimed >= 20 deg at the lane first tries one arc from the robot's pose to the centre line (no crossing),
#   instead of the quintic whose map-frame curvature peaks where the lane's own turn adds (REOFF 33 deg: planned 0.24 -> 0.17 1/m).
export NERO_SP_STEEP_ARC=1
# - JOINSMOOTH-1128 (REOFF, path_smoother): after a new route, while start_planner shifts and its join turns >= 22 deg within its first
#   3 m (the steep-start arc), the elastic band keeps the first 25 m on the join (its smoothing re-aimed the arc's start by 6 deg).
export NERO_EB_ROUTE_START_FIX=25,22
# routestart_1128 (2026-11-28), after joinrest_1128's lines. Delete a line = joinrest_1128 for that part.
# SPFIRSTCOST-1128: start_planner's heading-join search with early rejection + reuse (same choice, cheaper).
export NERO_SP_FIRST_COST=1
# EBAIM-1128: path_smoother's route-start fix (joinrest's NERO_EB_ROUTE_START_FIX) only on a turn against start_planner's shift.
export NERO_EB_ROUTE_START_AIM=1
# ixinterp_1128 (2026-11-28, QUEUE IXINTERP): behavior_velocity_planner intersection module, port of autoware_universe #10626 + #10682.
# NERO_IX_FIX_10626=1: the collision test also checks every 0.1 s footprint between the 0.5 s prediction samples of the passage
# interval, so a crosser that jumps ego's 0.82 m strip between two samples (a car above ~38 km/h) is a collision on that cycle.
# Only adds collision cycles (the car's interval and strip unchanged). Unset = the car. Rollback: delete the line.
export NERO_IX_FIX_10626=1
# --- lcturn_1129 (behavior_path_planner lane_change + mission_planner; QUEUE LCPRIO-1129 / LCLEAN-1129 / LCTURN-1129 / LCSTAND-1129 / KRLANES-1129 / PARKROW-LC) ---
# Ahmed 29 Nov: "the issue was the swerving while wanting to change lanes it loiked scare and unstable"; "it should be perfect meaning like holding
# the lean and only going when the car behind shows a yield". Planning sim on fixes-2026-11-29, e40: the lean out and back while a change waits ->
# one lean to body 0.25 m inside the line, held, the crossing after a seen yield or a clear gap; the give-up re-route that stood in the fast lane (#11)
# -> carries on in its lane; keep right between two U-turns 406 m apart (#16) -> stays in the left lane.
# Rollback: delete these lines (each unset = the car exactly as before).
export NERO_KEEP_RIGHT_GAP=500     # mission_planner: a left / U-turn landing and the next manoeuvre needing that inner lane within 500 m along one lane: keep the route's own lane
export NERO_KEEP_RIGHT_EARLY_FB=1  # mission_planner NERO_KEEP_RIGHT_EARLY: every inner lane of a change chain moved early stays in the route (the change is tried early, never forced)
export NERO_KEEP_RIGHT_EARLY_WP=1  # mission_planner NERO_KEEP_RIGHT_EARLY: no right change moved back before the lane-change give-up's waypoint lane
# --- lclate_1130 (mission_planner + behavior_path_planner lane_change; QUEUE KRUTURN-1129 / LCLATE-1129 / LCSOAQ-1130 / LCWAITUT-1122; on top of lcturn_1129) ---
# Ahmed 29 Nov drive C: #3-#5 19:29 (keep right put the robot in the right lane before U-turn 1114913: two changes in 52 m, three stands,
# takeover) and #8 "too late" 19:38 (the change toward the last U-turn asked only 130 m before the lane end in a busy lane). Planning sim on
# the car + lcturn_1129, e40: keep right no longer lands the robot outside the lane the U-turn needs (one change, no stand).
# Rollback: delete the export line (unset = the car + lcturn_1129 exactly as before).
export NERO_KEEP_RIGHT_LANDING=1      # mission_planner keep right: no outer parallel junction piece when a lane the route needs further in (U-turn / left turn) comes within its commit zone after the landing
# --- lclate2_1130 (mission_planner + behavior_path_planner lane_change; QUEUE LCLATE-1129 / LCUTURNL-1130; on top of lclate_1130) ---
# Ahmed 30 Nov ~12:1x "it should do the uturn form the left lane not use the middle lanelt to do that": map e40 lets U-turn 2123447 (the
# last one home) be entered from the middle lane's piece 2124014; the route took it (one change fewer). Planning sim (DELIVERY.md
# /work/ahmed/lclate-2): the route now enters it from the left lane's 2124012 (two left changes); the only U-turn on e40 / e23 it changes;
# S5 at 4 hogs 9.1 Hz, 0 MRM. Rollback: delete the export line (unset = lclate_1130 exactly: the U-turn from the middle lane).
export NERO_MISSION_UTURN_INNER=1      # mission_planner: a U-turn the map lets be entered from several lanes is taken from the leftmost lane
# --- lcuturnl_1130 (behavior_path_planner lane_change + planner_manager + static avoidance; QUEUE LCUTURNL-1130 / LCABORTSOA-1130 /
# LCLATE-1129; on top of lclate2_1130) ---
# 29 Nov #8 "too late" / "it wanted to start switching lanes to the uturn", the last U-turn home (2123447), now from the LEFT lane (Ahmed
# 30 Nov; he deletes lanelet 2124014 on the car's map himself): the second change (middle -> left) has to join the U-turn queue. Planning
# sim (/work/ahmed/lcuturnl/DELIVERY.md; e40 without 2124014, and e40 + NERO_MISSION_UTURN_INNER): beside a crawling U-turn stream whose
# drivers stop for the waiting robot (scene qw) the READY base stands at the lane end for good; with these lines it joins in front of the
# driver who stopped. Rollback: delete the export line.
export NERO_BPP_ABORT_KEEP_SOA=15 # planner_manager + lane_change + static avoidance (Fable): an aborting / failing lane change does not take static avoidance's shift with it (LCABORTSOA-1130)
# --- ixbehind_1130 (behavior_velocity_planner intersection module; QUEUE IXBEHIND-1129 / IXOPPLEFT-1129; on top of lcuturnl_1130, or
# alone on the car: the module is the car's d041424d2 in both) ---
# 29 Nov 17:34:34 #5 (drive B's only field hard brake, -3.76 m/s2): at the side road's right-turn merge into the robot's exit (2118563 ->
# 2118558) the module started a CollisionStop with the robot 1.25 m before its line at 12.4 km/h (it could no longer stop before the
# lane), for a merging car 15 m behind it; the stop moved to the robot's own position and it braked hard inside the junction.
# 29 Nov 19:25:49 #1 "stop": at an unsigned 4-way the robot's right turn stopped for an ONCOMING car's predicted left turn into its exit
# (51 m away; it turned right) and the hold let a second car arrive: 9 s stand, takeover. Planning sim (/work/ahmed/ixbehind/DELIVERY.md):
# scenes ix5 / ix1 from the captures reproduce both on the car; with these lines ix5 passes without a stand or hard row, ix1 without a
# stop; every real crosser / merger still stops the robot (must-keeps). Rollback: delete the export lines (unset = the car exactly).
export NERO_IX_PRIORITY_UNSIGNED=1   # intersection module, priority rule: at a junction without any stop line / stop sign (e40 has none) the oncoming LEFT turn into the robot's right-turn exit yields to the robot (the signed case's class); the car is judged from its own positions every cycle (no left turn anticipated; checked as upstream once it turns, pulls away toward the junction, creeps or drives wrong-way). Needs NERO_IX_PRIORITY_FROM_SIGNS=1 and NERO_IX_PRIORITY_EVIDENCE right_turn=1 (both on the car)
export NERO_IX_MERGE_ORDER=1.0,2.0,6.0   # intersection module, collision check (straight lanelets): a car whose path joins the robot's lane BEHIND the robot (the robot's rear passes every place of its path at least 1.0 s + the closing speed / (2 x 2.0 m/s2) before it, at most 6.0 s) is no conflict; a merger that would reach the join with / before the robot keeps its stop
export NERO_IX_NO_REONSET=2.0,0.5   # intersection module (port of upstream #11247 / #11445 "give up stop to avoid overrun"): a collision stop is not STARTED while the robot moves >= 2.0 m/s and can no longer stop (the pass-judge braking distance, + 0.5 m) before the lane / place of every unsafe car's collision; re-judged every cycle, nothing latched; stops already under way, slower robots, sight blobs, no-exit / wrong-way cars, traffic lights: the car as before
# NOT on (built in this code, DELIVERY.md): a 3rd field <pad> of NERO_IX_NO_REONSET (e.g. 2.0,0.5,0.5) moves a kept collision stop
# that cannot be made smoothly at the line to the robot's smooth stopping point when that is still >= pad short of the conflict
# (ix1 left_fast: no hard row, same stand place) - it softens / moves a stop for a REAL crosser, so it stays off by the rule
# "never a softer brake".

# --- xhead_1129 (motion_velocity_planner mv_run_out = upstream's motion_velocity run_out (44d8ba9d8) for VEHICLES crossing / pulling out toward the path; XHEAD-1128) ---
# Planning sim iz_e23nsl, XRUN junction (23 Nov #10) family: collision course CONTACT + AEB -> comfort slow-down + stop, gap 2.7 m, no AEB; PET ~1 s hard stop
# -> slow-down, no stop. Persons / bicycles stay with behavior_velocity run_out. Rollback: delete the 5 lines (unset = not launched = as before).
export NERO_MV_RUN_OUT=true                 # tier4_planning_launch: launch motion_velocity_planner's mv_run_out module (param file mv_run_out.param.yaml)
export NERO_MVRO_MOTION_CHECK=0.3,0.5       # mv_run_out: a vehicle is a target only once its own position moved >= 0.5 x its reported speed over 0.3 s (ghost guard); also the window of the braking measure
export NERO_MVRO_STOP_MARGIN=0.5            # mv_run_out: a stop starts only when robot and vehicle would be within 0.5 s of each other; wider conflicts (< 2.0 s) only slow down
export NERO_MVRO_SLOW_NOW=1.5               # mv_run_out: the slow-down eases off now at slowdown.deceleration_limit (1.0 m/s2) while the conflict lasts, never below 1.5 m/s
export NERO_MVRO_BRAKE_STOP=1.0,1.0         # mv_run_out: a vehicle braking >= 1.0 m/s2 that stops (+1 m) before the robot's path is no conflict (a car braking to its mouth)
# --- mvslow_1201 (motion_velocity_planner mv_run_out, on top of xhead_1129; QUEUE MVROSELF-1130) ---
# 29 Nov drive C #1 19:26 "stop": with ixbehind_1130 + xhead_1129 together the robot stood 12 s at the unsigned 4-way junction for crosser 6310:
# mv_run_out slowed the robot for a car it was passing 1.9 s AHEAD of (collision.time_margin 2.0), the slow-down moved the robot's interval into
# the car's and became a stop. Planning sim (ix1, car + ixbehind_1130 + xhead_1129 / READY base + xhead_1129): no stand, 6310 >= 14.8 m,
# arrival as ixbehind alone; xhead's safety table unchanged (the rule acted in 0 of its cycles). Rollback: delete the line (unset = xhead_1129).
export NERO_MVRO_PASS_AHEAD=0.5             # mv_run_out: no slow-down for a vehicle whose path the robot leaves >= 0.5 s before it enters (passing ahead; stops unchanged)
# --- soarow_1201 (behavior_velocity_planner intersection module; QUEUE UTVALID-1130) ---
# planning_validator EMERGENCY_STOP MRM inside U-turn 2123447 (sim 1201-051835 129.4 s; s5_long_lu flags 1130-183208 / 232501): the intersection
# module inserted a stop / judge-line pose at the wrong index (findFirstNearestIndexWithSoftConstraints stops early on the bend), the path made a
# ~5 m detour, interpolatePath's spline looped and the trajectory folded. Only a misplaced insertion (> 0.5 m from its segment) is moved; every
# ordinary one is unchanged. Rollback: delete the line (unset = as shipped).
export NERO_IX_INSERT_PLACE=1               # intersection: a misplaced stop / judge-line insertion goes onto its own nearest same-direction segment
# --- mvropp_1201 (motion_velocity_planner mv_run_out + behavior_velocity_planner intersection; QUEUE MVROOPP-1201, IXPOLYIDX-1130) ---
# 29 Nov drive C #1 19:26 "stop" (unsigned 4-way of e40, the robot turns right): mv_run_out stopped or slowed the robot for the ONCOMING car
# 5d0c, ~50 m out and braking in its own lane, because one of its predicted paths turned LEFT into the robot's exit; the slowed robot then met
# crosser 6310 for real: 12-13 s stands (planning sim on the READY base: 6 of 10 draws). Ahmed's PREDLEFT-READY (c): "if he didnt turn then
# dont stop also be dynamic if he starts going in our lane then start braking". The intersection module already judges that car so
# (NERO_IX_PRIORITY_UNSIGNED); this ports the same rule and evidence into mv_run_out. Needs NERO_IX_PRIORITY_UNSIGNED=1 + the car's
# NERO_IX_PRIORITY_EVIDENCE / SWING / TURN / TURN_EARLY / CAN_STOP lines (it reads their thresholds; without them it stays off and says so).
# Rollback: delete the line (unset = as shipped).
export NERO_MVRO_PRIORITY_UNSIGNED=1        # mv_run_out: at an unsigned junction, an oncoming car's predicted LEFT turn into the robot's right-turn exit is no collision until the car shows its turn (its own positions / heading, at its turn's start too fast to stop, pulling away, inside its turn); from that cycle it is a normal collision with today's stop timing (the stop's on-time buffer is already full)
# NOT on (built in this code, DELIVERY.md section 3): NERO_IX_POLY_IDX=1 (intersection: the ego-lane polygon starts at the robot's
# footprint = upstream c13dd3a31 #10843; on the car's own build it alone removes 29 Nov #5's stop at the line). Deferred: on ixinterp's
# ix_fxn c60_t7_p0 a stop without planning factor (motion_velocity_planner output, at the lane_change module's start) lasted 4-6 messages
# (2-3 hard rows) in 3 of 3 runs with it ON vs 1-2 messages (0-1 hard row) in 4 of 4 with it OFF: not explained yet (QUEUE IXPOLYIDX-1130).
export NERO_CAMERA0_RECT_GPU=1   # cam0gpu_1130: camera0_rect converts + rectifies the front_wide UYVY frame on the GPU (one fused kernel), byte for byte the CPU output; 3.5 -> 0.1 % of total CPU; unset = CPU path (CPU job 2026-11-30)
# NOT on: NERO_BPP_REF_PREV_DRIVEN=1 (behavior_path_planner_common / planner_manager: the reference path behind ego keeps the predecessor ego drove
# at a junction exit; removes the factor-less brake jab of MVPNOFACTOR-1201 on ix_fxn but moves the junction arrival onto a fast crosser
# -> the junction batch decides).
# --- ixfinish_1201 (behavior_velocity_planner intersection + behavior_path_planner; QUEUE IXPOLYIDX-1130, BSPASS-1130) ---
# 29 Nov drive B #5 17:34:48 (the field's only hard brake of drive B, -3.76): the intersection module stopped the robot at the line for a
# car joining BEHIND it, because its ego-lane polygon started up to 8 m behind the robot (the index was taken on the wrong path; upstream
# fixed it in c13dd3a31 #10843). NERO_IX_MERGE_ORDER (ixbehind_1130) was the workaround; this is the cause's fix (built in mvropp_1201).
# Proven on the READY base (ixfinish DELIVERY.md section 2): every junction must-keep decides as without it (ix5 / ix1 / ix2 / nice3 /
# stops2 / xhead / ixinterp, repeats); ixinterp's ix_fxn brake jab is NOT longer with it (2-6 messages either way: that jab is
# MVPNOFACTOR-1201's velocity-smoother mechanism). NERO_IX_MERGE_ORDER stays: it still acts with this on (ix5's joiner a4d2).
# Rollback: delete the line (unset = as shipped).
export NERO_IX_POLY_IDX=1                   # intersection: the ego-lane polygon starts at the robot's footprint (its rear), not up to 8 m behind it (= upstream c13dd3a31 #10843)
# kr_trip (the 29 Nov 15:06 trip): a 0.1 s EMERGENCY_STOP right where a left lane change into a turn lane ends (2 of 10 sim runs, a
# one-cycle knife edge; QUEUE BSPASS-1130): in the cycle the lane change succeeded, static avoidance was promoted and re-run on the OLD
# lane's reference path (upstream planner_manager), the path sat 3.4 m off for one cycle -> lane_departure_checker -> EMERGENCY_STOP, and
# obstacle_stop held a stop for a car in the old lane. With the line no module is promoted in that cycle (next cycle instead); proven on
# the knife edge (lone kr_trip draw 1201-202353: path stays <= 0.14 m, no MRM), every behavior_path_planner must-keep unchanged.
# Rollback: delete the line (unset = upstream).
export NERO_BPP_ROOT_RESET_HOLD=1           # behavior_path_planner: no candidate module is promoted in the cycle a succeeded lane change resets the root lanelet
# (2) The held lean dropped for 1-2 cycles when the waiting change was re-created (static avoidance's 0.10 m re-plan displaced the waiting
# change for one cycle, then the re-created change's first cycle returned the previous path): the path 0.8 m from the leaning robot ->
# a factor-less -2.8.
# NERO_BPP_LEAN_CHAIN: in the displacing cycle the waiting change runs on static avoidance's output (its stops and speeds kept).
# Rollback: delete NERO_BPP_LEAN_CHAIN.
export NERO_BPP_LEAN_CHAIN=1                # behavior_path_planner: a waiting lane change displaced by static avoidance's waiting request runs on its output
# --- lidar range (2026-12-02, mac/app-74; Ahmed: "see the drivers ... for the airys and the fairys and consider the right thing to do
# for lidar ranges fix them then apply") ---
# The top lidar's driver (drivers fairy_nebula_driver) was copied from the side lidars' and cut every return at the side lidar's
# 60 m (RoboSense rs_driver: Airy 60 m, Fairy 150 m). Crossers at junctions were first tracked at ~50 m, never beyond 60 m
# (seerange 2026-12-01). Raw capture on the car 12-02: the top lidar returns out to 148 m (526 returns/sweep beyond 60 m, 0.9 %);
# the side lidars never beyond 52 m (their 60 m is right). 80 m = CenterPoint's reach (+-76.8 m) + margin; the validator now checks
# boxes out to 80 m (was 70). Rollback: delete the line (unset = 60 m as before).
# 2026-12-10 (Ahmed: "release the range limitations on the fairy and airys"): 80 -> 150 m, the Fairy's own limit (RoboSense
# rs_driver) and the most the driver accepts. Returns past 80 m reach only the far ground / obstacle segmentation (its crop is
# x -100..150, |y| <= 70); CenterPoint stays at +-76.8 m and the validator at 80 m. Rollback: set 80.0 again.
export NERO_FAIRY_MAX_RANGE=150.0           # top lidar driver: keep returns out to 150 m (the Fairy's own limit); 60..150 accepted
# --- side-lidar range (2026-12-09, mac/app-e3; Ahmed: "why are we cutting the lidar views also when the vehicle leans it should
# have a clear view of the lane" + "we will use it without this cropping") ---
# Since 2026-04-15 (2448867, "false detection issue") each side Airy kept only x -3.5..5.5 m, 0.55..5.5 m out, so behind the robot
# only the top lidar (centre) saw, and the chase car 7-9 m straight behind hid the next lane beyond ~20-35 m (keepright-2/seerange).
# off = body self-crop only (as before 04-15). Watch the first start for false objects beside / behind and CPU. Rollback: delete
# the line (unset = the 04-15 keep box).
export NERO_AIRY_RANGE_CROP=off            # side Airys: whole range (body self-crop only); unset/on = the 04-15 box -3.5..5.5 m
export NERO_AIRY_AZ_TRIM=1                 # airytrim_1210 (LIDARRANGE): side Airys: one azimuth trim per channel (sensor kit config/airy_az_trim.yaml, fitted against the top lidar's ground; the road the Airy sees 30 m ahead / behind was up to 33 cm off); needs airy_nebula_driver horiz_trim_centideg; unset = no trim
export NERO_AIRY_HANDLE_MASK=1                     # izpark-16 2026-12-20 (needs universe izpark-16 + this launch; Ahmed 12-17: "build the filter and make sure its only the handle and doesnt remove other things"): right Airy only: the near weak return filter drops the right door handle's lone dots (beam through the handle, < 2.2 m behind, intensity <= 20, <= 8 on those beams in the frame, nothing else within 0.3 m); the parking planner took each for an obstacle (no self-park 12-14 18:55, 12-16 12:38 / 21:14). Real objects keep every return (node test: person, child, leg, stick, post, rod, cat, box, bin, wall). Re-check when the handle, the door or the right Airy moves. Sensing only. Rollback: comment out
export NERO_AIRY_HANDLE_PARK_ONLY=1                 # izpark-17 2026-12-21 (needs universe izpark-17 + this launch + NERO_AIRY_HANDLE_MASK + NERO_PARK_HAZARD; Ahmed 12-20: "can the filter be applied only during parking and it lifts off when not in parking because im concerned it will effect lane changing"): the handle filter acts only while the robot parks into a registered spot: Parking scenario with the parking hazard lights on and the goal within 20 m, or the last metre into the stop past the spot (LaneDriving <= 1.0 m/s, parking hazard on). Everywhere else (lane driving, lane changes, pull-out, turns, stops, parked) the right Airy cloud passes exactly as without the filter; a missing / stale (> 1 s) scenario, hazard, odometry or route = off. Log: [NERO_AIRY_HANDLE_PARK_ONLY] handle stage on: / off:. Sensing only. Rollback: comment out (= the filter on every frame, izpark-16)
# --- lcnosafe_1203 (behavior_path_planner lane_change + behavior_velocity speed_bump; QUEUE LCNOSAFE-1203, BUMPFACTOR-1203; on top of
# lczone_1202) ---
# speed_bump published no planning factor (0 of 20,389 messages on 29 Nov drive B; reason None on the dashboard at every bump, Ahmed's #4
# "why"; upstream main has none either). NERO_SPEED_BUMP_FACTOR: a SLOW_DOWN factor (the bump's lanelet id, its slow_down_speed) while
# the bump limits the robot; the path and its speeds are untouched. The dashboard shows it once the bridge relays
# /planning/planning_factors/speed_bump (Mac). Rollback: delete the line.
export NERO_SPEED_BUMP_FACTOR=1                      # behavior_velocity speed_bump: SLOW_DOWN planning factor while a bump slows the robot
# --- soacrawl_1203 (behavior_path_planner static_obstacle_avoidance + lane_change; QUEUE PARKCRAWL-1129, OUTLINESTUCK-1202,
# GIVEUPREFUSED-1203; on top of lcnosafe_1203) ---
# 29 Nov C#6 19:31:39 "bad": 12 s at obstacle_slow_down's 1.0 m/s floor past parked car 4e52 in a two-way street with the opposite lane
# free. Static avoidance getAvoidMargin: NERO_SOA_INLANE_SOFT capped 4e52's margin at the in-lane margin and NERO_SOA_INLANE_HOLD kept it at
# the hard margin 0.71 m (robot centre to box = a 0.30 m body gap, < obstacle_slow_down's car-static min_lat_margin 0.4) for the whole
# pass (sim 1203-162739 / 163311 = the field cycle by cycle; hold off: 0.55 m, no floor). NERO_SOA_INLANE_OUT: an in-lane / held cap
# that leaves the body < 0.5 m (obstacle_slow_down's full-speed gap) to the box gives way to the stock margin while the side the
# shift goes to has been clear 1 s (no person within the deeper body side + 1.5 m from 3 m behind to the far end + 8 m; no oncoming /
# crossing car within + 2.5 m up to the far end + 30 m + 6 s x v; no car in another track within + 3.0 m from 60 m / 8 s x closing
# behind to the far end + 10 m = NERO_SOA_SIDE's reach); a busy side brings the cap back at once (in lane, slowed by the table, as
# today), final once the robot had moved out (no left-right-left).
# S5's parked car 5823 (the last U-turn approach home): its box leaves the hard margin 0.06 m inside the lane but fails the in-lane
# test's 0.1 m, so a draw whose first cycle missed the verdict got the stock 1.50 m line into the next lane with cars beside ->
# NERO_SOA_SIDE stopped the robot 2 m before 5823 for good (the sim's stands, OUTLINESTUCK-1202). NERO_SOA_INLANE_HARD: such a box is
# capped at the hard margin (body inside the lane) with no earlier verdict; NERO_SOA_INLANE_OUT lifts it only when the side is clear.
# Vehicles only (CAR / TRUCK / BUS / TRAILER): an UNKNOWN hull that grows (a wall piece) keeps today's handling (sim 1203-191418).
# Such a plan keeps the body only 0.0-0.1 m inside the line, and NERO_SOA_SIDE's pause passes only at holds 0.5 / 0.1 m off it: with
# the switch the pause also tries a hold at the hard need (never past the line) before it stops (sim 1203-172927 stood for good).
# The hard margin is never cut; no stop, brake or side check is weakened. Rollback: delete the two lines (unset = lcnosafe_1203).
export NERO_SOA_INLANE_OUT=0.5                       # static_obstacle_avoidance getAvoidMargin: the in-lane cap gives way to the stock margin when it leaves < 0.5 m and the side is clear
export NERO_SOA_INLANE_HARD=0.0                      # static_obstacle_avoidance getAvoidMargin: a vehicle box whose hard margin keeps the body inside the lane is capped at the hard margin
# --- junction 2026-12-08 (behavior_velocity_planner blind_spot + intersection; QUEUE BSFOLLOW + MERGEBEHIND-1201 + BSLEAD-1129; on top of
# abortsoa_1208; univ junction/fix = abortsoa/v12e + a93a056448 + 4a8f891ed0 + 516a407d14, car: univ_car junction/car) ---
# NERO_BS_OWN_PATH=<follow_overlap_m>,<lead_margin_m>,<lead_heading_deg>,<follow_deadband_m>,<follow_max_decel_mps2>: a vehicle on
#   the robot's own path is not a blind-spot target: a follower (behind the robot's rear, its box reaching > 0.0 m into the robot's
#   band, kept while < 0.15 m out of it, and NOT closing in: the braking it needs to stay behind the robot <= 1.0 m/s2) or a leader
#   (its rear > 0.0 m ahead of the robot's front, travelling along ego's turn path within 30 deg). A vehicle ahead that crosses
#   ego's turn path, and a car coming up fast in the band, stay targets.
# NERO_IX_JOIN_BEHIND=1: with NERO_IX_MERGE_ORDER, a car whose path joins ego's lane behind the robot's rear (judged by time at the
#   joining place) is a follower, not a merge: no re-stop of a robot crawling off its stop line.
# Rollback: delete these two lines = the car before.
export NERO_BS_OWN_PATH=0.0,0.0,30,0.15,1.0                # blind_spot: a follower / leader on the robot's own path is not a target
export NERO_IX_JOIN_BEHIND=1                                # intersection: a car joining ego's lane behind the robot is a follower, not a merge
# --- mainlc 2026-12-09 (Ahmed 12-09 "install the updates to jetson"; NeroStation /work/ahmed/mainlc DELIVERY.md sections 1, 3, 4, 5;
# universe v0.44.2: m1_1208, lcabort_1208, qpace_1209, lcabort_d65 on top of fixes-2026-12-08) ---
# m1_1208 (RLEAN-F2): a static-avoidance target on the side of the route's next lane change, near the lane end, is handed to the
#   lane change instead of shifted around (no lean away from the change). Rollback: delete the line.
export NERO_SOA_ROUTE_LC_SIDE=1                            # static_obstacle_avoidance: no shift away from the route's next change
# --- hopass_1209 (HOPASS-1209; Ahmed 12-10 "upload the ready packages"; NeroStation /work/ahmed/hopass DELIVERY.md;
# universe v0.44.2: static avoidance + mission_planner + behavior_path_planner) ---
# Autonomous pressed after a person drove part-way round a parked car, or a little into the opposite lane, carries on from where
#   the car is: static avoidance seeds its shift from the car's real offset; a vehicle turned off the lane that has stood 3 s goes
#   to the stopped-vehicle rules; a route may start from a lane beside a dead-end strip; the modules run on a lane the car is just
#   outside of (<= 1.5 m, 45 deg). Relies on NERO_BPP_OFFROUTE_START, NERO_SP_HEADING_JOIN, NERO_SP_JOIN_FROM_ROBOT (above).
#   DEADEND_START relies on OFFROUTE_NEAR: set or unset those two together. Rollback: delete these four lines (unset = as before).
export NERO_SOA_EGO_ANCHOR=0.3,5.0                         # static_obstacle_avoidance: a person's pass carries on from the car's offset
export NERO_SOA_STOPPED_DEVIATING=3.0                      # static_obstacle_avoidance: a turned vehicle standing 3 s may be avoided
export NERO_MISSION_DEADEND_START=3.0                      # mission_planner: route from a lane beside a dead-end start (within 3 m)
export NERO_BPP_OFFROUTE_NEAR=1.5,45                       # behavior_path_planner: run the modules just outside the route lanelet
# --- diffusion planner LISTEN (Ahmed 12-12 "install what needed on the jetson"; nerostation/diffusion-planner + dgx/dp-train) ---
# Starts the diffusion planner (universe planning/autoware_diffusion_planner, the 0.44.2 backport of upstream e67f89328) as its
#   own process beside the stack (launch/components/tier4_planning_component.launch.xml). It only listens: it publishes under
#   /diffusion_planner/* and nothing in planning or control reads it, so the car drives exactly as before. Model c17_v51ns, fp16 +
#   CUDA graph, 10 steps (config/planning/scenario_planning/lane_driving/diffusion_planner/diffusion_planner.param.yaml; files in
#   ~/autoware_data/ml_models/diffusion_planner/c17_v51ns, engines built there once). Not safe to drive: it pulls out round a
#   braking lead into a live lane in the sim. Orin cost beside perception: cycle p95 ~80-96 ms, 0.2-0.3 of a core, ~2.3 GB,
#   +6 W, CenterPoint p50 +13-15 ms (45 -> 58-60 ms under CPU load). Only `listen` is wired; drive is not.
# Rollback: comment the line out (unset = no node, the graph as before), restart Autoware.
# dpoff (Ahmed 12-20 "for now lets remove the diffusion planner"): off. It only listened, so the driving does not change; the bench
#   gave -0.8 to -1.6 % of total CPU and CenterPoint p95 -12 ms. Its plans can be regenerated offline from the recorded trips.
#   Rollback: uncomment the next line, restart Autoware.
# export NERO_DIFFUSION_PLANNER=listen                     # diffusion planner: listen only, own topics /diffusion_planner/*
# --- the nine READY packages of 12-13 (Ahmed 12-13 "yes install all nine once the set run passes"; set run on NeroStation by
# nerostation/lcperfect-1). Lane change: /work/ahmed/mainlc/DELIVERY.md sections 6, 8, 10-13 + ixyield lc_window_tail_1213;
# prediction + intersection: /work/ahmed/vehicle-enhancement/ixyield/package (SET.md). Each switch unset = the car as before.
export NERO_MBP_TURN_COMMIT=4.0,5,0.1,3,10,2,0,0.5         # map_based_prediction (mbp_turn_commit_1213): a slow car steering into a turn keeps only turn paths
export NERO_IX_SLIVER=0.5,0.3,1                            # intersection (ix_sliver_1213): no hold for cars in a lane that conflicts only by a map sliver
# --- rcroute_1213 (lcperfect RC-ROUTE, 12-09: 24 lane-change give-ups, 16 re-route loops). Universe v0.44.2: 5 commits
# "Package rcroute_1213 (n/5)" (mission_planner + lane_change). /work/ahmed/lcperfect/package/rcroute_1213 (DEPLOY_CHECKLIST.md,
# evidence.md); set run /work/ahmed/repair/READY_TO_INSTALL.md. Each switch unset = the car as before.
export NERO_MISSION_LC_ROOM=300,100                        # mission_planner (rcroute_1213 A): price a lane change by its room (10 + 300 x 2^(-room/100) m)
# --- izpark_1213b (IZPARK, Ahmed 12-13: park in the Izdihar home spot like a human; from the north swing into the opposite lane
# past the spot and back in; hazards while parking). Universe v0.44.2: 12 commits "Package izpark_1213b (n/12)" on uqpass_1214's
# (scenario_selector, freespace_planner, behavior_path_planner, mission_planner). /work/ahmed/izpark/DELIVERY.md "1213b"; set run
# /work/ahmed/repair/READY_TO_INSTALL.md. Needs the spot map (tools/parking/add_parking_spot.py) and, for the front indicators,
# the drivers + bridge of the same package. Each switch unset = the car as before.
export NERO_MISSION_PARK_APPROACH=8                        # mission_planner: a spot goal is reached from the lane with the SHORTER route (from the north: the far lane, no loop)
export NERO_BPP_PARK_PAST=2.7,2.0,0.8,1.0                  # behavior_path_planner: lane driving to a spot ends PAST it, where one reverse fits; izpark_1214 (car 12-14 13:54 / 14:08 / 14:46 "not parking!"): 4th value (lead) 0 -> 1.0 = the pre-park stop 1.0 m further past the spot: pid_longitudinal_controller stops ~0.45 m short (+0.3 m EKF pose slide while braked) and with lead 0 the one reverse had 0.33 m spare (refused: needs R 1.95-2.27 m < 2.40); also moves the north swing's end 1.0 m. Was 2.7,2.0,0.8,0
export NERO_FREESPACE_ONE_MOVE=2.4,4.0,1.5,3.6,0,1,0.25    # freespace_planner: parking / pull-out = ONE move (straight + arc + straight, 3.6 km/h) before A*
export NERO_FREESPACE_ONE_MOVE_CREEP=1.0,2.0,2.5             # freespace_planner: a move out of a spot creeps 2.5 m at 1 km/h only with something within 2 m beside it
export NERO_PARK_SPOT_OFFLANE=1                            # scenario_selector / mission_planner / bpp: a point inside a registered spot is off the lanes (e72's lane 2185223 covers the spot)
export NERO_MISSION_SPOT_EXIT=20                           # mission_planner: izpark-4 2026-12-13, a robot in a registered spot leaves onto the lane its forward axis crosses (per traffic side the nearest), the shorter route wins: ONE route from the spot to the destination
export NERO_MISSION_SPOT_EXIT_TIME=5,1.0,8,3,4,5.56,1.0,1.0,1.25   # mission_planner: izpark-18 2026-12-21 (needs universe izpark-18; Ahmed 12-21: "make sure autoware chooses the shortest one meaning the direction that yields the shortest trip with minimal time between pullout and the goal"): from a registered spot the whole route out of each side (right / left) is planned and its time from leaving the spot to arriving is estimated on it (pull-out at 1 m/s, lanelet speed limits capped at 5.56 m/s, curves at 1.0 m/s^2, speed bumps, 4 s per lane change, 3 s wait to cross the near lane, x1.25 = the car's own trips); the faster way out wins, within 5 s the shorter route as before. Log: [NERO_MISSION_SPOT_EXIT_TIME] way out to the right / left ... s, pick ... Rollback: comment out (= the shorter route, izpark-4)
export NERO_FREESPACE_EXIT=8,3.9,0.2,20                    # freespace_planner: izpark-4 2026-12-13, on a route out of a spot the parking move ends on the route's first lane (8 m along it from the spot's axis, swung out to 3.9 m on a wide lane); lane driving does the rest
export NERO_BPP_EXIT_RUN=1.2                               # behavior_path_planner: izpark-4 2026-12-13, also runs in Parking on a route out of a registered spot once > 1.2 m from its start (start_planner: 1.0): the velocity planners build their maps during the move and the take-over has its plan (else 11-14 s standing, MRM)
export NERO_BPP_EXIT_LANE=1                                # behavior_path_planner: izpark-18 2026-12-21 (needs universe izpark-18 + NERO_PARK_SPOT_OFFLANE), on a route out of a registered spot whose first lane does not cover the spot (the LEFT pull-out at Izdihar home), lane driving's current lane is the route's first lane until the robot is on it and heading along it; upstream took the route lane closest to the robot = 2185223 under the spot when the route comes back past it (sim g30 out the left: lane plan 5.5 m off, MRM at the take-over). Log: [NERO_BPP_EXIT_LANE]. Rollback: comment out (= upstream)
export NERO_SCSEL_EXIT_ROLL=4.5,15,1.5,0.3                 # scenario_selector: izpark-4 2026-12-13, Parking -> LaneDriving WHILE ROLLING on a route lane (<= 1.5 m off centre, <= 15 deg) within 4.5 m of the parking move's end, the lane plan moving on
export NERO_SCSEL_PARK_ROLL=0.25,0.45                      # scenario_selector: izpark-4 2026-12-13, LaneDriving -> Parking during the last 0.25 m to the stop past the spot (<= 0.45 m/s): no 1.0 s standstill wait at the gear change
export NERO_FREESPACE_ROLL_IN=0.45,0.3                     # freespace_planner: izpark-4 2026-12-13, that first parking plan is made while rolling (from where the robot stops) and goes out at 0 m/s until it stands: the wheels turn on the roll, the gear never flips on the move
export NERO_PARK_SWING=3.0,1.0,12,5.4,0                   # behavior_path_planner + freespace_planner: izpark-6/7 2026-12-13 (Ahmed: "coming from north to south it should go into the opposite a little past the parking spot then back up into it"): a spot across the opposite lane: lane driving stops BEFORE it in its own lane, the parking planner swings forward (R 3 m, 5.4 km/h) into that lane past the spot, then ONE reverse in; it starts the swing only when no road user crosses the swing or the reverse within 12 s; izpark_1214: 5th field 0 = the swing's stop past the spot keeps lead 0 (needs universe izpark_1214 2/2; NERO_BPP_PARK_PAST's lead 1.0 is for the stop from the south only)
export NERO_PARK_PASS=0.5,4,3.6                           # freespace_planner: izpark-15 2026-12-17 (needs universe izpark-15; Ahmed, capture 17:09:00: "it shouldnt even pull it should just go forward then reverse into the spot without going left"): the robot stands in the spot's own lane short of the stop past it when parking starts (set down by Remote / sent home from beside the spot): forward along its lane + the one reverse, as one plan, at most 0.5 m further into the street than its own place or that stop (before: A* swung 1.8 m left and stood with its nose in the traffic); something on that way = wait 4 s before A*. Rollback: comment the line out
export NERO_PARK_SHORT_REVERSE=0.2                          # freespace_planner: izpark-15 2026-12-17 (Ahmed "it should just reverse!!!"): something in the spot = still ONE reverse, with a final straight as short as 0.2 m, instead of A*'s three moves. Rollback: comment out
export NERO_MPC_PARK_STEADY=0.1                             # mpc_lateral_controller: izpark-15 2026-12-17: in Parking the robot starts with the MPC's steering steady within 0.1 rad over 1 s (was 0.01: held in the middle of the reverse arc it did not start again). Lane driving unchanged. Rollback: comment out
export NERO_PARK_HAZARD=30,0.5                            # behavior_path_planner + freespace_planner: izpark-6/7 2026-12-13 (Ahmed: "i want the flashing indicators both of them at al times while parking"): hazard lights from max(30 m, v^2/(2 x 0.5 m/s2)) before lane driving's stop for a registered spot, through every parking move until parked, then off; not on the pull-out (needs the drivers' io_cmd turn 3 for the front indicators)
export NERO_FREESPACE_PREDICTED_HOLD_RELEASE_S=1.0         # freespace_planner: izpark-8 2026-12-13: a parking hold for a moving road user ends only after 1.0 s in a row with none holding the robot (sim: holding/clear flickered as a car came up the far lane, the robot crept into its way in 0.3-0.5 m pulses)
export NERO_FREESPACE_SEARCH_HOLD=0.2                      # freespace_planner: izpark_1214 2026-12-14 (needs universe izpark_1214 1/1): a parking search running > 0.2 s (A* up to time_limit 500 ms, the straight-in tries 0.4 s) no longer silences the trajectory: the stop trajectory goes out every 0.1 s until it returns (car 12-14 13:54:59 / 14:46:01.7 / 14:46:08.0: MRM emergency stop from the trajectory rate monitor while standing)
export NERO_FREESPACE_KEEP_PLAN=1.0                       # freespace_planner: izpark-13/14 2026-12-17 (needs universe izpark_1217; Ahmed 12-16 "keep the plan, keep checking"): something on the parking path stops the robot at once, the plan is KEPT and checked every cycle (a 1-frame puff no longer throws the swing away); still blocked 1.0 s standing = a search for another way from where it stands, the plan kept until one is found. Rollback: comment the line out (= upstream: plan dropped at the first blocked cycle)
# OFF (izpark-10 2026-12-14: at the Izdihar spot the run-on behind the plan's end is never free - the spot's back edge - so it never acted in 13 sim runs; a stop 0.30-0.375 m short is then taken as parked, DELIVERY 1213b open item 3)
# export NERO_FREESPACE_FINISH_SHORT=0.15                  # freespace_planner: izpark-8 2026-12-13: a hold stopped the robot in its last straight reverse with < 0.6 m left (too short for the controller to start) and > 0.15 m short of the spot: that straight runs on behind its end (swept area free) so it finishes in the spot, once (sim: accepted 0.33 m short)
export NERO_SCSEL_EXIT_WAIT=20                             # scenario_selector: izpark-9 2026-12-13: out of the spot, when lane driving's first plan is not there by the end of the parking move (the core velocity planners' late first build, PLANWARM-1213), the robot stays on the parking stop until it is (at most 20 s; only with NERO_BPP_EXIT_RUN) instead of switching with no trajectory -> MRM emergency stop (izpark-8 e80 trip: 3.1 s late, MRM)

# --- legfix_1214 (lcperfect LEGMRM-1214: a give-up re-route's second leg waits until the robot is settled on its first-leg lanelet; before,
# it could be set behind the robot -> "forward length is not enough" -> EMERGENCY_STOP). Universe v0.44.2: 2 mission_planner commits
# "Package legfix_1214 (n/2)". /work/ahmed/lcperfect/package/legfix_1214; set run /work/ahmed/repair/READY_TO_INSTALL.md. Unset = the car.
export NERO_MISSION_LEG_ON_LANE=1   # mission_planner: the two-leg re-route's second leg is set only once ego is on its first-leg
                                    # section and >= max(3.0 m, 0.6 s x speed) along its lanelet (2nd/3rd fields; dropped on the
                                    # first leg's last section); the 8 m straight-line test stays when the waypoint lies on no section

# mainpass_d1 (dgx/mainpass 2026-12-15, captures-1214pm row M2; universe ed908f898 / 683e6b3d5 + debug 6d533a4cc). Each switch unset = the car as before.
export NERO_SOA_SIDE_FIT=2.8                               # static_obstacle_avoidance: #11 12-14 16:57:21 "bad": a side wait (a car pacing in the next lane) keeps its stop no nearer its target than where a shift begun at 2.8 m/s still fits (the field crawled to the module's own stop line, the 0.49 m shift no longer fitted: INSUFFICIENT_LONGITUDINAL_DISTANCE, dead stop at 6.7 m, takeover)
# routeloop_1215 (nerostation/repair 2026-12-15, TRIAGE captures-1214pm G3, found by nerostation/routefar): a route whose map-segment walk
# would never end (a ring of route lanes: upstream getMainLanelets / getLaneletSequenceUpTo spin at 100 % CPU, no route answer until a
# restart) is refused at once ("Loop detected within route! [NERO_MISSION_LOOP_GUARD] ..."). Every route that answers today is unchanged.
# Start check: [NERO_MISSION_LOOP_GUARD] on: ... at the first route. Unset = the car.
export NERO_MISSION_LOOP_GUARD=1

# ekfmrm_1215 (EKFMRM-1214, 2026-12-15): one rejected ekf_localizer pose (Mahalanobis gate, a 0.1 s WARN) is no longer an MRM emergency stop at speed.
export NERO_LOC_EKF_WARN_TO_OK=1                           # system diag graph autoware-main-ekf1s.yaml: /autoware/localization/sensor_fusion_status = warn-to-ok on the ekf_localizer diag, + ekf_localizer pose/twist_no_update_count_threshold_error 100 -> 50 (ekf_localizer.ekf1s.param.yaml): a pose or twist loss >= 1 s is an ERROR = MRM at ~1.1 s, as today's WARN
# cpuopt_1218 (jetson/cpuopt 2026-12-18): two CPU fixes in the lidar pipeline, both bit-identical (verify mode on the car's replayed 12-16 trip:
# 0 differing transforms in 302 M points, 0 of 2500 CenterPoint frames differ); car replay bench: machine busy -1.8 % of total CPU, CenterPoint
# p95 53.0 -> 50.2 ms. Universe: 2 commits "Package cpuopt_1218 (n/2)" (pointcloud_preprocessor d6d60b2805, lidar_centerpoint 4cd6cc7c7f).
# Start check: 4 x [NERO_DC_EXP_SKIP] on, 1 x [NERO_CP_POSTPROC_PERSIST] on: box grid ... allocated once. Rollback: delete these lines = stock.
export NERO_DC_EXP_SKIP=1                   # cpuopt_1218: distortion corrector skips exp(0) for points stamped like the previous one (bit-identical; unset = stock)
export NERO_CP_POSTPROC_PERSIST=1           # cpuopt_1218: CenterPoint box grid allocated once, not every frame (bit-identical boxes; unset = stock)

# --- launchcheck_1221 (Ahmed 2026-12-21: "make a plan to ensure all modules get launched in the proper manner"): every Autoware module
# loads, or Auto is refused. Since 11-01 about 1 start in 7 lost a GPU module (CenterPoint, the occupancy grid or camera0's YOLOX:
# cudaErrorDevicesUnavailable right after a kernel "preempt timed out") and the panel still said RUNNING; 12-21 20:59 drove 38 min without
# CenterPoint. Nothing here stops or slows the car (Ahmed: "dont enforce a stop"): a message, and a NEW Auto engage refused by the bridge.
# Needs launcher GUI feature/launch-check (ui.module_check: true) and the bridge's NERO_MODULE_GATE=1 for the engage block + Restart button.
# Rollback: delete these two lines (no rebuild) = the car as before.
export NERO_MODULE_WATCH=1                          # nero_module_watch: every module in config/nero/expected_modules.yaml loaded + alive -> /nero/module_watch/status; launch keeps how each module was started, for the Restart button
export NERO_MODULE_AUTO_RELOAD=1                    # a GPU module refused at start (CUDA busy) is loaded once more, about 3 s after everything else is up
