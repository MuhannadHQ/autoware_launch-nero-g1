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
# lane change (session 3)
export NERO_LC_MIN_SAFE_CYCLES=5
export NERO_LC_WAIT_DECEL=0.4 NERO_LC_WAIT_CRAWL=1.2 NERO_LC_WAIT_ROLL=15
export NERO_LC_INCH_SHIFT=0.3 NERO_LC_INCH_RAMP=30 NERO_LC_INCH_REACT=0.5 NERO_LC_INCH_DECEL=3.0
export NERO_LC_INCH_BACK_DECEL=4.5 NERO_LC_INCH_BACK_LEN=4.0
export NERO_LC_FRENET_JOIN_FIX=5.0
export NERO_LC_PRED_LAUNCH_ACC=0.33
export NERO_LC_HOLD_V=2.5 NERO_LC_HOLD_OVERHANG=0.0 NERO_LC_HOLD_SAFE_CYCLES=5
# lane change (session 4): keep right after the U-turn
export NERO_LC_SAUDI_DIR=1 NERO_LC_STOPPED_MIN_INTRUSION=0.5 NERO_LC_APPROVED_NO_DELAY=1 NERO_LC_YIELD_FRONT=1.5,1.5,2,0
# session 5: keep right, lane change direction / adjacency, static avoidance
export NERO_KEEP_RIGHT=1 NERO_KEEP_RIGHT_EARLY=1 NERO_LC_HOLD_DIR=1 NERO_LC_ADJ_LIMIT=1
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
# keepright_1208 (KEEPRIGHT-2, 2026-12-08): the keep-right gate reads a rear view METER (how far back the target lane is really
# seen, from behavior_path_planner's occupancy grid, every cycle) instead of a fixed 40 m, and moves in two slow steps (lamp + 3 s
# drift to 0.25 m inside the line, then one crossing). Fields 5-11: src 1 (meter), margin 2 m, v_min 4.5 m/s, lean 3 s, gap 3 s,
# steady 1 s, request margin 2 m. NERO_LC_REAR_METER: free max 5, occupied min 65, grid age 0.4 s, range 60 m, cell 2 m, edge 0.25 m,
# markers 0. Rollback: export NERO_LC_KEEP_RIGHT_GATE=120,1.0,50,30 (= the fixed 40 m, bit for bit) and delete NERO_LC_REAR_METER.
# kruturn_1210 (12-13): 12th field 1 = no keep-right request / lean whose crossing cannot fit before the next junction (gentle
#   cancel Dd). krview_1210 (12-13): 13th field 0.5 = a held lean is given back for a rear-view block only after 0.5 s summed.
#   Rollback: drop field 13 (krview) / fields 12-13 (both) = the 11-field line before.
export NERO_LC_KEEP_RIGHT_GATE=120,1.0,50,30,1,2,4.5,3,3,1,2,1,0.5
export NERO_LC_REAR_METER=5,65,0.4,60,2,0.25,0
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
export NERO_LC_DEBUG_LANES=0 NERO_LC_ABL_IDLE_GUARD=1 NERO_LC_FRENET_CACHE=1 NERO_PO_FIX_10726=1   # mrm_1025: planner cycle at a lane-change wait (MRM 10-25 12:43)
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
export NERO_LC_ROUTE_GATE=1 NERO_LC_FIX_10819=1 NERO_LC_FRENET_ROOM=1 NERO_LC_STOP_COMFORT=1.0,1,2.0,1,0.5,0.5,0.5,0.85,0.5,2.0,0.6,1.0 NERO_LC_SHORT_WINDOW=1 NERO_LC_STOP_AT_TARGET=1.0 NERO_LC_FIX_11545=1 NERO_LC_MULTI_STOP_OFFSET=2.0 NERO_LC_MULTI_WAIT_CRAWL=2.5 NERO_LC_MULTI_YIELD_FRONT=1 NERO_LC_WAIT_COMFORT=1.0 NERO_LC_INCH_CLEAR=1.0 NERO_LC_DRIVABLE_DEDUP=1 NERO_LC_TRAILING_LIKELY=0.3 NERO_LC_MULTI_STAND_OFFSET=10 NERO_LC_MULTI_STAND_PREPARE=1 NERO_LC_DELAY_NO_ROOM=0 NERO_LC_MULTI_ROLL=1 NERO_LC_SIGNALLED_PREPARE=1 NERO_LC_MULTI_FRONT_HEADWAY=1 NERO_LC_CONT_SHORT_PREPARE=0.0 NERO_LC_CONT_FINISH=0.3,3   # streamjoin_1027 (replaces lcfinish_1027 / routelc_1026): route-required lane changes + joining a stream from the waiting place (lane change module)
export NERO_CRUISE_CUTIN_YIELD=3.0,12,1.2,2.0,2.0,2 NERO_CRUISE_CUTIN_STEEP=40,90,3.0,6.0,2.5   # cutin_1027: obstacle_cruise eases off for a car squeezing in beside / just ahead, brakes for a car turning in from the side that can no longer stop (QUEUE CUT)
export NERO_OSD_NOT_IN_WAY=3.0,1.1,30,0.2,0.3,1.0,0.5 NERO_CRUISE_YIELD_GAIN=0.2,0.5   # mergeahead_1027: obstacle_slow_down no longer slows for a moving vehicle that is not in the way (separating / keeping its lane beside), cutin_1027's squeeze yield brakes at its maximum only if that buys clearance (QUEUE SPD / CUTY)
export NERO_CRUISE_CUTIN_EARLY=1.5,0.5,0.5,0.05,0.5,1.0,2.5 NERO_CRUISE_CUTIN_TAPER=0.1,0.05   # cutinyield_1027: obstacle_cruise's squeeze yield starts early and shallow for a faster car moving in from beside (measured against its own lane), and asks only the braking that buys clearance (no crawl for a car that passes and pulls away; QUEUE C56M)
export NERO_IX_SIGHT=70,1.5,2.0,0.8,0.4,3.0,12.0,0.5,0.5   # leftsight_1027: at a stop-sign turn across a priority lane, wait for a car the lidar grid sees before perception publishes it; never stop inside that lane for a car it can clear (QUEUE LTP)
# give-way off (Ahmed 2026-11-01 13:5x: "turn off the giveway its not ready yet"): export NERO_SOA_CORRIDOR_GIVEWAY=6.0,12.0,0.3,1.0   # corridor_1027: static avoidance gives way to a car standing in / coming down the free width of a narrow street (keep right, wait or pass slowly, then go on)
export NERO_SOA_PATH_FROM_EGO=0.1,0.3   # pathstep_1028: static avoidance never steps its plan sideways under the robot (a jump > 0.1 m or the robot > 0.3 m off starts the plan from the robot)
export NERO_IX_CROSSING_HOLD=2.0,12.0,2.0,1.0,0.5,0.5,0.5,0.5,25,3.0,5.0,2.0   # crosshold_1028: at a stop-sign lane without a mapped crossing road, hold at the line while traffic is predicted across the robot's way
export NERO_SOA_ROUTE_LC=28 NERO_LC_MULTI_HOLD_V=6.0,3.0   # lca_1028: a car parked near a lane end is left to the route's own lane change; a double change is held in lane while the strict check says unsafe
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
export NERO_BPP_PROJ_FAST=1 NERO_LC_FRENET_REF_MEMO=1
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
export NERO_ABLC_LANES=1 NERO_ABLC_CENTRE=1.0,3.0,20 NERO_ABLC_WAIT=3.0 NERO_SOA_ABLC_HANDOFF=1.0 NERO_ABLC_CROSS=0.3,0.0 NERO_ABLC_BLINK=1
export NERO_LC_PASSED_CLEAR=0.8 NERO_LC_TERMINAL_OVERRUN=3.0,0.3,1,1.5,0.2 NERO_LC_R79_YIELD=0.3,1.0,1.0,4.0,3.0
export NERO_LC_R79_REAR=1.0,2.0,1.0,1 NERO_LC_R79_SHIELD=1.0 NERO_LC_HOLD_COMMITTED=1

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
export NERO_LC_FIX_10866=1 NERO_LC_FIX_11342=1 NERO_LC_FIX_11360=1 NERO_LC_FIX_12039=1 NERO_LC_FIX_13566=1
export NERO_SOA_FIX_10669=1 NERO_SOA_FIX_10890=1 NERO_SOA_FIX_11106=1 NERO_SOA_FIX_11302=1 NERO_SOA_FIX_13008=1 NERO_ABLC_FIX_10669=1
# in the code, not turned on yet: path-wide (they reach every module; simulated only on lane-change scenes):
# export NERO_BPP_FIX_10989=1 NERO_BPP_FIX_12039=1 NERO_BPP_FIX_12576=1 NERO_BPP_FIX_11288=1
# in the code, not turned on yet: cancels whose field case was never simulated (#12280 path miss: the 11-08 13:54 SOA14 MRMs, upstream ships it
# disabled in its yaml; #11599 ego out of lanes after a re-engage mid-change):
# export NERO_LC_FIX_12280=1 NERO_LC_FIX_11599=1
export NERO_LC_ABORT_ROOM=4.0,2.0   # abortroom_1111: no lane-change abort into a current lane blocked within the abort return length while the hold can stop on the approved path (A); a stalled abort is cancelled (B) (93795 stuck behind a standing truck)
export NERO_LC_GAP_AHEAD=1.0,3.0,0.5,0.5,0.5,6.0,0.25,0.3,1 NERO_LC_GAP_AHEAD_PREP=0.5,0.5,1.5,1 NERO_LC_GAP_AHEAD_KEEP=1 NERO_LC_APPROVED_PRED_FIX=1 NERO_LC_GAP_AHEAD_PACE=0.5,8.0,0.8   # gapahead_1112c: plan the gap behind a passing target-lane car while it is still coming, go as it passes (Ahmed 11-11 "plan it before the car is beside"); approved lane changes near a lane end re-checked with the true clock; an approved change behind the passer is paced in its lane (leave behind it) instead of held
export NERO_SOA_SQUEEZE=0.3,0.6,1.4,0.8,40,8,1.5,4,1,10,0.65,1.0   # squeeze_1114b: where a still barrier and a standing car queued beside it narrow the way, static avoidance squeezes through: recognised as soon as the queued car is in range (on the other side, within 10 m of the barrier), centred in the gap from then (never under 0.3 m to a queued car), the corner's own outline instead of its one-pose box, 1.4 m/s beside the queued cars; moving cars keep RSS
export NERO_SOA_ENVELOPE_CAP=0.5   # soa1_1116: static avoidance keeps an object's envelope at most 0.5 m past its CURRENT box + class buffer (stock: grow-only union / keep-if-inside up to 5x the box: 11-15 A1-A7 / B1 / B5 go-arounds and stops for parked cars)
export NERO_SOA_FRAG_STAND=1.0   # soa1_1116: standing >= 1.0 s at NERO_SOA_AMBIGUOUS_FRAGMENT's stop while the approved line keeps the vehicle's hard margin (only the +0.1 m tolerance missing) releases the stop (the extra line could never become ready at a standstill: 11-15 B2 stood 12.6 s + 2 takeovers)
export NERO_SOA_SIDE_LANE=2.0,1,1,3.0,1   # soa2_1116: static avoidance, a pass that takes the robot's body out of its lane waits until cars behind / alongside in that lane are 2.0 m clear of it (upstream's default; the 0.4 tuned for in-lane nudges let the robot swing in front of cars at 50-63 km/h: 11-15 B8); an in-lane nudge is not cancelled by a car keeping its own lane; a car appearing from behind mid-shift holds the shift inside the lane (gentle stop before the target unless the hold keeps its hard margin); a wait for such a car is held until the robot has started its shift (no 'overran dead line' pass)
export NERO_SOA_DEFICIT_STOP=0.2   # soa2_1116: static avoidance, a NEED_DECELERATION stop for a hard-margin deficit <= 0.2 m ends before the target at <= -1.5 m/s2 instead of at the module's stop line (11-15 B5: a standing truck's false-speed box, 0.13 m, -2.8 / -4.0 m/s2)
export NERO_SOA_SIDE_RELEASE=1.0   # soaside_1116: soa2's wait for a car behind before an object (NERO_SOA_SIDE_LANE) also ends once that object has needed no shift for 1 s (15 Nov 14:44 fork pole: the robot stood for good)
export NERO_SOA_DRIVABLE_MERGE_AHEAD=50   # lcstub_1115: static avoidance on a just-approved lane change: the soa14 lane merge also when the manager's overlap cut would chop the path ahead of the robot within 50 m (KRS change 1: a 5 m path stub -> -4.6 m/s2 brake for nothing)
export NERO_SOA_ROUTE_LC_PASS=12   # lcpass_1115: static avoidance gives a car on the route-change side to the lane change only when a lane change can pass it (its near end >= 12 m past where the change zone starts); else it swings round it itself (King Rd South start, 11-04 15:09: a car at the right kerb where the left lanes begin -> the robot stood behind it for good)
export NERO_LC_DRIVABLE_PREV_WIDE=1   # lcpass_1115: a lane change approved while static avoidance swings toward the change side keeps that swing's widened drivable area (no -4.2 m/s2 stop at the approval)
export NERO_LC_QUEUE=2.0,2.0,1.0,3.0,0.3,1.0   # lcqueue_1116: at a lane end beside a slow target-lane queue (<= 2 m/s) the lane change is judged and driven at the queue's speed (behind the car ahead: 2 m + 1 s x v), only in front of a follower measured holding back (or none), stopping in its lane if that follower closes; sideways only when the change can finish (King Rd South start, 11-08 13:57: 34 s stand + takeover)
export NERO_LC_INCH_BACK_STAND=0.3   # lcstand_1116: no pull-back bend in front of a STANDING robot (below 0.3 m/s): after a lane change is cancelled mid-move the robot no longer rejects every new lane-change path for a 10 deg kink (15 Nov 14:44 replay: 23 s)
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
# gapperf_1117 (10amimprovement 2026-11-16, QUEUE SETLOAD): the lane change candidate loop's lane-bound check and nearest index with the SAME
# numbers, faster: the combined target-lane bound + lanelet2's own R-tree kept per (lanes, side) instead of rebuilt per path point; findNearestIndex by
# position (the same index). 11-08 17:28: avoidance_by_lane_change worst 126 ms vs 219-239 ms (the car 134). Check mode (=2): 0 mismatches in 147,908 calls.
# Start and check: launch.log `[NERO_LC_GEOM_FAST] 1 (1: target-bound R-tree kept per lanes ...` once, then `[NERO_LC_GEOM_FAST] totals mode 1` every 20 s.
# Rollback: comment the line out (unset = as before).
export NERO_LC_GEOM_FAST=1
# sideperf_1117 (10amimprovement 2026-11-16, QUEUE SETLOAD): soa2_1116's side-lane check (does the planned body leave the lane) with the SAME answer,
# faster: the lane polygon's edges indexed by bands, a winding number per footprint corner, boost's own call within 0.1 mm of an edge. 11-08 19:15:51:
# static avoidance worst 56 ms vs 156-216 ms. Check mode (=2): 0 mismatches in 128,860 corners.
# Start and check: launch.log `[NERO_SOA_SIDE_FAST] 1 (1: lane polygon edges indexed by band ...` once, then `[NERO_SOA_SIDE_FAST] totals mode 1` every 20 s
# while the side-lane check runs. Rollback: comment the line out (unset = as before).
export NERO_SOA_SIDE_FAST=1
unset NERO_LC_FIX_12039   # setload_1117 (10amimprovement 11-17): the #12039 lane-change port off in the install set: at the 10-28 18:46 stop-sign turn (planning sim w18, 40 hogs) it alone kept lane_change_left / right running every cycle (set 6.3 / 6.9 Hz vs the car 6.7 / 7.2 / 6.8; off 7.1 / 6.7 = the car). Remove this line = #12039 on again.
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
export NERO_LC_COMMIT_ZONE=80,50,0                  # a route change to the LEFT waits until 80 m + 50 m per change before the end of its lane (keep right on long lanelets: one change 130 m, two 180 m)
export NERO_LC_SIGHT=45,15,1.4,1.5,1,50,1,0         # no lane change until the target lane behind is seen far enough that a hidden car at max(45, limit + 15) km/h could brake at 1.5 m/s2 (1.4 s reaction, 1 s gap, at most 50 m); lean inside the own lane to expose it; once seen again it must stay seen 1.2 s; last field 0 = never change blind
export NERO_LC_GIVEUP=10,3                          # no stand at a lane end: a route change still held (no safe gap / lane not seen) when the robot would now have to start braking for its waiting stop is given up; the robot keeps its lane and speed (the lean comes back to the centre first) and the route is planned again straight on from the next lane (two legs where the way back passes the same road); 3 s to get the new route, else it waits as before
export NERO_LC_GRADUAL=0.5,0.3,0.6,4,20,40,10       # a gentler lane change first (the car's shape only where it does not fit or is not safe): used while every car behind in the target lane is >= 20 m and >= 4 s back, with >= 40 m of lane left (10 m for the last change of a sequence); the car's lengths, buffers and lane-end path unchanged
export NERO_LC_GRADUAL_HEAD=5,7,9,12,14             # the gentle shapes are set by distance so the robot turns into the other lane at no more than 5 deg (then 7, 9, 12, 14 where the room is shorter); the car turns in at 11 deg at 20 km/h and 13-23 deg at low speed
export NERO_LC_DRIVABLE_SIDE=1                      # an approved change may use the target lane where the map draws two lanes side by side with separate bound ways on the same nodes (junction pieces): no pull-back, no stop as the change finishes
export NERO_LC_ABORT_SMOOTH=0.8,2.0,2.5,6,2,1.0,3.0,0.7,0.2,1   # a cancelled change returns smoothly at lane speed from where the robot will be 0.7 s along its path (gentle 0.8 m/s2 / 2 m/s3, 2.5-6 s; no new approval for 2 s after it); a cancel decided at once when waiting out the 0.6 s unsafe hysteresis would carry the robot past the point where its return still fits; the safety return within the car's 1.0 m/s2 lateral limit (no slow-down while returning) and used also when the gentle return would leave the lane
export NERO_LC_HOLD_REACH=1.0,1.0                             # the hold for an unsafe approved change (stop on its path) only where the robot can stop at 1.0 m/s2 (+1 m) before that path takes its body out of its lane; otherwise no slow-down in front of the closing car

# --- lcearly_1124 (24 Nov 14:38: early left signal 735 m before the lane left the route + MRM emergency stop at 20 km/h) ---
# Planning sim, map e20, the car's own 390 tracked objects of 24 Nov: lane-change timing FAIL -> PASS (no left request / lamp on the
# three-lane road), 0 MRM; prediction identical output, 2-3x cheaper (car estimate <= 60-75 ms/frame at the peak, was 243).
# Rollback: comment a line out (each line alone = the car of 24 Nov for that part).
export NERO_KEEP_RIGHT_CHAIN=4          # mission planner: keep right through parallel junction chains up to 4 sections deep (the right lane 2096573 -> 2118558 beside 2096571 -> 2118560)
export NERO_LC_COMMIT_ROUTE=1,1,1       # lane change: commit zone from where ego's lane leaves the route (walk), a waiting change the zone holds is cancelled (recheck), the zone counted in metres where a change may start (free)
export NERO_LC_IDS_CURRENT_FIRST=1      # lane change: lane-changing points carry {current, target}: the target lane's speed bumps / stop lines / crosswalks / lights stay visible to the velocity planner during the change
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

# --- stops_1125 (the robot stood for good with no reason shown where a route needs two lane changes it cannot fit: U-turn 2118496 3/3, W1 2096795) ---
# Planning sim on set1125: 23 Nov U-turn and W1 on e23 stuck 29 s -> drive on (give-up + re-route); must-keeps and the final e23 trip unchanged.
# Rollback: comment a line out.
export NERO_LC_GIVEUP_NOFIT=1   # stops 2026-11-25: a route change whose due changes cannot fit before the lane end is given up at once (re-route straight on), any speed
export NERO_LC_PREV_LANES_FIX=1   # stops 2026-11-25: the lane change module compares its previous BACK current/target lanes too (upstream compares each with itself), so a re-route refreshes the target lanes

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
export NERO_LC_GIVEUP_DUE=1                          # behavior_path_planner lane_change NERO_LC_GIVEUP: only a change due before the end of ego's lanes is given up
export NERO_LC_GIVEUP_GOAL_NEAR=100                  # lane_change NERO_LC_GIVEUP: the goal blocks a give-up only when its section starts within 100 m of route after the end of ego's lanes
# NOT in this package (DECISIONS PARKROW-LC): NERO_LC_SIGHT_LEAN_FOLLOWER=1 (the code is in patch 0007; unset = the car)
# turnentry_1126 (nerostation/turnentry, 2026-11-26): append to autoware_launch/config/nero/nero_switches.sh. Rollback: delete these lines
# (unset = the car exactly; each line is independent).
export NERO_SOA_TURN_ENTRY_ROOM=1.6        # behavior_path_planner static_obstacle_avoidance: a right (left) turn lanelet's outer bound is moved out 1.6 m over its first 10 m (+4 m taper) when the approach lane has a neighbour lanelet on that side and that band is >= 95 % covered by other map lanelets (a car parked at the turn's inner corner, 26 Nov 16:04 3f8b)
export NERO_SOA_FRAG_COMFORT=1.0,1.0       # behavior_path_planner static_obstacle_avoidance NERO_SOA_AMBIGUOUS_FRAGMENT: the stop for a carried vehicle re-rated while the robot moves is put no nearer than the -1.0 m/s2 / 1.0 m/s3 stopping distance when that still ends before the vehicle (else the firm -2.0 stop as today; 26 Nov 16:05:09 3abf)
# lcstream_1127 (nerostation/lcstream, 2026-11-27): append to autoware_launch/config/nero/nero_switches.sh. Rollback: delete this line
# (unset = the car exactly).
export NERO_LC_STAND_PASSER=1.0   # behavior_path_planner lane_change: below 1.0 m/s (a near stand at a lane end) a frenet candidate is judged on the approved check's rebuilt prediction (NERO_LC_APPROVED_PRED_FIX), NERO_LC_GAP_AHEAD takes no passer whose front is still behind the robot's rear, and a passer already beside / ahead is judged past GAP_AHEAD's 6 s choosing horizon (26 Nov 16:09:00.67: approved with c6fd closing at 6.2 m/s from behind, held, crept, cancelled -> takeover)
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
# lcwaitcost_1127 (behavior_path_planner lane_change): the candidate search while waiting at a lane end beside a stream, without
# deep copies (exact: the same candidates, verdicts, chosen path and stop point). 0 / unset = the car; 2 = + check counters.
export NERO_LC_WAIT_FAST=1
# lcjitter_1128 (behavior_path_planner lane_change), on top of lcwaitcost_1127 (NERO_LC_WAIT_FAST=1):
# - NERO_LC_RSS_FAST=1: port of upstream #13059 (the ego footprint per prediction and time shared across the objects of one safety
#   check, a bounding-box broad phase before both polygon intersection tests): exact (the same polygons, verdicts and debug entries);
#   2 = + check counters. 0 / unset = the base.
export NERO_LC_RSS_FAST=1
# - NERO_LC_FRENET_STAND=<pos m>,<yaw rad>: a SETTING of NERO_LC_FRENET_CACHE: while the robot stands, frenet candidates are reused
#   while ego's pose (and the previous path, the transient lengths) stays within 2 cm / 2 mrad of their build and every other input is
#   identical; never in the cycle after a safe verdict (the approving cycles build fresh; needs NERO_LC_MIN_SAFE_CYCLES >= 2).
#   ,1 as a third field = check mode (decides on a fresh build, compares). Unset = the base (the exact key only).
export NERO_LC_FRENET_STAND=0.02,0.002
# - NERO_LC_FRENET_DIST_MEMO=1: the frenet generation's terminal distance / arc lengths shared by the prepare metrics with a bit-identical
#   start pose within one search (exact; 2 = + check counters). 0 / unset = the base.
export NERO_LC_FRENET_DIST_MEMO=1
# - NERO_LC_LEAVE_SHARE=1: R79 and the gap-ahead share the "first predicted pose that leaves the current lanes" test per pose within
#   one safety check (exact; 2 = + check counters). 0 / unset = the base.
export NERO_LC_LEAVE_SHARE=1
# - NERO_LC_TAIL_LAZY=1 (Fable): path-shifter candidates built without the 300 m target-lane tail past the lane-changing end; the tail (the same
#   points for every candidate on one centerline) is computed once and appended to the candidates that leave the search (exact; 2 = check:
#   the base candidate decides, both compared). Needs NERO_LC_WAIT_FAST >= 1 and NERO_LC_FIX_13566=1. 0 / unset = the base.
# NOT ON in lcjitter_1128: exact (check mode 0 mismatches) and the lane change's path-shifter search cheaper (dense 4 hogs PS p95 51.7 -> 39.4 ms),
# but the load gate f24_road (371 objects, 4 hogs) regressed avoidance_by_lane_change p95 9.1 -> 23.2 ms (1128-025513 vs 030034 with it off):
# QUEUE row LCTAILABL-1128. Leave unset until that row is done.
# export NERO_LC_TAIL_LAZY=1
# lcwaitcost3_1128 (behavior_path_planner lane_change), on top of lcjitter_1128 (NERO_LC_WAIT_FAST=1 and the lcjitter lines):
# every line exact (check mode 2 = the base value decides, the fast one compared bit for bit, counters at exit). 0 / unset = the base.
#
# - NERO_LC_TAIL_LAZY=1 (lcjitter_1128, Fable; in lcjitter's code, switched ON here): path-shifter candidates built without the 300 m
#   target-lane tail past the lane-changing end; the tail (the same points for every candidate on one centerline) appended to the
#   candidates that leave the search. lcjitter left it off for an avoidance_by_lane_change load-gate regression that lcwaitcost3 traced
#   to an avoidance_by_lane_change knife edge on f24_road (1 run in 13, with or without this switch; no lane change search runs there):
#   QUEUE LCTAILABL-1128 / ABLHOT-F24.
export NERO_LC_TAIL_LAZY=1
# - NERO_LC_ARC_NOCOPY=1: the frenet generation's calc_limit distance per trajectory group without motion_utils' whole-path copies
#   (calcLongitudinalOffsetToSegment copies the container to read two points); the end's segment / offset once per search.
export NERO_LC_ARC_NOCOPY=1
# - NERO_LC_TL_POSE_MEMO=1: the target lanelet's front / back poses of the shared arc length to the target lanelet built once per search
#   (was: per prepare metric, a centerline copy + two getLaneletAngle scans each).
export NERO_LC_TL_POSE_MEMO=1
# - NERO_LC_TAIL_BOUND=1 (needs NERO_LC_TAIL_LAZY=1): a lazy candidate's footprint-vs-bound test reads the centerline's per-knot flags
#   for its last knots (they are the centerline's knots) instead of testing them again.
export NERO_LC_TAIL_BOUND=1
# - NERO_LC_COLL_FAST=1 (Fable, lcwaitcost3): the per-candidate safety check (is_colliding's RSS step loop, the collided-box-in-lanes
#   tests, R79 / gap-ahead lane-leave tests, uuid strings) without building / testing what a separating-axis proof (>= 1 mm) already
#   decides, with shared in-lanes answers and the early verdict; every debug entry field kept. Needs NERO_LC_RSS_FAST=1 for parts 1, 3, 4.
#   2 = check (the base decides, polygons / verdicts / every debug field compared). An optional ",<mask>" selects parts (default 63).
export NERO_LC_COLL_FAST=1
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
# Rollback: delete these lines (each unset = the car exactly as before); step 1 only = NERO_LC_WAIT_STEADY=1 and no NERO_LC_YIELD_SEEN line.
export NERO_LC_WAIT_STEADY=2       # lane_change: a wanted change leans once (<= 3 deg) to body 0.25 m inside the line and holds it until it crosses / gives up; centre (lamp only) while a car is 8 m behind .. 8 m ahead beside it, a car closes without a yield, or the lane behind is not seen
export NERO_LC_YIELD_SEEN=3.0,0.5,1.0,5.0,1.0  # lane_change: no approval while a closing car behind in the target lane within its speed x 3 s + 5 m has not slowed >= 0.5 m/s2 or opened its gap over 1 s; a car speeding up >= 1 m/s2 is judged on its speed in 3 s
export NERO_LC_SIGHT_BESIDE=1      # lane_change NERO_LC_SIGHT: trace only target lanelets beside / behind ego and lanes leading in within 60 m of way (not where the route folds back)
export NERO_KEEP_RIGHT_GAP=500     # mission_planner: a left / U-turn landing and the next manoeuvre needing that inner lane within 500 m along one lane: keep the route's own lane
export NERO_KEEP_RIGHT_EARLY_FB=1  # mission_planner NERO_KEEP_RIGHT_EARLY: every inner lane of a change chain moved early stays in the route (the change is tried early, never forced)
export NERO_KEEP_RIGHT_EARLY_WP=1  # mission_planner NERO_KEEP_RIGHT_EARLY: no right change moved back before the lane-change give-up's waypoint lane
# NOT on (built, Ahmed decides; /work/ahmed/lcturn/FABLE_C1.md): NERO_LC_SLOW_CHANGE=2.2 (lane_change: slow <= 1.0 m/s2 for a change only standing vehicles hold,
# give-up held while it fits and the re-route is expensive). PARKROW-LC option (c) = NERO_LC_SIGHT 8th field (release after N s standing): Ahmed's decision.
# --- lclate_1130 (mission_planner + behavior_path_planner lane_change; QUEUE KRUTURN-1129 / LCLATE-1129 / LCSOAQ-1130 / LCWAITUT-1122; on top of lcturn_1129) ---
# Ahmed 29 Nov drive C: #3-#5 19:29 (keep right put the robot in the right lane before U-turn 1114913: two changes in 52 m, three stands,
# takeover) and #8 "too late" 19:38 (the change toward the last U-turn asked only 130 m before the lane end in a busy lane). Planning sim on
# the car + lcturn_1129, e40: keep right no longer lands the robot outside the lane the U-turn needs (one change, no stand).
# Rollback: delete the export line (unset = the car + lcturn_1129 exactly as before).
export NERO_KEEP_RIGHT_LANDING=1      # mission_planner keep right: no outer parallel junction piece when a lane the route needs further in (U-turn / left turn) comes within its commit zone after the landing
# NOT on (built in the same code; /work/ahmed/lclate/DELIVERY.md; each fails the planner cost gate on S5 as written, see there;
# the first two are turned on by lclate2_1130 below with its cost cut, the third stays off):
#   export NERO_LC_COMMIT_ZONE=80,50,150  # #8 "too late": lane_change commit zone + 150 m while a moving car is centred in the target lane (4 of 5 sim runs in
#                                         # the middle lane before the U-turn queue; car + lcturn 0) - lane_change_left p95 +11.9 ms while the early change waits
#   export NERO_LC_BUSY_CLEAR=60,6        # with it: no approval / lamp / lean over a static-avoidance shift within 60 m; 6 s yield window in that early part
#   export NERO_LC_GIVEUP_DEADEND=1       # lane_change NERO_LC_GIVEUP: no give-up into a map dead end (19:37:53: 3 s without a lamp) - keeps the change searching
#                                         # at the dead end (same per-cycle cost; whole-run p95 +4.8 ms vs the sim's idle after the refused give-up)
# --- lclate2_1130 (mission_planner + behavior_path_planner lane_change; QUEUE LCLATE-1129 / LCUTURNL-1130; on top of lclate_1130) ---
# Ahmed 30 Nov ~12:1x "it should do the uturn form the left lane not use the middle lanelt to do that": map e40 lets U-turn 2123447 (the
# last one home) be entered from the middle lane's piece 2124014; the route took it (one change fewer). Planning sim (DELIVERY.md
# /work/ahmed/lclate-2): the route now enters it from the left lane's 2124012 (two left changes); the only U-turn on e40 / e23 it changes;
# S5 at 4 hogs 9.1 Hz, 0 MRM. Rollback: delete the export line (unset = lclate_1130 exactly: the U-turn from the middle lane).
export NERO_MISSION_UTURN_INNER=1      # mission_planner: a U-turn the map lets be entered from several lanes is taken from the leftmost lane
# NOT on (built in the same code, /work/ahmed/lclate-2/DELIVERY.md): the busy-lane early change with its cost cut - passes the no-load cost
# gate without the U-turn rule (lane_change_left p95 +0.8 ms) and reaches the middle lane at ~130 m in 6 of 6 S5 runs, but with two
# changes due it drops the planner to 6.7 Hz with 3 MRMs at the car's load (S5, 4 hogs):
#   export NERO_LC_COMMIT_ZONE=80,50,150 NERO_LC_BUSY_CLEAR=60,6   # (lclate_1130's lines above)
#   export NERO_LC_BUSY_HOLD=10           # lane_change: a gap in the busy lane no longer withdraws the early request
#   export NERO_LC_BUSY_SEARCH=1,1,2,1    # lane_change: the early wait's search cost (rotate / one tail per segment / every 2nd / skip under holds)
#   NERO_BPP_ABORT_KEEP_SOA=15 (branch lclate2/fb, not in this code; QUEUE LCABORTSOA-1130), NERO_LC_GIVEUP_DEADEND=1 (stays off).
# --- lcuturnl_1130 (behavior_path_planner lane_change + planner_manager + static avoidance; QUEUE LCUTURNL-1130 / LCABORTSOA-1130 /
# LCLATE-1129; on top of lclate2_1130) ---
# 29 Nov #8 "too late" / "it wanted to start switching lanes to the uturn", the last U-turn home (2123447), now from the LEFT lane (Ahmed
# 30 Nov; he deletes lanelet 2124014 on the car's map himself): the second change (middle -> left) has to join the U-turn queue. Planning
# sim (/work/ahmed/lcuturnl/DELIVERY.md; e40 without 2124014, and e40 + NERO_MISSION_UTURN_INNER): beside a crawling U-turn stream whose
# drivers stop for the waiting robot (scene qw) the READY base stands at the lane end for good; with these lines it joins in front of the
# driver who stopped. Rollback: delete the export lines (unset = lclate2_1130 exactly; NERO_LC_QUEUE back to lcqueue_1116's line above).
export NERO_LC_QUEUE=3.0,2.0,1.0,3.0,0.3,1.0,3.2,40   # lane_change (lcqueue_1116's rule, replaces its line above): queues up to 3.0 m/s (the field's U-turn queue crawls 2.1-2.8 m/s); an approved join stays under the rule while the car ahead is within 40 m (new 8th field)
export NERO_BPP_ABORT_KEEP_SOA=15 # planner_manager + lane_change + static avoidance (Fable): an aborting / failing lane change does not take static avoidance's shift with it (LCABORTSOA-1130)
# NOT on (built in this code, DELIVERY.md):
#   export NERO_LC_LEAD_FOLLOW=11.5   # lane_change: plan a change behind the slowest target-lane car in reach - earlier joins (2 m/s queue: first change at
#                                     # 75 m instead of 43 m) but one approve-then-abort out-and-back (0.85 m) behind a car braking to join a standing queue (a4k)
#   the busy-lane early change (NERO_LC_COMMIT_ZONE=80,50,150 NERO_LC_BUSY_CLEAR=60,6 NERO_LC_BUSY_HOLD=10 NERO_LC_BUSY_SEARCH=1,1,2,1): 8.9 Hz,
#   0 MRM at 4 hogs on S5 with this package, its no-load gate / copy-map load / must-keeps with it ON not run yet; NERO_LC_GIVEUP_DEADEND=1.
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

# ---- lcfinish2_1201 (lcfinish-2, 2026-12-01; on top of ixbehind_1130 / lcuturnl_1130; QUEUE LCLATE-1129, LCABORTSOA-1130) ----
# 29 Nov 19:38:11 #8 "too late" (the last U-turn home 2123447, Izdihar e40): the change toward the U-turn was asked only at the commit
# zone (130 m) in a busy middle lane, met the U-turn queue and was given up 65 m out; the robot stood beside the queue -> takeover. With
# Ahmed's edit (2124014 deleted) the S5 road ends at the U-turn, so the changes must be made before the queue. Planning sim
# (/work/ahmed/lcfinish-2/DELIVERY.md): S5 (the car's 10 Hz record of 19:36:30-19:38:31) reaches the middle lane before the queue in 8 of
# 11 runs (READY base 2 of 5); free lanes keep the car's 130 m zone (22 Nov LCEARLY); the held-lean stress set unchanged (0 out-and-back).
# Rollback: delete the export lines (unset = ixbehind_1130 / lcuturnl_1130 exactly).
export NERO_LC_COMMIT_ZONE=80,50,150   # lane_change commit zone (replaces the line 80,50,0 above): + 150 m while the target lane is busy (a moving car centred in it), free lanes keep 80 m + 50 m per change
export NERO_LC_BUSY_CLEAR=60,6         # lane_change: in the busy extension's early part (lane end beyond the base zone) no change over an earlier module's shift (static avoidance passing a parked car) and a 6 s closing window behind
export NERO_LC_BUSY_HOLD=10            # lane_change: the busy extension stays on until the target lane has been free for 10 s (no cancel of the waiting change in the first gap)
export NERO_LC_BUSY_SEARCH=1,1,4,1     # lane_change cost cut in the busy extension's early part only: one prepare duration per cycle after an unsafe search, one tail per segment, a search every 4th cycle while unsafe, 1 of 4 under a count-restarting hold (all hold UNSAFE only)
export NERO_LC_LEAN_CARRY=1.0          # lane_change: a waiting change's held lean (lcturn_1129's NERO_LC_WAIT_STEADY=2) survives planner_manager re-creating the change when another module is approved (sim: the lean dropped 0.72 m in one cycle -> -2.6 m/s2)
# NOT on (built in this code, DELIVERY.md): NERO_LC_LEAD_FOLLOW (lcuturnl) + NERO_LC_LEAD_BRAKE=1.0 (a braking target-lane leader predicted
# to stand): a4k's approve-then-abort gone, r_a4k keeps one (0.78 m) -> off; NERO_LC_GIVEUP_DEADEND (G4, lclate): see DELIVERY section 5.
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
# --- lcfinish3_1201 (behavior_path_planner lane_change; QUEUE LCLATE-1129 #8 "too late", 29 Nov drive C 19:38) ---
# The busy-lane early change (lcfinish2_1201) was undone by a car behind measured only at its current speed (a car speeding up from
# behind, or seen < 0.5 s: approved, aborted 2 s later = an out-and-back) and held 15 s while static avoidance's shift already moved the
# robot TOWARD the target lane round the angle-parked row (the gap closed meanwhile). With both lines: S5 (the car's 19:36 bag) middle
# lane before the U-turn queue in 9/10 runs per map (lcfinish2_1201 8/11), first-change approve-then-abort 3/11 -> 1/7.
# Rollback: delete the lines (unset = as shipped before).
export NERO_LC_REAR_ACCEL=0.8               # lane_change: a target-lane car behind speeding up >= 0.8 m/s2 (least squares over 1 s, its first 0.2 s skipped) is predicted speeding up (<= 2.5 m/s2, 3 s, <= 13.9 m/s), never let out by R79 / read as yielding; a car behind seen < 0.5 s holds the approval
export NERO_LC_BUSY_TOWARD=0.3,0.2          # lane_change: the busy-lane early change (first of >= 2 changes due) is not held by NERO_LC_BUSY_CLEAR while the previous module's path is shifted >= 0.3 m TOWARD the target lane and nowhere > 0.2 m away; the module's own checks decide
# NOT on (built in this code, lcfinish-3 DELIVERY.md): NERO_LC_LEAD_QUEUE=2.0 (+ NERO_LC_LEAD_FOLLOW=11.5, NERO_LC_LEAD_BRAKE=1.0): pass the
# placed queue scenes (r_a4k's 0.78 m out-and-back gone) but on the car's 19:37 bag replay (S5b) they led to contacts with the recorded
# slow queue car a584 (2 of 3 runs) and, with REAR_ACCEL, a 12 s stand at a U-turn exit (ls_uturn) -> QUEUE LCLEADBRAKE-1130.
# NERO_BPP_REF_PREV_DRIVEN=1 (behavior_path_planner_common / planner_manager: the reference path behind ego keeps the predecessor ego drove
# at a junction exit; removes the factor-less brake jab of MVPNOFACTOR-1201 on ix_fxn but moves the junction arrival onto a fast crosser
# -> the junction batch decides). NERO_LC_GIVEUP_DEADEND=1 stays off (qw0 stuck 2/2).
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
# NOT on (built in this install, ixfinish DELIVERY.md): NERO_BS_AHEAD_SKIP (blind_spot: a vehicle wholly ahead of the robot's front is not a
# target; it also shortened a real passer's hold 0.3-0.4 s: QUEUE BSLEAD-1129). NERO_BPP_REF_PREV_DRIVEN (lcfinish3_1201's built_off_bpp/,
# not in this install) stays off: without the jab the robot meets fast crossers at full speed (QUEUE IXAPPROACH-1201, DECISIONS IXAPPROACH).
# --- lc2check_1201 (behavior_path_planner lane_change + planner_manager; QUEUE LC2CHECK-1201, LCLEANCONT-1201) ---
# 29 Nov drive C #8 / #7 (the last U-turn home) and Ahmed's held-lean bar ("holding the lean and only going when the car behind shows a
# yield"; an approve-then-abort is an out-and-back). (1) The second change (middle -> left) was approved on the candidate check and the
# approved path's own check called it unsafe 0.8-1.2 s later -> abort (~1 in 4 S5 runs, every stack): the approved check re-reads the car
# behind every cycle and NERO_LC_R79's speed-up clause read a 0.6 m/s dip in its reported speed as speeding up; the abort RSS then failed
# at the clipped last pose. With NERO_LC_APPROVE_CHECK the path about to be approved must pass the approved path's check now (same
# function, same data) and a preview of what that check reads within the next second (the car behind at its recent peak speed + its
# rise; R79's approved form at the leave or the abort RSS at the end of the change). The approved / abort check itself is unchanged.
# Rollback: delete the line (unset = as shipped).
export NERO_LC_APPROVE_CHECK=1,0.0,1.5      # lane_change: an approval must pass the check the approved path is held to (now and previewed 1 s)
# (2) The held lean dropped for 1-2 cycles when the waiting change was re-created (static avoidance's 0.10 m re-plan displaced the waiting
# change for one cycle, then the re-created change's first cycle returned the previous path): the path 0.8 m from the leaning robot ->
# a factor-less -2.8. NERO_LC_LEAN_CARRY's 2nd field = 1: the re-created change outputs the carried lean from its first cycle;
# NERO_BPP_LEAN_CHAIN: in the displacing cycle the waiting change runs on static avoidance's output (its stops and speeds kept).
# Rollback: NERO_LC_LEAN_CARRY back to 1.0 (lcfinish2_1201's line above) and delete NERO_BPP_LEAN_CHAIN.
export NERO_LC_LEAN_CARRY=1.0,1             # lane_change: (replaces the 1.0 above) the carried lean also in the re-created change's first (IDLE) cycle
export NERO_BPP_LEAN_CHAIN=1                # behavior_path_planner: a waiting lane change displaced by static avoidance's waiting request runs on its output
# NOT on: NERO_LC_LEAD_QUEUE / LEAD_FOLLOW / LEAD_BRAKE (lcfinish-3, LCLEADBRAKE-1130: see lc2check DELIVERY section 4);
# NERO_LC_SIGHT unchanged (LCSIGHTFIRST-1201: no view cap / hidden-car speed removes the late-seen car's abort without making the change
# impossible at 20 km/h; the fix is KEEPRIGHT-2's per-cycle rear-view meter).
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
# --- lczone_1202 (behavior_path_planner lane_change; QUEUE LCZONEDROP-1201, LCLEANCONT-1201; on top of lc2check_1201) ---
# 29 Nov drive C #8 (the last U-turn home, middle -> left before U-turn 2123447) and Ahmed's held-lean bar ("holding the lean and only
# going when the car behind shows a yield"; no in-and-out). (1) While the busy-lane early change waited, NERO_LC_BUSY_CLEAR's reader took
# the robot's OWN held lean (written into the path it reads) for a static-avoidance shift: the lamp went off with the lean held, and when
# NERO_LC_BUSY_HOLD's 10 s ran out the commit zone withdrew the waiting change and the 0.9 m lean dropped in one cycle (sim S5: 3 in 10
# READY draws, path step 0.88 m, factor-less brakes to -3.15). NERO_LC_BUSY_OWN: the reader leaves the own lean out (the lamp stays on),
# the last change holding its lean waits for the base zone as its own rule, and is not withdrawn when the busy extension ends; at that
# hold's release (3 s) NERO_LC_YIELD_SEEN also judges the robot's own follower closing >= 1.5 m/s (it may pull out to pass on the target
# side: sim 1202-104126 / 112119 aborted 1 s after such an approval). 5th field (Ahmed 12-02, indecisive drivers: "the robot should
# know when to commit"): within 160 m of the lane end a target-lane car behind that NERO_LC_R79_YIELD has measured holding back for
# the robot (and that is not speeding up again) releases the own-lean hold, so the change goes on its own checks while he still
# yields (sim stress3 stopgo: held to the base zone, approved 0.8 s before he went -> abort); further out it holds as before (lcfinish-3:
# released at 172-197 m the change crossed into the far-left outline). Rollback: delete the line (unset = as shipped); 4 fields = no
# release.
export NERO_LC_BUSY_OWN=1,0.5,1.5,3,160     # lane_change: the busy-lane early wait holds the robot's own lean, lamp on, not withdrawn; own follower judged at the release; a measured yielder releases it within 160 m of the lane end
# NERO_LC_APPROVE_CHECK 4th field = 1 (Ahmed 12-02, indecisive drivers; replaces lc2check_1201's 1,0.0,1.5 above): at the approval a
# target-lane car behind whose speed has risen since its lowest of the last 1 s by >= 0.5 m/s at >= 0.8 m/s2 (NERO_LC_REAR_ACCEL's own
# measure) is judged as NERO_LC_REAR_ACCEL will judge it a moment later: no NERO_LC_R79 let-out, the abort RSS at the end of the change
# with REAR_ACCEL's prediction (that rate <= 2.5 m/s2 for 3 s, <= 13.9 m/s); also a car latched as yielding once it speeds up again.
# Approval side only (the approved-path check and the abort are untouched): a driver who took his yield back is not approved into
# and then aborted from (sim stress3 hover: approved 0.6 s after he turned up again, aborted). Field price (29 Nov cut): +15 refused
# car-cycles of 1,334, approval windows unchanged. 5th field 0.15 (wait and see): a car behind within 40 m that slowed >= 1 m/s in
# the last 3 s and is now >= 0.15 m/s above its 1-s low, that low 0.1-0.5 s old, holds the approval <= 0.4 s, until it either holds
# its speed (go) or reads as speeding up again (the rule above): the approval no longer lands at the moment a driver takes his yield
# back (sim stress3 waver1 / hover: approved 0.0-0.25 s after his low, aborted 0.4-0.9 s later). Field price 5 car-cycles of 1,334.
# Rollback: back to 1,0.0,1.5 (both fields off) or 1,0.0,1.5,1 (the 5th off).
export NERO_LC_APPROVE_CHECK=1,0.0,1.5,1,0.15  # lane_change: the approval preview judges a car speeding up again behind as NERO_LC_REAR_ACCEL will, and waits to see one just turning up
# NOT on: NERO_LC_LEAN_CARRY's 2nd field = 2 (built in lczone_1202 for LCLEANCONT-1201's known limit: a waiting change with NO held
# lean re-created within 1 s would output its waiting path on its first (IDLE) cycle, not the previous module's). Left OFF: that cycle
# brakes ~0.25 s earlier into the left.yaml qw0 queue wait and tipped its queue deadlock (stuck 3 of 9 vs 0 of 6 without it; READY 1 of
# 11). NERO_LC_LEAN_CARRY stays 1.0,1 (lc2check_1201's line above).
# NOT on: NERO_LC_LEAD_APPROVE (built, OFF: LCLEADBRAKE-1130's bar not met, the LEAD rules stay OFF; lczone DELIVERY section 4).
# --- lcnosafe_1203 (behavior_path_planner lane_change + behavior_velocity speed_bump; QUEUE LCNOSAFE-1203, BUMPFACTOR-1203; on top of
# lczone_1202) ---
# 29 Nov drive B #10 (17:40:38-58, e40 2097124): a right change due before the end of 2097124 was held (307905 beside, then NERO_LC_SIGHT
# for the chase car 10 m behind) inside NERO_LC_GIVEUP's zone, and the give-up never acted: the zone and its 3 m/s gate were judged at the
# highest speed of the LAST 8 s only, and inside the approach the robot slowed for longer than that (bump 2119938 to 7 km/h, the rolling
# wait's own cap) -> the zone shrank faster than the distance to the waiting stop, then the gate shut -> stand at the waiting stop with the
# lamp on, takeover at 1 km/h (Ahmed 23 Nov: "no standing is dangerous ... so it doesnt change blind"). NERO_LC_GIVEUP_HOLDV: the zone is
# judged at the highest speed the robot had on this lane under this route while a change this way was wanted (a latch per direction; a
# new route starts over; it carries over a lane switch fed <= 20 s before, or into the lane beside on the change's side = the robot made
# one change of this route toward it, #10's two changes in a row); a robot that entered the lane slowly never had 3 m/s there and keeps
# the wait (lcgv c13). Only the give-up's timing moves; every safety check and the change itself are untouched. Rollback: delete the
# line (unset = as shipped).
export NERO_LC_GIVEUP_HOLDV=1                        # lane_change NERO_LC_GIVEUP: the zone and its 3 m/s gate are judged at the lane's approach speed, not the last 8 s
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
# lcnosafe_1203's latch made a give-up due on a lane whose way straight on has no route to the goal (U-turn 2123447's approach): the
# mission planner refused it, the lamp went off ~3 s and the lean came back early (S5b 1203-145853, S5 r2 1203-141447). 2nd field: no
# latch on such a lane (the zone, gate and lean-back on the last 8 s, as before lcnosafe_1203). Rollback: delete the line (= HOLDV=1).
export NERO_LC_GIVEUP_HOLDV=1,1                      # lane_change NERO_LC_GIVEUP: HOLDV's latch is not used where the way straight on has no route to the goal
# --- lchold_1203 (behavior_path_planner lane_change; QUEUE LCHOLD5823-1203; on top of soacrawl_1203) ---
# S5's parked car 5823 (the last U-turn approach home): the waiting left change was approved 19 m before it while static avoidance was
# still building its in-lane pass (its path 0.30 m over at the prepare end, 1.10 m needed at 5823); the approved path passed 5823's
# corner with the body at ~0 m, obstacle_stop put its stop on 5823 in that same cycle, a car behind then made the path unsafe,
# NERO_LC_ABORT_ROOM refused the abort (5823 inside the return length) and the robot stood on the approved path to the end (sim
# 1203-194802; lczone 174131 / 212633 / 214515). NERO_LC_PATH_CLEAR: the path about to be approved must keep >= 0.3 m (static avoidance's
# hard-margin body gap) between the robot's footprint and every standing object touching the current lanes, from the robot to the end
# of its lane changing; closer -> the approval waits (the lean and the lamp are held, static avoidance keeps its in-lane pass, the change
# comes once a path clears). The approved path, its abort and cancel are untouched. Rollback: delete the line.
export NERO_LC_PATH_CLEAR=0.3                        # lane_change updateLaneChangeStatus: no approval of a path passing a standing current-lane object < 0.3 m
# --- abortsoa_1208 (behavior_path_planner lane_change; QUEUE ABORTINTO5823-1203; on top of lchold_1203; univ abortsoa/v12e) ---
# S5's parked car 5823 (half the kerb lane deep, 1.16 m left to the line, robot 0.82 m wide): an approved left change aborted back onto
# static avoidance's line past it (obstacle_stop at 5 m/s, -3.8 m/s2, a stand), or crept / squeezed past it in lane. Ahmed 12-07 ~22:25:
# "30s wait isnt practical and crepping at walking speed is dangerous in a main street"; his own passes of deep parked cars: ~2 s more
# standing then out from standstill with a full lane change (4-6 km/h at the line, body gap ~0.9 m), or still moving out from ~26 m
# before the car's rear at 16-17 km/h (gap 0.94), never an in-lane squeeze, never closer than 0.46 m.
# NERO_LC_ABORT_CLEAR=<gap>,<mode>,<v_min>,<v_parked>,<close>,<pass>,<real>: approval only where an abort's return keeps >= 0.15 m to
#   every parked vehicle (<= 1.0 m/s); an abort beside a standing car only where its own return passes it by >= 0.80 m planned (~0.6 m
#   body), else the robot stays on the approved change and obstacle_stop stops it behind the car.
# NERO_LC_STUCK_CLEAR=0.42: while stuck, a standing current-lane car the approved path clears by >= 0.42 m is judged by that clearance,
#   not by the RSS box upstream adds when stuck.
# NERO_LC_STAND_OUT=<body gap>,<max heading deg>,<safe s>,<mode>: held stuck behind a standing car the approved path passes < 0.6 m,
#   the first stand-start change around it (prepare 1-2 m, strict RSS safe for 1.0 s, heading <= 25 deg) clearing every standing
#   current-lane car by >= 0.6 m replaces the approved path (the change stays approved).
# NERO_LC_CANCEL_CLEAR=1: a change in its prepare phase is not cancelled onto the previous module's line where that line passes a
#   standing current-lane car < 0.80 m (an in-lane squeeze); it stays approved, the hold stops the robot behind the car.
# NERO_LC_RUN_CLEAR=<gap>,<trigger>,<max bump>,<max heading deg>,<max a_lat>,<mode>: while an approved normal change runs and its last
#   verdict is safe, a path passing a standing current-lane car under <trigger> m is bumped sideways toward the target lane (smooth
#   from ~1 m ahead, full before the car, the rest of the same change scaled: same end, same lamp, still approved) until it keeps
#   <gap> m, only if the bumped path passes the approved-path check with the strict RSS; else the path is kept as it is. It never holds,
#   cancels, aborts or stops anything. obstacle_stop, its margins and every brake are untouched.
# Rollback: delete these five lines (= lchold_1203 as on the car; the earlier v11 candidate's single NERO_LC_ABORT_CLEAR line is not in this set).
export NERO_LC_ABORT_CLEAR=0.15,1,2.0,1.0,1.0,0.80,2       # lane_change: approval clear of parked cars + abort only onto a >= 0.80 m return
export NERO_LC_STUCK_CLEAR=0.42                             # lane_change: stuck behind a standing car the path clears >= 0.42 m -> judged by that
export NERO_LC_STAND_OUT=0.6,25,1.0,1                       # lane_change: stuck behind a squeezed standing car -> a stand-start change around it
export NERO_LC_CANCEL_CLEAR=1                               # lane_change: no prepare-phase cancel onto an in-lane squeeze of a standing car
export NERO_LC_RUN_CLEAR=0.70,0.55,0.6,6,0.6,1              # lane_change: a running change passing a standing car < 0.55 m is bumped to >= 0.70 m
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
# lcabort_1208 (LCABORT-1208): a fast car closing from behind in the target lane -> abort at once and return firmly when the
#   return clears it; near the lane end stop at the re-change's reach, re-change, U-turn. Also changes in place above:
#   NERO_LC_STOP_COMFORT 1.0 -> 4+ fields, NERO_LC_TERMINAL_OVERRUN 3.0,0.3 -> 4+ fields (lcabort_d65 sets the final values).
export NERO_LC_ABORT_CLOSER=2.5,0.1,2.0,6.0,0.5,2.0,1.0,6.0,4.0,1.0             # lane_change: abort + firm return for a fast closer from behind
export NERO_LC_CLOSER_EASE=1                 # lane_change: that return is the gentlest one that still keeps 0.9 m from the car; less room = the firm return as before (lcease_1217)
# qpace_1209 (S5QUEUE): within 120 m of the terminal a waiting route change paces beside a slow moving target-lane queue (slot
#   ride / drop back, a speed cap only) and refuses its own approval beside the queue; never loosens a check or a brake.
export NERO_LC_QUEUE_PACE=120,1.0,0.5,0.8,12,1,5.0,0.3,1.0,0.8,0.3,15  # lane_change: pace into a crawling U-turn queue; 12th = PASS_UP s (uqpass_1214: drive past a standing yielder with >= 13 m open ahead of it to the slot it holds)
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
# --- abortkeep_1209 (LCABORT-MRM; Ahmed 12-10 "upload the ready packages"; NeroStation /work/ahmed/mainlc DELIVERY.md section 7) ---
# A lane-change abort keeps its own return path when that cycle's candidate search finds no lane-change path, instead of handing
#   the controller the previous module's path ~1.9 m beside the robot (control_validator -> EMERGENCY_STOP). Rollback: delete the line.
export NERO_LC_ABORT_KEEP=1                                # lane_change: an abort path stays the output while the abort runs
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
export NERO_LC_KR_UTURN=1,45,20,1                          # lane_change (kruturn_1210): keep right straight after a U-turn, lamp first at the exit
export NERO_LC_NEXT_LANE_SLOW=4.0,0.5                      # lane_change (s5b_1210): a slow queue car hugging the line from the next lane is not a target-lane car
export NERO_LC_SIGHT_PEEK=0.4                              # lane_change (s5b_1210): the held lean may peek 0.4 m past the robot's own follower
export NERO_LC_YIELD_LIKELY=0.3                            # lane_change (h6_1210): yield holds judge only the safety check's trailing set
export NERO_LC_GIVEUP_COUNTING=3.0                         # lane_change (h6_1210): no give-up (max 3 s) while the gap behind is opening
export NERO_LC_GIVEUP_APEX=20,1.0                          # lane_change (c2_1210): the give-up's 3 m/s gate is waived within 20 m of a turn exit
export NERO_LC_GIVEUP_REST_LANE=3.0                        # lane_change (c2_1210): the 20 s rest after a give-up holds that lane only
export NERO_LC_SHORT_WINDOW_VMIN=1.4                       # lane_change (d_1211): two changes due in a too-short window are planned at 1.4 m/s
export NERO_LC_WINDOW_TAIL=1                               # lane_change (lc_window_tail_1213): the short window starts at the changes still due
export NERO_MBP_TURN_COMMIT=4.0,5,0.1,3,10,2,0,0.5         # map_based_prediction (mbp_turn_commit_1213): a slow car steering into a turn keeps only turn paths
export NERO_IX_SLIVER=0.5,0.3,1                            # intersection (ix_sliver_1213): no hold for cars in a lane that conflicts only by a map sliver
# --- rcroute_1213 (lcperfect RC-ROUTE, 12-09: 24 lane-change give-ups, 16 re-route loops). Universe v0.44.2: 5 commits
# "Package rcroute_1213 (n/5)" (mission_planner + lane_change). /work/ahmed/lcperfect/package/rcroute_1213 (DEPLOY_CHECKLIST.md,
# evidence.md); set run /work/ahmed/repair/READY_TO_INSTALL.md. Each switch unset = the car as before. Needs NERO_LC_BUSY_HOLD=10,
# NERO_LC_COMMIT_ZONE=80,50,150 and NERO_LC_KEEP_RIGHT_GATE (first field 120) above.
export NERO_MISSION_LC_ROOM=300,100                        # mission_planner (rcroute_1213 A): price a lane change by its room (10 + 300 x 2^(-room/100) m)
export NERO_LC_KEEP_RIGHT_NEEDED=1                         # lane_change (rcroute_1213 D): a right change the route needs is not a keep-right change
export NERO_LC_GIVEUP_FRESH=3.0,0.6                        # lane_change (rcroute_1213 F): no give-up before the change's target lane has been checked (<= 3 s; room to stop at 0.6 m/s2 + 1 s)
# NERO_LC_BUSY_ARM (rcroute_1213 E): BUILT here OFF; switched on by busyarm_1214 at the end of this file
# --- rearview_1213 (lcperfect RC-REARVIEW, 12-09: 9 of 24 give-ups were "the target lane behind is not seen far enough", the lane hidden
# by the robot's own follower). Universe v0.44.2: 5 lane_change commits "Package rearview_1213 (n/5)" on rcroute_1213's.
# /work/ahmed/lcperfect/package/rearview_1213 (DEPLOY_CHECKLIST.md, evidence.md); set run /work/ahmed/repair/READY_TO_INSTALL.md.
# Unset = the car / rcroute_1213. Shapes the car's existing NERO_LC_SIGHT / NERO_LC_SIGHT_PEEK=0.4 / NERO_LC_WAIT_STEADY lean.
export NERO_LC_LEAN_ANCHOR=1                               # lane_change (rearview_1213): the held lean / peek is one ramp anchored where it was taken (reaches 0.8-1.1 m while rolling)
# export NERO_LC_SIGHT_PEEK_BEHIND=1                       # lane_change (rearview_1213 B3): BUILT, OFF (a follower on the route lanelet before counts as own; never exercised)
# export NERO_LC_SIGHT_PEEK_ROOM=8,8                       # lane_change (rearview_1213 B1): BUILT, OFF (waiting stop 8 m earlier while hidden; acted only far out)
# --- uqpass_1214 (lcperfect TASK-11, the 1212 m stall before U-turn 2123447 on trip_home_grid: the R -> M change before the U-turn, and
# PASS_UP + PU_SLOT for a courteous U-turn queue). Universe v0.44.2: 7 lane_change commits "Package uqpass_1214 (n/7)" on rearview_1213's.
# /work/ahmed/lcperfect/package/uqpass_1214; set run /work/ahmed/repair/READY_TO_INSTALL.md. Also: NERO_LC_QUEUE_PACE above has a 12th field 15.
# Unset (and the QUEUE_PACE line back to 11 fields) = rearview_1213. Needs NERO_LC_TRAILING_LIKELY, NERO_LC_WAIT_STEADY=2, NERO_LC_SIGHT(_PEEK), NERO_LC_INCH_CLEAR above.
export NERO_LC_INCH_FAR_LANE=2                             # lane_change (uqpass_1214): a car in the lane beyond the target lane (clear of it, no likely path into it) neither caps nor gives back the held lean
export NERO_LC_LEADING_LIKELY=0.3                          # lane_change (uqpass_1214): a car ahead beyond the target lane pulling away counts only through a predicted path into the target lanes at >= 0.3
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

# --- lcpersist_1216 (Ahmed 2026-12-15: "we dont want to delay the give-up we want to remove it"): a route lane change is wanted until it is
# made or its last start is passed; lamp, lean and search stay on. lane_change only, on 718f794d5 (no other ready package needed).
# Rollback: delete these four lines (NERO_LC_R79_YIELD then falls back to its line above) = the car exactly as before.
export NERO_LC_PERSIST=1                    # no give-up (NERO_LC_GIVEUP* above do not act); the new route is asked for once the last start is passed
export NERO_LC_LEAN_AHEAD=1,1.0   # lane_change (lcjerk_1219): a held lean cut for a car from behind is given back to end 1.0 s before it is beside (same cars, cycle, level; never faster than the 0.8 m/s2 ramp)
export NERO_LC_LEAN_EASE=1        # lane_change (lcjerk_1219): a waiting change that loses its last start (missed / new route) with the lean out eases it back by the way back, not in one cycle
export NERO_LC_LEAN_FRESH=1       # lane_change (lcjerk_1220): while a waiting change's output is not the plan, its held lean's ramp is drawn from the robot (place, heading), so the first used plan starts at the robot
export NERO_LC_LEAN_KEEP_OWN=1    # lane_change (lcjerk_1220): the held lean's "never plan the robot back" floor is the robot's own place (a lane wider at the robot than at the waiting stop lifted the plan toward the line)
export NERO_LC_TURN_ANGLED_R=1   # lane_change (lcmissed_1220): the last change before a RIGHT turn may end angled: wholly in the lane 1 m before the lane end (6.4 m instead of 11.3 m); corner clear before the go; no take-back once moving
# export NERO_LC_TURN_ANGLED_L=1 # left turns / U-turns: OFF (offline it would take 12-17 18:56:13, a wrong go)
export NERO_LC_LEAN_BOTH=1,0.7,1,6,8,4      # lean held to either side, limited by a car beside (0.7 m aim, 0.5 m kept); a change taken back ends at the lean;
                                            # a robot standing at its waiting stop without its lean rolls up to 6 m on to take it
                                            # after a missed change the lean is kept up to 4 s while a car is beside / arriving on the other side
export NERO_LC_YIELD_DV=2.0,1               # a car behind < 2 m/s faster needs no shown yield; the gap rule itself is unchanged
export NERO_LC_R79_YIELD=0.3,1.0,1.0,6.0,6.0  # (replaces 0.3,1.0,1.0,4.0,3.0 above) a yield counts from a gap of 6 m

# --- lcmust_1216 (Ahmed 2026-12-16: "i want to remove the optionality in lane changes they all should switch like the have to ones"): no
# keep-right / optional kind of change any more: every change, left or right and after a U-turn, leans at once, keeps lamp and lean, keeps
# trying. Drive 12-16 12:28:12-12:28:43: the keep-right gate refused the lean after the U-turn every second ("rear view (meter) m < S_crit m").
# First field 0 = the label is off (the other fields, NERO_LC_KEEP_RIGHT_NEEDED and the lamp-first part of NERO_LC_KR_UTURN then do not act;
# NERO_LC_SIGHT and the gap rules still decide the crossing). lane_change only, on f0c10fc6e.
# Rollback: delete these three lines = the car as before.
export NERO_LC_KEEP_RIGHT_GATE=0,1.0,50,30,1,2,4.5,3,3,1,2,1,0.5  # (replaces the first field 120 above)
export NERO_LC_REG_HOLD=1                   # a waiting change keeps lamp and lean through a junction driven straight on; its crossing waits for the end
export NERO_LC_LEAN_STAY=0.15,0.25          # a change found unsafe while the robot is still within 0.15 m of its lean waits on at once (was: 3 s "back" to the same place)

# --- steepless_1217 (Ahmed 2026-12-17, after "cancelling: it returns too far and jerky"): no steep slow lane change. On 12-16, 20 of 30 slow
# right changes crossed the line at 15 deg or more (7.6 deg at speed). lane_change only, on 4e2650776 (lcmust_1216).
# Rollback: delete these two lines = lcmust_1216 as before (no rebuild).
export NERO_LC_GRADUAL_LIKELY=0.3           # the robot's own follower no longer counts as a car in the target lane, so the gentle shapes are tried (each still passes the full safety check)
export NERO_LC_STEEP_WAIT=14,60             # where a junction leaves room only for a change steeper than 14 deg and the lane goes on >= 60 m after it, the change is made after the junction

# --- r79free_1214 (lcperfect UTURNSLOW-1210 + HOVERCUT-1214: a slow target-lane car behind with free road ahead of it is judged
# by R79 on an assumed speed-up; a holder behind that is still slowing holds the approval until its low is in, a turn back up is measured at once).
# Universe v0.44.2: 8 lane_change commits "Package r79free_1214 (n/8)" on izpark_1213b's. /work/ahmed/lcperfect/package/r79free_1214
# (DEPLOY_CHECKLIST.md, evidence.md); set run /work/ahmed/repair/READY_TO_INSTALL.md. Unset = the car. Needs NERO_LC_REAR_ACCEL (0.8) and
# NERO_LC_APPROVE_CHECK with its 5th field above.
export NERO_LC_R79_FREE=5.0,30,0.5          # before the approval, a target-lane car behind at 1.0..5.0 m/s heading along the lane with nothing within 30 m
                                            # ahead of it is judged by R79's S_crit on a 0.5 m/s2 speed-up (third field required)
export NERO_LC_HOLDER_RISE=0.5,0.8,0.25     # a car R79 holds as a holder that rose >= 0.5 m/s from its 1-s low at >= 0.8 m/s2 over >= 0.25 s is measured
                                            # speeding up at once (~0.35 s after its low instead of ~0.7 s)
export NERO_LC_HOLDER_SETTLE=0.2,0.4,2.0,1,3.0  # a moving car behind in the target lane within max(10 m, 3.0 s x its speed) still slowing (>= 0.2 m/s in
                                                # 0.4 s) holds the approval until its low is in (<= 2.0 s per slowing); then the uptick hold /
                                                # HOLDER_RISE judge a turn-up. The 5th field (3.0) is required: without it the hold reaches 40 m (v7)
export NERO_LC_SETTLE_STAND=1.0    # lane_change (lclate_1220): HOLDER_SETTLE does not hold a car whose braking brings it under the stopped threshold within 1.0 s (its low is a stand no rear check sees; the hold only moved the approval onto its restart)
export NERO_LC_GRADUAL_STAND=10    # lane_change (lclate_1220): a car standing behind in the target lane that was moving within 10 s withholds the gentle shapes like a moving one
export NERO_LC_GIVEUP_DEADEND=1             # (already in the car's code, lclate 11-30, OFF until now) no give-up into a lane with no route to the goal:
                                            # the change waits with its lamp and its waiting stop instead of dropping both for 3 s
# NERO_LC_ABORT_NOW (in the code) stays unset: it never acted in the hover cases (the safety return no longer fitted when it would have).
# --- legfix_1214 (lcperfect LEGMRM-1214: a give-up re-route's second leg waits until the robot is settled on its first-leg lanelet; before,
# it could be set behind the robot -> "forward length is not enough" -> EMERGENCY_STOP). Universe v0.44.2: 2 mission_planner commits
# "Package legfix_1214 (n/2)". /work/ahmed/lcperfect/package/legfix_1214; set run /work/ahmed/repair/READY_TO_INSTALL.md. Unset = the car.
export NERO_MISSION_LEG_ON_LANE=1   # mission_planner: the two-leg re-route's second leg is set only once ego is on its first-leg
                                    # section and >= max(3.0 m, 0.6 s x speed) along its lanelet (2nd/3rd fields; dropped on the
                                    # first leg's last section); the 8 m straight-line test stays when the waypoint lies on no section
# --- busyarm_1214 (lcperfect RC-ROUTE C2 left, 12-09 G08-G11: lefts before U-turns given up on a busy Al-Hussain, then +1.1-3.2 km
# loops). No build: the code is rcroute_1213's universe commit 580c7bf0cb (above, OFF until now). /work/ahmed/lcperfect/package/busyarm_1214;
# set run /work/ahmed/repair/READY_TO_INSTALL.md. Needs NERO_LC_COMMIT_ZONE 3rd field and NERO_LC_BUSY_HOLD > 0 (above). Unset = the car.
export NERO_LC_BUSY_ARM=1                   # a busy target lane seen up to max(v_ego, 2 m/s) x NERO_LC_BUSY_HOLD s of travel BEFORE the busy commit
                                            # zone (NERO_LC_COMMIT_ZONE 3rd field) arms the busy hold too, so a platoon gap at the zone's edge
                                            # no longer drops the zone back to the base 180 m (the change is then asked inside the busy zone at
                                            # the first gap, the car's own rule, instead of into the next platoon near the lane end)

# mainpass_d1 (dgx/mainpass 2026-12-15, captures-1214pm row M2; universe ed908f898 / 683e6b3d5 + debug 6d533a4cc). Each switch unset = the car as before.
export NERO_SOA_SIDE_FIT=2.8                               # static_obstacle_avoidance: #11 12-14 16:57:21 "bad": a side wait (a car pacing in the next lane) keeps its stop no nearer its target than where a shift begun at 2.8 m/s still fits (the field crawled to the module's own stop line, the 0.49 m shift no longer fitted: INSUFFICIENT_LONGITUDINAL_DISTANCE, dead stop at 6.7 m, takeover)
export NERO_LC_ABORT_RESUME=1.0,1.0,1.0                    # lane_change: #15 12-14 17:01:36 "dumb": an abort of a route change ends (Cancel, as NERO_LC_ABORT_ROOM's stalled abort) once it has run >= 1.0 s, the change found during it has been approvable (safety check + every NERO hold) for 1.0 s, and the robot is within 1.0 m of its lane's centre; the new change then waits for its own approval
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

# lcmarks_1221 (nerostation/lcmarks 2026-12-21, Ahmed's 57 hand marks of the 20 Dec lane changes; TASK / ADD1 / ADD2 in
# /work/ahmed/lcfix/marks). Universe branch lcfix/marks off set-1220dp-cp's 916f53dc2, package autoware_behavior_path_lane_change_module
# only. Report: /work/ahmed/lcfix/marks/STATUS.md, PACKAGE.md. NERO_LC_SIGHT and every gap rule for cars behind are unchanged.
# Start check (NERO_LC_DEBUG not needed): [NERO_LC_AHEAD_FAST], [NERO_LC_ACCEL_CLEAN] on, [NERO_LC_LEAN_GENTLE] on + lead 0.04 m,
# [NERO_LC_FACTOR_AFTER] on (and no [NERO_LC_COMMIT_MULTI] line: rule F is off). Rollback: delete these lines = set-1220dp-cp.
export NERO_LC_AHEAD_FAST=1                 # lcmarks rule C: a target-lane car wholly ahead of the robot's nose and faster than it is judged with the prepare-phase RSS while the robot is still in its lane and with the velocity headway at the robot's speed once it leaves; a faster car pulling away no longer holds or cancels the change (16:17:04.7, 17:17:23.6, 17:59:41.2, 13:59:29.8, 14:00:22.1). Cars beside / behind / slower are judged as before. Watch: a released car that then brakes below our speed (stress creepside: Autoware's obstacle stop treats a car at 3 m/s as standing, -2.6 m/s2 for 0.5 s)
export NERO_LC_ACCEL_CLEAN=0,1.0,0.2        # lcmarks bug (ADD1 class 3): NERO_LC_REAR_ACCEL counts a car behind as speeding up only while its reported speeds agree with its own positions (within 1.0 m or 20 % over the fit); a converging new track (0 -> 7.5 m/s while it moves at a steady 6.2) no longer reads as a launch. A real launch is flagged as before (65 of 65 offline)
export NERO_LC_LEAN_GENTLE=0.3,0.5,4.5,1.2,1,0.04  # lcmarks rule L (ADD2): the held lean's outward ramp is a quintic sized for <= 0.3 m/s2 / <= 0.5 m/s3, drawn once where it starts and fixed in the world (its first metres 0.04 m inside the plan's first 8 m), the level at once; giving the lean back for a car is unchanged. Sim 20 km/h, first 2 s of the body: 0.19-0.25 m/s2 / 0.42-0.60 m/s3 (set-1220dp 0.43-0.48 / 0.87-1.12)
# export NERO_LC_COMMIT_MULTI=250           # lcmarks rule F, OFF (built, not shipped): with two or more changes due each change beyond the first adds 250 m to the commit zone (two 430 m, three 730 m), so 18:18:30.6 / 18:18:34.5 (held 420 m before the lane end, target lane empty) would go. It missed the side-room bar: in the m23 sim the first change ends 13 s sooner and the robot then waits longer leaning toward the fast lane, where a car passed at 0.72-0.76 m (LEAN_BOTH's own 0.70 m) against 1.18-1.24 m today. Uncomment to take rule F with that.
export NERO_LC_FACTOR_AFTER=1               # lcmarks bug B8 (output only): an approved change's planning factor names the car that made it unsafe (it said "unsafe []" at every cancel of 12-20)

# lcmarks3_AH (dgx/lcmarks-3 2026-12-21, mac/app-2c's "ABORT_CLOSER -> success race"), on top of set-1221my (universe daf17ca60).
# Universe branch lcfix/marks3-AH-my = daf17ca60 + 1 commit 2de2e2684; package autoware_behavior_path_lane_change_module only
# (interface.cpp: LaneChangeInterface::canTransitSuccessState). Stock reads the change's "finished" test every cycle, also while
# aborting: an abort started near the change's end (ABORT_CLOSER from ~2.8-3.1 m) passed it ~0.5-1 s later, the module exited
# SUCCEEDED (RTC "cannot transit from ABORTING to SUCCEEDED"; on the car once, 12-16 17:39:12.3) and the robot stayed in the target
# lane with the car it turned back for coming on. With the switch an abort ends only by its own exits (Aborted / NeroAbortStalled /
# NeroAbortResume). Every abort decision, brake / stop / MRM rule and gap rule is unchanged. Start check: [NERO_LC_ABORT_HOLDS] on.
# Report: PACKAGE-AH.md (dgx ~/ahmed/dp-data/ns_jobs/lcmarks2). Rollback: delete these lines = set-1221my.
export NERO_LC_ABORT_HOLDS=1                # an abort under way ends only when its return is done (not by the change's "finished" test)

# --- launchcheck_1221 (Ahmed 2026-12-21: "make a plan to ensure all modules get launched in the proper manner"): every Autoware module
# loads, or Auto is refused. Since 11-01 about 1 start in 7 lost a GPU module (CenterPoint, the occupancy grid or camera0's YOLOX:
# cudaErrorDevicesUnavailable right after a kernel "preempt timed out") and the panel still said RUNNING; 12-21 20:59 drove 38 min without
# CenterPoint. Nothing here stops or slows the car (Ahmed: "dont enforce a stop"): a message, and a NEW Auto engage refused by the bridge.
# Needs launcher GUI feature/launch-check (ui.module_check: true) and the bridge's NERO_MODULE_GATE=1 for the engage block + Restart button.
# Rollback: delete these two lines (no rebuild) = the car as before.
export NERO_MODULE_WATCH=1                          # nero_module_watch: every module in config/nero/expected_modules.yaml loaded + alive -> /nero/module_watch/status; launch keeps how each module was started, for the Restart button
export NERO_MODULE_AUTO_RELOAD=1                    # a GPU module refused at start (CUDA busy) is loaded once more, about 3 s after everything else is up
