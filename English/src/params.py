"""
Stewart Platform - single source of truth for all dimensions (mm, deg).
Every change here MUST be logged in REVISIONS.md with the parameter ID.

Search tags: each parameter has a stable ID (P-xxx) so a later AI can grep it.
IDs are never reused. Retired IDs are listed at the bottom.

R008 ARCHITECTURE (D-18): 3 legs, 3-RRSR, 6 DOF.  Each leg:
  base servo (shaft horizontal, tangential t) -> base crank -> ELBOW (2x 688, axis t) -> flat rod
  -> rod top 688 (axis B = t) -> yoke -> 688 in swivel (axis A) -> swivel -> TOP CRANK tip (2x 688, axis n)
  -> top crank -> top servo (shaft = platform normal, ears bolted on the platform top face).
  Passive axes 4 per leg = 12, every one on 688 bearings (6 per leg = 18).
"""
import math

REV = "R022"

# ---------------------------------------------------------------- printer
BED_X = 256.0            # P-001 Bambu Lab P2S build volume X
BED_Y = 256.0            # P-002
BED_Z = 256.0            # P-003
BED_MARGIN = 8.0         # P-004 keep parts this far inside bed edge
FIT_CLEAR = 0.20         # P-005 generic sliding clearance (PLA, 0.4 nozzle)
# PRINT RULE (R003, D-10): every functional round feature (bearing pocket, sleeve, bolt bore, horn
# screw holes) has its axis VERTICAL in the print orientation. Holes that are unavoidably horizontal
# are clamp-only bolt holes and are made as TEARDROPS (no circle, no support).
PRINT_MEMBRANE_T = 0.2   # P-006 UNUSED since R015 (user: no sacrificial membranes, all holes open). Was R012: one-layer sacrificial membrane closing a bed-side recess ceiling that is pierced by
#                          holes (crank / coupon horn recess), so the ceiling bridges wall-to-wall. PRINT STL ONLY - pierce
#                          with a 3 mm drill / screwdriver after printing. Assembly model has no membrane.
LAYER_H = 0.2            # P-007 slicer layer height the print files are checked for
BASE_FROZEN_SIG = None   # P-009 (user retracted the freeze 2026-12-09; set (volume mm3, area mm2, faces) to lock the base again; build.py checks it)
MIN_WEB = 1.6           # P-008 R012: minimum printed web between two cut features (4 lines of 0.4 nozzle)

# ---------------------------------------------------------------- fasteners (M4 everywhere, M3 only into the horn)
M4_CLEAR = 4.4           # P-010 through-hole for M4 (vertical round) - head-side part and bearing sleeves
M4_TAP = 3.65            # P-011 R013 (user): M4 screws DIRECTLY into the printed part, NO NUTS. Receiving hole dia.
#                          Nut-trap parameters below (P-012..P-015, P-179, P-153, P-216) are no longer cut (kept as record)
M4_NUT_AF = 7.0          # P-012 nut across flats
M4_NUT_TRAP = 7.4        # P-013 hex trap across flats (printed)
M4_NUT_H = 3.2           # P-014 nut height
M4_NUT_TRAP_H = 3.6      # P-015
M4_HEAD_D = 7.0          # P-016 socket head dia
M4_HEAD_CB = 7.8         # P-017 counterbore dia
M4_HEAD_H = 4.0          # P-018 head height
M4_HEAD_CB_H = 4.4       # P-019
M4_WASHER_T = 0.8        # P-131
M3_CLEAR = 3.4           # P-133 M3 through-hole (horn screws)
M3_HEAD_CB = 6.2         # P-134 (R013: see HORN_M3_CB)
M3_HEAD_CB_H = 3.2       # P-135 (R013: not used, see HORN_M3_CB)
M3_HEAD_D = 5.5          # P-137 M3 socket head dia (clash dummy)
M3_HEAD_H = 3.0          # P-138
ROD_NUT_DEPTH = 4.4      # P-179 M4 nut trap depth from a part face when the bolt must pass the nut (nut seats at the bottom)

# ---------------------------------------------------------------- 688 bearing
BRG_ID = 8.0             # P-020
BRG_OD = 16.0            # P-021
BRG_W = 5.0              # P-022
BRG_POCKET = 15.95       # P-023 R021 (user: bearings fell out / play): 16.10 -> 15.95 + snap lip. Pick the value on the R021 coupon
BRG_SNAP_D = 15.7        # P-286 R021 snap lip at the pocket mouth (keeps the outer race in)
BRG_SINK_LIP = 0.3       # P-295 R022 height of the snap lip + lead-in behind the seated bearing
BRG_MOUTH_D = 16.4       # P-287 R021 lead-in chamfer dia at the pocket mouth
BRG_FLOOR_T = 1.2        # P-293 R022 (user: parts could just pull off the bearings): solid wall between the mating face and
#                          the outer race (hole BRG_LIP_D). Bearing goes in from the FAR face, so the wall positively stops pull-off.
PIN_COLLAR = (14.0, 0.6)  # P-294 R022 collar at the pin foot: limits the pocket part's float to BRG_FLANGE_T - 0.6 = 0.4
#                          (P-288 BRG_SINK retired)
PIN_D = 8.05             # P-289 R021 pin journal dia inside the 688 inner race (integral pins and the separate pin)
PIN_L = 4.8              # P-290 R021 journal length (< BRG_W: the washer clamps the inner race against the shoulder)
PIN_ID = 4.0             # P-291 R021 bore of the separate pin (M4 passes without play; old sleeve 4.4 = 0.4 play)
B_BOSS_R = 10.5          # P-292 R021 yoke round boss around the B bearing pocket
BRG_SLEEVE_OD = 7.95     # P-024 printed sleeve OD inside inner race
BRG_SLEEVE_ID = M4_CLEAR # P-025
BRG_SHOULDER_D = 10.5    # P-026 sleeve flange dia (touches inner race only, < 12.5)
BRG_FLANGE_T = 1.0       # P-136 sleeve flange thickness (= gap between bearing face and next part)
BRG_LIP_D = 12.0         # P-080 hole behind every bearing pocket (washer / head access)

# ---------------------------------------------------------------- MG996R
# R013: MEASURED from the user's MG996R original STEP mesh (Dual_6-DOF_Robot_arm/.../gpt_r6/meshes/link0_servo.stl)
SRV_L = 40.2             # P-030 body length (shaft-offset direction)            (R012 40.7 datasheet)
SRV_W = 20.0             # P-031 body width                                     (19.7)
SRV_H_EAR = 30.2         # P-032 body bottom -> underside of mounting ear        (26.6 assumed)
SRV_EAR_T = 2.5          # P-033 ear thickness (STEP 2.5)
SRV_H_CASE = 40.2        # P-034 body bottom -> top of case (without spline)     (37.0 assumed)
SRV_EAR_SPAN = 54.2      # P-036 ear tip to ear tip                              (54.5)
SRV_GUSSET = (1.0, 2.0)  # P-042 R013 (user): rib on the SHAFT side of each ear, centred: width, height at the body end
#                          (triangle ear tip -> body end). Top servo: that face sits on the platform -> needs a groove
SRV_GUSSET_GROOVE = (0.4, 0.4)   # P-043 groove clearance around the rib: sideways, depth
SRV_MESH = "Dual_6-DOF_Robot_arm/robot_dual_gui_go/robot_dual_gui/models/gpt_r6/meshes/link0_servo.stl"   # P-044
#                          user's MG996R original-STEP mesh (m; shaft = +z at x=y=0, case top z 48.6 mm, body to -x)
SRV_MESH_CASE_TOP = 48.6  # P-045 case top in that mesh (mm)
SRV_HOLE_PITCH_L = 49.5  # P-037 hole centre distance along length
SRV_HOLE_PITCH_W = 10.0  # P-038 hole centre distance across width
SRV_SHAFT_OFF = 10.0     # P-039 shaft centre from near body end (along L)
SRV_CUT_CLEAR = 0.5      # P-041 clearance around body in bracket window

# ---------------------------------------------------------------- servo horn (user: PCD 14, M3 tapped)  VERIFY
HORN_PCD = 14.0          # P-140 bolt circle (user given)
HORN_HOLES = 4           # P-141 number of M3 tapped holes on PCD (ASSUMED 4 @ 90 deg)
HORN_HOLE_ANG0 = 0.0     # P-142 first hole angle from crank arm direction (R005: holes at 0/90/180/270, on the arm axis)
# R013: horn + crank coupling MEASURED from the user's working arm (gpt_r6 link1_horn.stl / link1_printed.stl)
HORN_OD = 19.8           # P-143 horn disc outer dia (STEP)
HORN_T = 3.0             # P-149 horn disc thickness (STEP; M3 tapped through)
HORN_TOP_ABOVE_CASE = 5.4  # P-144 horn top face above servo case top (STEP; was 8.0 assumed)
HORN_SPLINE_ABOVE = 0.9  # P-157 spline end above the horn top face (STEP)
HORN_RECESS_D = 20.4     # P-145 horn centring recess in the crank (arm part: 20.2..20.4)
HORN_RECESS_H = 1.2      # P-146 (arm part: 1.2)
HORN_SCREW_ACCESS_D = 3.2  # P-147 crank centre hole = M3 centre screw through the crank into the spline (user, arm part)
HORN_PLATE_T = 5.0       # P-148 crank horn coupling thickness = horn top face -> crank hub top (user, arm part)
HORN_CENTER_CB = (7.8, 3.0)   # P-158 UNUSED since R014 (user: centre = plain 3.2 THROUGH hole, no counterbore; head sits on the hub top)
HORN_M3_CB = (6.2, 3.0)       # P-159 M3 x4 head counterbores dia, depth (arm part: head seat 2 mm above the horn)
HORN_SPLINE_RELIEF = (6.4, 1.4)   # P-166 spline relief above the horn top face dia, depth (arm part)

# ---------------------------------------------------------------- kinematics (R008, 3-RRSR)
# World: Z up, base plate top surface = Z 0. Leg i at angle LEG_ANG0 + 120*i; r = radial, t = z x r (tangential).
LEG_ANG0 = 90.0          # P-200 angle of leg 0
RB = 100.0               # P-201 base servo shaft axis: radial position (in the leg/rod plane)
RP = 75.0                # P-203 top servo shaft axis: radial position in the platform
CRANK_A = 35.0           # P-204 crank length shaft -> tip bearing axis (base and top cranks are the SAME part)
ROD_L = 130.0            # P-206 rod: elbow axis -> rod top bearing axis
SHAFT_Z = 48.0           # P-056 base servo shaft height above base top surface (Z=0)
SERVO_LIMIT = 70.0       # P-057 usable servo angle +/- from home (deg)
A_LIMIT = 40.0           # P-208 S-joint: allowed yoke rotation about A (deg)
GIMBAL_MIN = 0.5         # P-209 S-joint: |B x n| must stay above this (gimbal lock margin)

# ---------------------------------------------------------------- S joint (upper) : top crank 688 (n) -> swivel -> 688 (A) -> yoke -> rod 688 (B)
UJ_BACK = 15.0           # P-060 S-joint centre -> outer face of the swivel bearing housing (along A)
YK_T = 10.0              # P-150 yoke plate thickness (along B)
YK_HALF_H = 8.0          # P-151 yoke plate half height
YK_X_END = 8.0           # P-152 yoke plate end beyond the B axis
YK_NUT_X = -9.5          # P-153 centre of the A-bolt nut slot (X)
ROD_T = 8.0              # P-071 rod plate thickness (along t)
ROD_W = 16.0             # P-240 rod body width at the elbow (R009: 12 -> 16, out-of-plane bending is max here)
ROD_W_TOP = 12.0         # P-242 rod body width at the top bearing (tapered; moment -> 0 at the S joint, clears the swivel)
ROD_LUG_R = 8.5          # P-069 rod bottom (elbow, clamp) end radius
ROD_TOP_LUG_R = 9.0      # P-210 rod top end radius (R021: 12 -> 9, carries a printed pin, no pocket)
ROD_B_OFF = YK_T / 2 + BRG_FLANGE_T + ROD_T / 2   # P-202 (derived 10) rod mid-plane -> S-joint centre along B (S centre on the -t side)
SW_DROP = 26.0           # P-222 S-joint centre -> top crank outer (bearing) face, along n (R009: 30 -> 26, shorter lever on the top servo shaft; M4x20 still passes the hub nut)
SW_HUB_HALF = 8.0        # P-161 swivel hub half width (square, no round outer surface)
SW_HUB_ZMIN = 15.0       # P-162 hub bottom above joint centre (clears yoke rotation)
SW_SLAB_T = 7.0          # P-163 swivel bearing slab thickness
SW_SLAB_HALF_W = 12.0    # P-164
SW_NUT_ROOF = 3.0        # P-216 material between the swivel nut slot and the hub top (bolt M4x20 must pass the nut)

# ---------------------------------------------------------------- crank (x6: 3 base + 3 top, bolted to the horn)
CR_T = HORN_RECESS_H + HORN_PLATE_T   # P-075 crank plate (hub + arm) thickness (R013: 7.0 -> 6.5 = recess 1.5 + 5)
CR_BOSS_T = 2 * BRG_W    # P-211 tip boss thickness = two 688 back to back (through pocket)
CR_HUB_R = 13.0          # P-076 hub radius around shaft
CR_BOSS_R = 12.0         # P-078 bearing boss radius
CR_ARM_W = 20.0          # P-241 crank arm width (R009: 16 -> 20)
ELB_BACK = BRG_FLANGE_T + ROD_T / 2   # P-217 (derived 5) rod mid-plane -> crank boss outer face, along the shaft

# ---------------------------------------------------------------- base servo mount (x3)
SM_WALL_T = 6.0          # P-095 wall thickness (ears bear on outer face)
SM_WALL_W = 30.0         # P-096 wall width
SM_FLOOR_T = 5.0         # P-097
SM_FLOOR_BACK = 28.0     # P-212 floor reaches this far behind the ear plane (along -u)
SM_FLOOR_FWD = 10.5      # P-213 floor reaches this far in front of the ear plane (along +u)
#                          (R012: 9 -> 10.5, front floor nut traps had a 0.3-0.8 mm outer wall)
SM_RIB_T = 4.0           # P-100 side rib thickness

# ---------------------------------------------------------------- base plate
BASE_D = 234.0           # P-105 base plate diameter (<= bed - 2*margin; R012: 232 -> 234, rim web to the
#                          servo-mount bolt counterbores 0.7 -> 1.7 mm)
BASE_T = 8.0             # P-106 base plate thickness at the servo-mount pads (top surface = Z 0; counterbores 4.4)
BASE_CENTER_HOLE = 50.0  # P-107 cable pass-through (R013: base is a ring, centre fully open - not used)
# R013 lightening: base = RING (the servo mounts sit at r 86..117, the disc inside carried nothing) + 3 full-thickness
# pads under the servo-mount floors, clipped to the BASE_D envelope. Table holes move onto the ring.
BASE_RING_R = (90.0, 110.0)   # P-267 ring inner / outer radius
BASE_RING_T = 3.0        # P-268 skin (bottom, on the table). R013 (user: "it will bend"): the ring, spokes and hub are
#                          BASE_T deep U-channels = skin + full-height rim ribs + radial ribs, pockets open UP (no bridges)
BASE_PAD_MARGIN = 4.0    # P-269 pad = servo-mount floor + this margin (counterbore web >= 4 mm); pads are solid BASE_T
BASE_RIB_W = 3.0         # P-275 base rib width
BASE_RADIAL_RIBS = 24    # P-276 radial ribs across the ring channel (every 15 deg)
BASE_SPOKE_W = 14.0      # P-277 3 spokes pad -> hub along the leg directions (in-plane + twist stiffness)
BASE_HUB_R = (22.0, 34.0)     # P-278 hub ring (centre stays open for cables)

# ---------------------------------------------------------------- platform (carries the 3 top servos)
PL_T = 8.0               # P-110 platform envelope thickness (full only at servo frames / bosses / rims / ribs, R013)
# R013 (user): thick only where needed, thin skin + ribs elsewhere. Pockets open on the underside; platform and deck
# are printed with the pocket side UP (no bridges).
PL_HEAD_GROOVE = (5.5, 2.0)   # P-279 R013: underside groove around each top servo shaft on the crank-tip circle
SM_CABLE_R = 1.5          # P-284 R019 (user): top corner radius of the cable hole (keeps it off the ear bolt holes)
SM_CABLE_CH = 1.0         # P-285 R019 (user): lead-in chamfer of the cable hole on the ear face
SM_CABLE_HOLE_TOP = 3.5    # P-283 R017 (user): cable hole is CLOSED; its top edge above the servo top face (grommet protrudes 6 + 1 clearance). Wall top is ~11.4 above -> ~4.4 mm bridge
SM_CABLE_SLOT_W = 6.8     # P-282 R016 (user): cable slot through the servo-mount wall above the window (open to the wall top). The MG996R cable grommet (mesh: 6.0 wide, 8 tall, 6 long, on the shaft-side end face) has to pass the wall while the servo is pushed in from the ear side: +/-0.4 clearance
SM_WINDOW_RELIEF_R = 1.5   # P-281 R014 dog-bone relief radius at the servo-mount window corners (servo corners are sharp: a fillet would hit them)
# P-280 R014 (user): rounds + fillets everywhere except contact faces, sized to the part: (convex round r, concave fillet r).
# Not applied: hole / bearing / horn seats, the face on the bed, declared contact faces. Sleeves = turned look-alikes, sharp.
FILLET = {"crank": (1.5, 3.0), "yoke": (1.0, 2.0), "rod": (1.0, 3.0), "swivel": (1.0, 2.5), "servo_mount": (1.0, 3.0),
          "base_plate": (1.0, 2.0), "platform": (0.8, 1.5), "deck": (0.8, 1.5), "test_coupon": (1.0, 2.0)}
#                          (half width, depth): the top-crank M4 head + washer sweep there (measured horn is 2.6 lower)
PL_SKIN = 2.5           # P-271 platform skin (top side; ear seats and post seats stay full PL_T)
RIB_W = 2.4              # P-272 rib width (6 lines of 0.4)
RIB_BORDER = 6.0         # P-273 full-thickness border around servo windows / ear holes
DECK_SKIN = 2.0          # P-274 deck skin (payload face); grid tap bosses + grid-line ribs full DECK_T
PL_D = 200.0             # P-111 platform diameter
PL_CENTER_HOLE = 40.0    # P-218 cable pass-through (top servo cables go down the middle)
PL_WIN_D = 34.0          # P-257 platform lightening windows (x3, between the legs) dia (R010)
PL_WIN_R = 44.0          # P-258 ... centre radius
PL_WIN2 = (22.0, 70.0, 30.0)   # P-265 platform windows x6: dia, radius, +/- angle from each leg (R010)
BASE_TABLE_HOLE_R = 100.0  # P-266 3 table-mount holes between the legs (R013: 108 -> 100, on the ring centre line)

# ---------------------------------------------------------------- payload deck (R010): one part = plate + 3 posts, above the top servos
DECK_GAP = 38.0          # P-250 platform top -> deck underside (R013: measured servo stands 30.2 -> 7.8 clear for the cable exit; was 35)
DECK_T = 6.0             # P-251 deck envelope thickness (R013: skin DECK_SKIN + ribs; tap bosses full 6 = thread 6 mm)
DECK_WIN = ((26.0, 73.0, 0.0), (18.0, 75.0, 30.0), (18.0, 75.0, -30.0))   # P-270 R013 deck windows outside the grid:
#                          (dia, radius, angle from each leg) x3 legs; posts are at leg + 60
DECK_D = 180.0           # P-252 deck diameter
DECK_POST_R = 78.0       # P-253 post circle radius (posts between the legs, LEG_ANG0 + 60 + 120 k)
DECK_POST_D = 16.0       # P-254 post diameter (M4 from under the platform into a side nut slot in the post foot)
DECK_GRID = 25.0         # P-255 payload M4 grid pitch (nut traps on the deck underside)
DECK_GRID_R = 62.0       # P-256 grid limited to this radius
DECK_HOLE = 30.0         # P-259 deck centre hole (payload cables)
DECK_MASS_KG = 0.20      # P-260 deck mass used in the strength check = max(this, CAD mass)  (user: "structure ~200 g")

# ---------------------------------------------------------------- lightening (R010)
# P-261 BASE_WIN_A, P-262 BASE_WIN_B: retired R013 (base is a ring)
ROD_SLOT_W = 6.0         # P-263 rod body slot width (through the thickness, rounded ends)
ROD_SLOT_Z = (32.0, 104.0)  # P-264 rod slot from / to (rod frame Z; max bending is at the elbow, so it starts above it)


def leg_axes(i):
    """unit radial r, tangential t of leg i (world == platform frame at home)."""
    a = math.radians(LEG_ANG0 + 120.0 * i)
    return (math.cos(a), math.sin(a), 0.0), (-math.sin(a), math.cos(a), 0.0)


# ---------------------------------------------------------------- design loads & allowables (R009, D-22)  ASSUMED - user to confirm
PAYLOAD_KG = 0.5         # P-300 design payload (kg) on the platform
PAYLOAD_H = 30.0         # P-301 payload centre of mass above the DECK top (R010; was: above the platform top) (mm)
DYN_VERT = 1.5           # P-302 vertical load factor for the PEAK case (gravity x 1.5 = bumps / accelerations)
DYN_LAT = 0.3            # P-303 lateral acceleration for the PEAK case (g), applied in 12 directions
SRV_STALL_NM = 1.08      # P-304 MG996R stall torque @6 V (11 kgf.cm, datasheet)
SRV_CONT_FRAC = 0.30     # P-305 continuous (static hold, 1 g) limit = 30 % of stall
SRV_PEAK_FRAC = 0.60     # P-306 peak (dynamic case) limit = 60 % of stall
SRV_SHAFT_M_NM = 0.40    # P-307 allowed bending moment on the servo output shaft at the horn (ASSUMED, not in datasheet)
SRV_SHAFT_F_N = 50.0     # P-308 allowed radial force on the servo output shaft (ASSUMED; MG996R has a dual ball bearing output)
SRV_SHAFT_K = 0.40       # P-309 servo output-shaft tilt stiffness, N.m per degree (ASSUMED: the allowed moment is reached at 1 deg of shaft/case tilt)
OR_PLAY = 0.03           # P-239 outboard radial play (journal 7.95 in the 8.00 inner race + 688 internal clearance), mm
PLA_UTS = 40.0           # P-310 printed PLA tensile strength in the layer plane (MPa, conservative)
PLA_E = 2500.0           # P-311 printed PLA modulus (MPa)
SF_PLA = 3.0             # P-312 required safety factor PLA (static strength + creep/fatigue margin)
BRG_C0 = 590.0           # P-320 688-2RS static load rating (N)
BRG_PITCH_D = 12.0       # P-321 688 ball pitch diameter (mm) - for the moment-on-single-bearing estimate
SF_BRG = 2.0             # P-322 required static safety factor on 688

# R003: P-035 SRV_H_SPLINE, P-040 SRV_SPLINE_D (horn now defines stack), P-061..P-068 old clevis yoke,
#       P-077 CR_HUB_EXTRA, P-081..P-090 printed spline + pinch clamp + M3 stock screw,
#       P-112..P-115 platform tab, P-120..P-126 rod spin joint, P-011 M4_TAP (REINSTATED R013 = 3.65, user)
# R006: P-130 M4_PIVOT (bolt-as-hinge bore) -> replaced by P-170..P-174 pivot sleeve
# R008 (3-leg 3-RRSR, no pivots left): P-050 RB(6-leg), P-051 BASE_PAIR_HALF, P-052 RP(6-leg), P-053 PLAT_PAIR_HALF,
#       P-054 CRANK_A=28, P-055 ROD_S, P-058 UJ_LIMIT, P-059 CRANK_DIR, P-098/P-099 SM_FLOOR_U_IN/OUT,
#       P-132 M4_NYLOC_H, P-154 ROD_OFFSET, P-155 ROD_BOW, P-156 ROD_BOW_Z, P-160 SW_DROP(platform),
#       P-170..P-178 pivot sleeve / washers / PIN_BOLT_L
# R009: P-070 ROD_W=12 (-> P-240), P-079 CR_ARM_W=16 (-> P-241), P-215 SW_DROP=30 (-> P-222)
