// =====================================================================
//  Ariadna V2 — inter-processor link protocol
//
//  ONE definition of the wire format, shared by all four programs:
//
//      Master MCU      (Raspberry Pi Pico 2 W)
//      Position MCU    (XIAO RP2350)
//      Navigation MCU  (XIAO RP2350)
//      Ground Station  (Raspberry Pi Pico 2)
//
//  This header has NO Arduino dependency on purpose. It compiles for the
//  host, which is what lets ../../test/link_test.cpp verify the codec on a
//  workstation instead of on the pad — the same discipline the guidance
//  module already follows.
//
//  Each sketch carries its own copy of this header in its folder (the
//  Arduino builder compiles a sketch from a copy of its folder, so a
//  "../common/" include does not resolve). This file is the original;
//  `cd ../../test && make sync` checks the copies, `make sync-fix`
//  refreshes them.
//
//  ---------------------------------------------------------------------
//  FRAME FORMAT
//  ---------------------------------------------------------------------
//      offset  size  field
//      0       1     SYNC0  0xA5
//      1       1     SYNC1  0x1D
//      2       1     TYPE   ariadna_pkt_t
//      3       1     LEN    payload length, 0..ARIADNA_PAYLOAD_MAX
//      4       LEN   payload
//      4+LEN   2     CRC-16/CCITT-FALSE over bytes 2..3+LEN, little-endian
//
//  The CRC covers TYPE and LEN as well as the payload, so a corrupted
//  length byte cannot make the receiver accept a mis-sized frame.
//
//  The CRC routine is bit-identical to the one already flying in
//  Daidalos_Landing_Guidance.ino. There is exactly one CRC in this system.
//
//  ---------------------------------------------------------------------
//  STRUCT LAYOUT RULES — read before adding a field
//  ---------------------------------------------------------------------
//  Every inter-MCU struct below is laid out 4-byte fields first, then
//  2-byte, then 1-byte, and explicitly padded to a multiple of 4. That
//  makes the packed layout identical to the natural layout, so:
//
//    * no #pragma pack is needed and no member is ever misaligned;
//    * both ends are little-endian ARM, so a memcpy of the struct IS the
//      wire format — no per-field serialisation to get out of sync;
//    * static_assert catches the day someone inserts a field in the middle
//      and forgets the padding.
//
//  The single exception is ariadna_tlm_t, the LoRa downlink packet, which
//  is packed to 46 bytes because radio airtime is the scarce resource
//  there. Its members are still individually aligned; only the tail
//  padding is removed.
// =====================================================================
#ifndef ARIADNA_LINK_H
#define ARIADNA_LINK_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
#define ARIADNA_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define ARIADNA_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

// ---------------------------------------------------------------------
//  Link speeds
//
//  The inter-MCU links run at 921600, not 115200. They are 20 mm PCB
//  traces, so the higher rate is free, and it keeps the 200 Hz actuator
//  stream and the 240 Hz navigation stream each under a quarter of the
//  link. At 115200 the same traffic sits well past 100 % and the link is
//  simply not able to carry it. Change this line to drop back.
//
//  WHY IT WENT UP FROM 460800. ariadna_nav_state_t grew from 52 to 88
//  bytes when it started carrying the attitude quaternion, local position
//  and world-frame acceleration. At 460800 that is 49 % of the link at
//  240 Hz, in each direction, and it crosses two links — enough that one
//  burst of status traffic starts delaying a control packet. Doubling the
//  rate puts it back at 24 %, which is where the design wants it. The
//  RP2350's UART divisor reaches 921600 exactly at the default 150 MHz
//  clock, so nothing is being asked for that the hardware has to round.
//
//  ../../test/link_test.cpp prints the resulting utilisation and fails
//  past half the link, so a future field that does not fit shows up on a
//  workstation rather than as jitter on the pad.
//
//  The ground-station USB link stays at 115200 to match the existing
//  Python tooling.
// ---------------------------------------------------------------------
#define ARIADNA_MCU_BAUD    921600UL

// Ground station -> laptop. This one is a real rate on a real link and
// ground_visualizer.py must open the port at the same number.
#define ARIADNA_GS_USB_BAUD 115200UL

// The three flight boards' debug consoles, all on native USB CDC.
//
// 115200, to match every other serial tool in this project — but note that
// on the RP2350 the number is cosmetic. `Serial` is USB CDC, not a UART, so
// the argument to Serial.begin() is ignored and the link runs at USB full
// speed regardless of what either end asks for. Changing it will not make a
// console faster and will not break one that is set differently.
//
// It is kept separate from ARIADNA_GS_USB_BAUD because they mean different
// things: that one is a constraint, this one is a convention.
#define ARIADNA_CONSOLE_BAUD 115200UL

// One version number for the whole flight software, reported by every
// board in its status packet and shown by the diagnostic GUI. Three boards
// showing three different numbers is a mixed flash, and a mixed flash is
// the first thing to rule out when something makes no sense.
//   major * 100 + minor
#define ARIADNA_FW_VERSION   341   // 3.41: the servo linkages are computed, not assumed: fin 1.90:1 (was 1:1), TVC outer ring 1.72:1, motor on the ring 1.86:1 (both were 2:1), common/ariadna_linkage.h; srv.*_us_per_deg are per degree of SERVO, srv.tvc_outer (id 248), layout 12. 3.40: the fins pitch the vehicle over before the apogee (guidance 2.50, fin.apo_tilt_deg, fin.apo_vz) and lean it towards the pad (nav.home_*), ids 242..246, layout 11; the clamp shuts at the touchdown and stays shut; the motor table check no longer assumes the old curve. 3.39: on-board wind observer in the free fall (guidance 2.40, fin.wind_obs, id 241, layout 10); clamp held shut after touchdown until burnout + 3 s, LANDED needs 1 s at rest and no longer parks the clamp open; COMMIT reply matched by seq; LoRa DISARM leaves ARMED; dead IMU drops NAV_VALID. 3.38: swinging motor ("tail wags dog"): the TVC gimbal pivot is not at the centre of mass of what it swings, so a fast nozzle move kicks the airframe the other way (K = J_p + S L); guidance 2.30 pre-filters the nozzle command at gim.wf_ratio x sqrt(T L / K) (capped gim.wf_max_rads), optional momentum-consistent feedback (gim.comp, off), parameters gim.* ids 232..240, layout 9, 248 ids; docs/TVC_GIMBAL_REAKCE.md. 3.37: landing legs deployed by a SERVO on the Master's PCA9685 (srv.ch_legs, default channel 13, srv.legs_stow_us / srv.legs_deploy_us, parameter layout 8), requested with ARIADNA_ACT_LEGS_OPEN like the aerocover; PYRO 3 is a spare the sequencer never fires; seq.legs_pulse_s (id 3) retired. 3.36: launch safety + physics audit: a countdown needs the vehicle ARMED (Master refuses / aborts it otherwise, Rampa refuses COUNTDOWN/COMMIT without ARIADNA_RK_ARMED); uplink dedup keyed on seq+cmd+target (a restarted ground station could get a new command dropped yet ACKed); PREPARE carries the Rampa igniter channel in `target`; barometric altitude scaled by the pad air temperature (was ISA 15 C, 5 %/15 K); UWB tag pad height ties the UWB height to the barometer zero. 3.35: in-flight vibration spectrum 0.5-500 Hz (Position MCU core 1, IMU 2 kHz via a Voltino driver sample tap, ARIADNA_PKT_VIB, 96 B log records + USB "V" line, tools/daidalos_log.py --vib-plot). 3.34: Bidirectional time-synced LoRa uplink (10 s + T-1 s final abort RX windows, <= 5 ms sync), Rampa umbilical I2C protocol + pre-liftoff detach, GPS UTC sync, Anchor D3 RGB & GS active-HIGH buttons. 3.33: UWB 34 B fast I2C frame (0.79 ms), Position MCU I2C sensor staggering (Core 0 WCET ~30 %), 2 Hz per-anchor UWB health diagnostics (ARIADNA_PKT_UWB_DIAG / USB "U" line). 3.32: Hardware-in-the-Loop (HIL) simulation mode (USB synthetic sensor injection into Position MCU, Master HIL command + 50 Hz H telemetry, Navigation ARIADNA_MST_PYRO_INHIBIT). 3.31: buzzer start-up tune and OK / FAIL verdict after the vehicle has finished its own start-up ("su" in the Master M line). 3.30: battery: current/voltage averaged from the 200 Hz ADC, air temperature every 30 s, the health corrects itself (batt.learn, layout 7). 3.29: battery state of charge and run time to 20 % (common/ariadna_batt.h, parameters batt.*, layout 6, "bat" in the Master M line). 3.28: servo channel map and per-servo pulse limits are parameters (srv.ch_*, srv.*_min_us/_max_us, layout 5, 232 ids), default map TVC 5/6, clamp 7, cover 8, fins 9-12. 3.27: gyro zero offset saved as parameters (imu.gyr_off_*), fallback when the boot calibration was disturbed; raw IMU packet carries the offset. 3.26: attitude filter polled every loop pass (was aliasing to 120 Hz), 240 Hz epochs. 3.25: IMU calibration + pad position as parameters, servo connection check. 3.24: TriSense mounted -Y = nose (thrust +Y), raw IMU stream for the GUI. 3.23: TF-Luna via TFLuna_I2C 1.1.0. 3.22: RBF polarity as wired. 3.21: UART RX buffer + link polled every pass, IMU FIFO no longer stolen, provisional pad ref, baro in burn, TF-Luna fresh frames

// ---------------------------------------------------------------------
//  Framing constants
// ---------------------------------------------------------------------
#define ARIADNA_SYNC0        0xA5
#define ARIADNA_SYNC1        0x1D
#define ARIADNA_HDR_LEN      4
#define ARIADNA_CRC_LEN      2
#define ARIADNA_PAYLOAD_MAX  96
#define ARIADNA_FRAME_MAX    (ARIADNA_HDR_LEN + ARIADNA_PAYLOAD_MAX + ARIADNA_CRC_LEN)

// ---------------------------------------------------------------------
//  Packet types
//
//  Numbered explicitly and never reused: a stale binary talking to a new
//  one must fail the type check, not silently misinterpret a payload.
// ---------------------------------------------------------------------
typedef enum {
    ARIADNA_PKT_NONE         = 0x00,
    ARIADNA_PKT_NAV_STATE    = 0x10,  // Position -> Master -> Navigation
    ARIADNA_PKT_POS_STATUS   = 0x11,  // Position -> Master
    ARIADNA_PKT_RAW_IMU      = 0x12,  // Position -> Master, only on request (diagnostics)
    ARIADNA_PKT_UWB_DIAG     = 0x13,  // Position -> Master, 2 Hz per-anchor UWB health
    ARIADNA_PKT_GPS_TIME     = 0x14,  // Position -> Master, 1 Hz GPS UTC time sync
    ARIADNA_PKT_VIB          = 0x15,  // Position -> Master, ~2 Hz vibration spectrum (2 parts)
    ARIADNA_PKT_ACTUATOR     = 0x20,  // Navigation -> Master
    ARIADNA_PKT_NAV_STATUS   = 0x21,  // Navigation -> Master
    ARIADNA_PKT_RAMPA_STATUS = 0x22,  // Navigation -> Master (forwarded from Rampa I2CN)
    ARIADNA_PKT_MASTER_STATE = 0x30,  // Master -> Position, Navigation
    ARIADNA_PKT_CMD          = 0x31,  // Master -> Position, Navigation
    ARIADNA_PKT_PARAM        = 0x32,  // Master -> Position, Navigation (ground only)
    ARIADNA_PKT_RAMPA_CMD    = 0x33,  // Master -> Navigation (forwarded to Rampa I2CN)
    ARIADNA_PKT_TELEMETRY    = 0x40,  // Master -> LoRa -> Ground Station -> PC
    ARIADNA_PKT_GS_SYNC      = 0x41,  // Master -> LoRa -> Ground Station -> PC (sync/Rampa/ACK)
    ARIADNA_PKT_HIL_IN       = 0x50   // PC -> Position MCU (USB CDC HIL sensor frame)
} ariadna_pkt_t;

// ---------------------------------------------------------------------
//  Coordinate and sign conventions
//
//  These are the conventions the guidance module was verified against.
//  Getting one backwards turns the attitude loop into positive feedback,
//  so they are stated once, here, and every program refers to this block.
//
//  Pad-local ENU frame, origin at the pad, fixed at arming:
//      +x  East
//      +y  North
//      +z  Up
//
//  px/py/pz  metres from the pad in that frame. pz is height above the
//            pad and is what used to travel as the scalar `h`; the
//            horizontal pair is new, and comes from the GPS-aided
//            navigation filter rather than from dead reckoning.
//  vx/vy/vz  m/s in the same frame. vz is POSITIVE up, so it is NEGATIVE
//            for the whole descent. The guidance module uses that sign.
//  ax/ay/az  m/s^2 in the same frame, with GRAVITY REMOVED and the
//            filter's estimated accelerometer bias removed. This is the
//            specific force the vehicle is actually being accelerated by,
//            not what the accelerometer read.
//
//  All three vectors are expressed in ONE frame on purpose. Anything that
//  needs to differentiate or integrate between them — the link-gap dead
//  reckoner on the Navigation MCU, most obviously — can then do it
//  without a rotation, and a rotation not performed is a rotation that
//  cannot be performed with the wrong sign.
//
//  ---------------------------------------------------------------------
//  ATTITUDE TRAVELS TWICE, AND THAT IS DELIBERATE
//  ---------------------------------------------------------------------
//  qw/qx/qy/qz is the body-to-pad rotation quaternion, normalised, scalar
//  part first. It is the complete attitude: no wrap-around, no gimbal
//  lock, and — unlike the Euler triple in the status packet — usable at
//  the vertical, which is exactly where this vehicle spends its flight.
//
//  ux/uy/uz is the THRUST-AXIS UNIT VECTOR in pad-ENU, which is just
//  q applied to the body thrust axis. It is redundant with q, and it is
//  carried anyway because it is what the control path consumes: the
//  guidance tilt is the angle between u and vertical, so the Navigation
//  MCU gets it with a dot product instead of a quaternion rotation in the
//  200 Hz loop. Twelve bytes to keep the control path free of a rotation
//  it would otherwise repeat every tick.
//
//  If they ever disagree, u is the one the flight control law used and q
//  is the one the log and the navball show. The Position MCU derives both
//  from the same quaternion in the same step, so they cannot drift.
//
//  u is the direction the LANDING MOTOR accelerates the vehicle, i.e. the
//  vehicle's long axis pointing away from that motor's nozzle. On Daidalos
//  the landing motor lives under the nose cone and fires downward during
//  the nose-first descent, so:
//
//    * standing on the pad, nose up      -> u = (0, 0, -1)
//    * nose-first descent, perfect       -> u = (0, 0, +1)
//    * descending, leaning downrange     -> u tilts away from +z
//
//  Defined this way, u IS dg_nav_t.b: the guidance module consumes it
//  directly, with no rotation, no angle extraction and no sign gymnastics
//  at the Navigation MCU. u = (0, 0, 1) means "thrust straight up", which
//  is the attitude the landing burn wants.
//
//  Carrying a unit vector rather than angles is deliberate and matches the
//  guidance module's own philosophy ("the thrust direction is carried as a
//  NORMALISED VECTOR, never as an angle"). It removes a trig pair from the
//  sender, it has no wrap-around discontinuity, it is usable at the
//  vertical where an Euler yaw is singular — and it saves the Navigation
//  MCU the two sinf/cosf calls an angle would cost every tick, which is
//  more than the whole second gimbal axis costs.
//
//  wx / wy / wz are angular rates in rad/s, taken STRAIGHT FROM THE GYRO
//  and then ROTATED into pad-ENU by the fused attitude. Rotating is not
//  differentiating: the numbers are still the gyro's own measurements,
//  just expressed in the frame the Navigation MCU plans in, which saves it
//  from having to carry a second attitude representation.
//
//  Never differentiate the fused attitude to obtain these. In the guidance
//  simulation that one substitution drops the landing rate from 75.6 % to
//  1.3 %, because differentiated estimator noise saturates the TVC servos.
//  It is worse in 3-D than in the plane: the noise enters both gimbal
//  channels independently and the attitude gate is on the total tilt.
//
//  The component of w along u is the ROLL RATE. Send it anyway; the
//  guidance projects it out, because a two-axis gimbal cannot produce a
//  torque about the body axis and feeding one in asks for something
//  impossible.
//
//  roll / pitch / yaw are carried too, in degrees, but ONLY for telemetry
//  and the ground-station navball. No control law reads them.
// ---------------------------------------------------------------------

// --- ariadna_nav_state_t.flags ---------------------------------------
#define ARIADNA_NAV_VALID      (1u << 0)   // full solution usable for control
#define ARIADNA_NAV_BARO_OK    (1u << 1)
#define ARIADNA_NAV_IMU_OK     (1u << 2)
#define ARIADNA_NAV_MAG_OK     (1u << 3)
#define ARIADNA_NAV_GPS_FIX    (1u << 4)
#define ARIADNA_NAV_PAD_REF    (1u << 5)   // pad altitude reference captured
#define ARIADNA_NAV_UWB_OK     (1u << 6)   // DWM1000 ranging alive: >=1 fresh anchor
#define ARIADNA_NAV_LIDAR_OK   (1u << 7)   // TF Luna range accepted: pz is lidar referenced
#define ARIADNA_NAV_ACC_SAT    (1u << 8)   // accelerometer clipped this cycle
#define ARIADNA_NAV_DEADRECK   (1u << 9)   // extrapolated, not measured
#define ARIADNA_NAV_POS_ORIGIN (1u << 10)  // horizontal origin set: px/py mean m from the pad
#define ARIADNA_NAV_GPS_AIDED  (1u << 11)  // a GPS fix was accepted recently
#define ARIADNA_NAV_ZUPT       (1u << 12)  // zero-velocity update active (pre-launch only)
// A UWB position fix was ACCEPTED by the filter recently. Distinct from
// ARIADNA_NAV_UWB_OK, which only says the radio is producing ranges: a
// constellation can be alive and still be gated out, and the difference
// between those two states is exactly what the pad crew needs to see.
#define ARIADNA_NAV_UWB_AIDED  (1u << 13)

/**
 * Navigation state estimate. The most important packet in the system:
 * every control decision on the Navigation MCU is taken from this.
 *
 * Path: Position MCU -> Master (routed, unmodified) -> Navigation MCU.
 * Emitted on the estimator's own schedule, not on a timer — see
 * ARIADNA_NAV_STATE_HZ.
 *
 * ---------------------------------------------------------------------
 * THIS PACKET CARRIES ONLY WHAT A CONTROL LOOP CONSUMES
 * ---------------------------------------------------------------------
 * Attitude in degrees, latitude, longitude, GPS altitude and temperature
 * used to live here. They were moved to ariadna_pos_status_t, which goes
 * to the Master at 20 Hz and which the Navigation MCU ignores.
 *
 * The reason is arithmetic. This packet is the highest-rate thing on the
 * link, and it crosses the link TWICE — Position to Master, then Master to
 * Navigation. Every field here is paid for 240 times a second, twice.
 *
 * The 52-byte version of this struct carried a scalar altitude and no
 * quaternion, because the estimator behind it could not produce a
 * horizontal position and had no honest world-frame acceleration to
 * report. It now can, so the packet carries the full state: 88 bytes,
 * 24 % of a 921600 baud link at 240 Hz. See ARIADNA_MCU_BAUD for why that
 * number went up rather than the rate coming down.
 *
 * Before adding a field here, ask whether a control law reads it. If not,
 * it belongs in ariadna_pos_status_t, which goes out at 20 Hz and which
 * the Navigation MCU ignores entirely. Attitude in degrees, latitude,
 * longitude, GPS altitude, temperature and the filter's own accuracy
 * estimates all live there for exactly that reason.
 */
typedef struct {
    uint32_t t_ms;        // Position MCU monotonic clock, ms
    float    px, py, pz;  // m from the pad, pad-ENU. pz is height above pad.
    float    vx, vy, vz;  // m/s, pad-ENU, vz positive up
    float    ax, ay, az;  // m/s^2, pad-ENU, gravity AND estimated bias removed
    float    qw, qx, qy, qz;  // body -> pad rotation quaternion, normalised
    float    ux, uy, uz;  // thrust-axis unit vector, pad-ENU (see conventions)
    float    wx, wy, wz;  // rad/s, RAW GYRO rotated into pad-ENU
    float    accel_mag;   // |a| in g, including gravity. The Navigation MCU
                          // uses this to decide whether the motor lit.
    uint16_t flags;       // ARIADNA_NAV_* bits
    uint8_t  quality;     // 0..255 estimator self-confidence, 255 = best
    uint8_t  _pad;
} ariadna_nav_state_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_nav_state_t) == 88, "nav_state layout changed");

// --- ariadna_actuator_t.flags ----------------------------------------
#define ARIADNA_ACT_VALID      (1u << 0)   // commands are live; else hold
#define ARIADNA_ACT_IGNITE     (1u << 1)   // Navigation has fired its pyro
#define ARIADNA_ACT_FINS_LIVE  (1u << 2)   // fin commands are meaningful; else park the fins
#define ARIADNA_ACT_TVC_PARK   (1u << 3)   // park TVC at neutral
#define ARIADNA_ACT_COVER_OPEN (1u << 4)   // unlatch the aerocover (latched by the Master)
#define ARIADNA_ACT_LEGS_OPEN  (1u << 5)   // deploy the landing legs: leg servo (latched by the Master)

/**
 * Actuator command, Navigation MCU -> Master, 200 Hz.
 *
 * The Master owns the PCA9685, so every servo angle in the vehicle is
 * commanded through this packet. Transport cost is ~0.9 ms at 460800 plus
 * the Master's servo tick; budget ~3-6 ms end to end from the guidance
 * solve to the servo pulse. That is real phase lag on a 9 rad/s loop and
 * is the reason the Master's servo path is written to do nothing else in
 * that critical section.
 */
typedef struct {
    uint32_t t_ms;
    // BODY-FIXED, not pad-fixed. Axis 1 deflects the nozzle in the plane containing
    // the airframe's reference axis (body +X), axis 2 in the perpendicular one. They
    // rotate with the vehicle as it rolls, which is what the servos physically do.
    float    tvc_x_deg;   // TVC servo command, body axis 1
    float    tvc_y_deg;   // ... and body axis 2
    float    clamp;       // thrust-clamp fraction, DG_CLAMP_MIN..DG_CLAMP_MAX
    float    fin_deg[4];  // fin deflections, deg. Fin i sits i*90 deg from body
                          // axis 1; positive pushes the fin along b x r_i.
    uint8_t  flags;       // ARIADNA_ACT_* bits
    uint8_t  phase;       // dg_phase_t, mirrored for the Master's LED/buzzer
    uint8_t  events;      // ARIADNA_EV_* (ariadna_seq.h), at 200 Hz: the Master
                          // forwards it to the Position MCU, whose lidar sits on
                          // a landing leg and may only be believed after it opens
                          // (ARIADNA_EV_LEGS: the leg servo was told to deploy)
    uint8_t  _pad;
} ariadna_actuator_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_actuator_t) == 36, "actuator layout changed");

// --- ariadna_nav_status_t.flags --------------------------------------
#define ARIADNA_NST_ARMED      (1u << 0)
#define ARIADNA_NST_POST_PASS  (1u << 1)   // power-on self test passed
#define ARIADNA_NST_LINK_OK    (1u << 2)   // nav state arriving on time
#define ARIADNA_NST_PLANNER_OK (1u << 3)   // core 1 still iterating
#define ARIADNA_NST_BACKUP_ARM (1u << 4)   // backup igniter channel armed

#define ARIADNA_NST_PARAM_OK   (1u << 5)   // every parameter has been received
#define ARIADNA_NST_TEST_ARMED (1u << 6)   // TEST mode: bench pyro arming is live

/** Navigation MCU housekeeping, 20 Hz. Never in the control path. */
typedef struct {
    uint32_t t_ms;
    float    k_plan;       // planned clamp level, 0.1..1
    float    thrust_est;   // N
    float    h_ignite;     // m, commanded ignition altitude
    float    tilt_cmd;     // rad, commanded tilt from vertical
    float    tilt_err;     // rad, total angle between commanded and actual axis
    float    roll_rate;    // rad/s about the body axis
    float    t_to_ign;     // s until the ignition command, < 0 unknown
    float    t_to_td;      // s until the planned touchdown, < 0 unknown
    float    t_scale;      // estimated thrust / tabulated thrust
    float    fin_gain;     // estimated fin effectiveness, 1 = the model
    float    h_apogee;     // m, apogee this flight (0 before)
    float    plan_resid;   // m/s, < 0: the plan cannot reach its target
    uint32_t rx_ok;
    uint32_t rx_bad;
    uint32_t plan_iters;   // must keep advancing or core 1 has died
    uint16_t loop_max_us;  // worst 200 Hz loop time seen
    uint16_t overruns;     // missed 200 Hz slots
    uint16_t fw_version;   // ARIADNA_FW_VERSION of this board
    uint16_t param_crc;    // CRC of the parameter table this board holds
    uint8_t  phase;        // dg_phase_t
    uint8_t  pyro_cont;    // continuity bitmask, bit n = channel n+1 has a match
    uint8_t  pyro_fired;   // fired bitmask, same bit order
    uint8_t  flags;        // ARIADNA_NST_* bits
    uint8_t  events;       // ARIADNA_EV_* bits (ariadna_seq.h)
    uint8_t  pyro_active;  // channels with current flowing right now
    uint8_t  params_seen;  // how many distinct parameters have arrived
    uint8_t  _pad;
    float    drag_scale;   // measured / modelled free-fall drag, 1 = as modelled
    float    band_lo;      // m, where this fall enters the ignition band
    float    band_hi;      // m, where it leaves it (0 = no feasible band)
} ariadna_nav_status_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_nav_status_t) == 92, "nav_status layout changed");

// --- ariadna_pos_status_t.sensor_ok ----------------------------------
#define ARIADNA_SENS_IMU       (1u << 0)
#define ARIADNA_SENS_BARO      (1u << 1)
#define ARIADNA_SENS_MAG       (1u << 2)
#define ARIADNA_SENS_GPS       (1u << 3)
#define ARIADNA_SENS_UWB       (1u << 4)
#define ARIADNA_SENS_LIDAR     (1u << 5)   // TF Luna answering on I2C
#define ARIADNA_SENS_INS        (1u << 6)  // INSLIB filter running
#define ARIADNA_SENS_LIDAR_GATE (1u << 7)  // legs open long enough: the lidar may be fused
#define ARIADNA_SENS_LIDAR_VALID (1u << 8) // TF-Luna isValid() + range plausible (quality OK)
#define ARIADNA_SENS_LIDAR_SAT  (1u << 9)  // TF-Luna signal saturated (0xFFFF)

/**
 * Position MCU housekeeping and telemetry, 20 Hz.
 *
 * Everything the ground wants to see but no control law reads. Keeping it
 * off the 240 Hz path is what makes that path affordable — see the note on
 * ariadna_nav_state_t.
 *
 * 20 Hz is five times the fastest downlink rate and comfortably faster
 * than GPS produces new fixes, so nothing here is ever the stale link.
 */
typedef struct {
    uint32_t t_ms;
    uint32_t rx_ok;
    uint32_t rx_bad;
    float    fusion_hz;      // measured, from TriSense getActualFusionHz()
    float    pad_pressure;   // Pa, reference captured at arming
    float    pad_alt_msl;    // m, GPS altitude at the pad
    float    roll, pitch, yaw;   // deg, telemetry and the ground navball
    int32_t  lat, lon;       // 1e-7 deg  (V2 raises this from the V1 1e-6)
    float    gps_alt;        // m MSL
    float    temp_c;
    // The navigation filter's own 1-sigma accuracy, straight off its
    // covariance diagonal. Not an advertised number: it grows during a GPS
    // outage and shrinks after a good fix, so watching sigma_pos_h on the
    // pad console is watching the filter's real confidence. Here rather
    // than in nav_state because no control law reads it — it is a
    // diagnostic, and the estimator already folds it into `quality`.
    float    sigma_pos_h;    // m,   horizontal position
    float    sigma_vel_h;    // m/s, horizontal velocity
    // UWB constellation health. Diagnostics, not control: the estimator
    // has already folded the fix into px/py by the time this is built.
    // What the pad crew reads off it is whether the anchors are actually
    // working BEFORE the vehicle needs them, which is the only time
    // anything can be done about a dead one.
    float    uwb_sigma_h;    // m, horizontal 1-sigma of the last accepted fix
    float    uwb_resid;      // m, post-fit range residual RMS. Large = reflections
    // The barometer offset the filter has learned by comparing the
    // barometer against UWB, positive = the barometer reads HIGH. A few
    // tens of centimetres is a barometer being calibrated. A value
    // pinned at its clamp is the filter saying the anchor survey and the
    // pad reference disagree about where the ground is — which is worth
    // knowing before launch, not after.
    float    baro_trim;      // m
    uint16_t sensor_ok;      // ARIADNA_SENS_* bits
    uint16_t imu_overflow;   // ICM42688P FIFO overflow count
    uint8_t  sats;
    uint8_t  fix;            // 0 none, 2 2D, 3 3D
    uint8_t  hdop_x10;
    uint8_t  cal_state;      // 0 uncal, 1 gyro done, 2 gyro+accel, 3 full
    uint8_t  uwb_anchors;    // anchors that contributed to the last solve
    uint8_t  uwb_mask;       // bit i: anchor slot i contributed
    uint8_t  uwb_mode;       // ariadna_uwb_mode_t: 0 none, 1 LOS, 2 2-D, 3 3-D
    uint8_t  uwb_rejects;    // consecutive innovation-gate rejections
    float    lidar_m;        // m, last TF Luna range (slant), 0 = none
    uint16_t fw_version;     // ARIADNA_FW_VERSION of this board
    uint16_t param_crc;      // CRC of the parameter table this board holds
    uint8_t  ins_mode;       // INSLIB: 0 none, 1 attitude, 2 coasting, 3 full; 255 = not built
    uint8_t  att_src;        // 0 TriSense fusion, 1 INSLIB, 2 HIL synthetic
    uint8_t  lidar_strength; // signal strength / 256, saturating
    uint8_t  params_seen;    // how many distinct parameters have arrived
} ariadna_pos_status_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_pos_status_t) == 96, "pos_status layout changed");

/**
 * Raw sensor data, for debugging on the bench. Position -> Master at
 * ARIADNA_RAW_IMU_HZ, and ONLY while the Master's state broadcast carries
 * ARIADNA_MST_RAW_IMU (the diagnostic GUI's "raw data" switch) and the
 * vehicle is on the ground. Nothing on the vehicle reads it; the Master
 * prints it to the USB console as an "R" line.
 *
 * Everything in the TriSense's OWN axes (as printed on the board), so a
 * board turned by hand reads exactly what the silkscreen says - no mount
 * rotation, no frame conversion. Accelerometer and gyro are what the
 * attitude filter was fed in its last epoch (the mean of the IMU samples
 * in it, offset/scale calibration applied; gyro with the filter's bias estimate removed); the
 * magnetometer is given both as read and after the hard/soft-iron fit.
 */
typedef struct {
    uint32_t t_ms;
    float    acc_g[3];        // g, calibrated (imu.acc_off_* / imu.acc_scale_* applied)
    float    acc_raw_g[3];    // g, the same with that calibration undone - for the GUI's 6-position fit
    float    gyr_dps[3];      // deg/s
    float    mag_ut[3];       // uT, as read
    float    mag_cal_ut[3];   // uT, hard/soft iron applied
    float    pressure_pa;
    float    temp_c;          // barometer die
    uint8_t  src;             // 1 INSLIB epoch, 0 TriSense fusion
    uint8_t  mag_fresh;       // the magnetometer produced a sample since the last packet
    uint16_t imu_hz;          // attitude epochs per second
    float    gyr_off_dps[3];  // gyro zero offset in force, deg/s, the SENSOR's own axes (fw 3.27):
                              // what the GUI saves to imu.gyr_off_* after "Kalibrovat gyro"
} ariadna_raw_imu_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_raw_imu_t) == 88, "raw_imu layout changed");

// --- ariadna_uwb_anchor_diag_t.flags ---------------------------------
#define ARIADNA_UWBA_FRESH   (1u << 0)  // ranged within UWB_RANGE_MAX_AGE_MS
#define ARIADNA_UWBA_USED    (1u << 1)  // contributed to the last multilateration solve
#define ARIADNA_UWBA_WEAK    (1u << 2)  // rxp_dbm < -80 dBm (1.4x sigma inflation)
#define ARIADNA_UWBA_VWEAK   (1u << 3)  // rxp_dbm < -85 dBm (2.0x sigma inflation)

/** Per-anchor health entry inside ariadna_uwb_diag_t. */
typedef struct {
    uint16_t addr;       // configured anchor short address (e.g. 1..4)
    uint16_t range_cm;   // last accepted range, cm (0xFFFF = none)
    uint16_t age_ms;     // age of last accepted range, ms (0xFFFF = never heard)
    int8_t   rxp_dbm;    // received power, dBm (0 = unknown)
    uint8_t  flags;      // ARIADNA_UWBA_*
} ariadna_uwb_anchor_diag_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_uwb_anchor_diag_t) == 8, "uwb_anchor_diag layout changed");

/**
 * Per-anchor UWB health diagnostics, Position -> Master at ARIADNA_UWB_DIAG_HZ
 * (2 Hz). Printed by Master to USB as a "U" JSON line so the diagnostic GUI
 * shows each anchor's status, distance, RSSI and age without bloating the
 * 20 Hz status packet or the 25 Hz I2C path.
 */
typedef struct {
    uint32_t t_ms;
    uint16_t link_errors;   // I2C link errors with tag (saturating)
    uint16_t rejected;      // jump/range rejections (saturating)
    ariadna_uwb_anchor_diag_t anchor[4];
    uint8_t  tag_flags;     // ARIADNA_UWB_LF_* from tag
    uint8_t  tag_present;   // 1 if tag answered recently with radio up
    uint8_t  n_anchors;     // configured anchor count (<= 4)
    uint8_t  _pad;
} ariadna_uwb_diag_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_uwb_diag_t) == 44, "uwb_diag layout changed");

/**
 * GPS UTC time snapshot, Position -> Master at 1 Hz (ARIADNA_PKT_GPS_TIME).
 * Used to align the 10-second LoRa uplink receive windows to UTC boundaries.
 */
typedef struct {
    uint32_t t_ms;          // Position MCU millis() when utc_ms was valid
    uint32_t utc_ms;        // UTC milliseconds since midnight (0..86399999)
    uint16_t utc_date;      // packed DDMMYY? or day-of-year (DD*100 + MM)
    uint8_t  valid;         // 1 = UTC time parsed from valid NMEA sentence
    uint8_t  _pad;
} ariadna_gps_time_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_gps_time_t) == 12, "gps_time layout changed");

// ---------------------------------------------------------------------
//  Vibration spectrum (fw 3.35, common/ariadna_vib.h)
//
//  The Position MCU taps every IMU sample (2 kHz) and computes, on its
//  otherwise idle core 1, a 1/3-octave spectrum 0.5-500 Hz (31 bands,
//  ISO 266 centres) of four channels plus the three strongest tones of
//  each. One frame every ~0.51 s, sent as two parts of two channels each;
//  the Master stores each part as one 96 B record in the flight log and
//  prints it on USB as a "V" line.
//
//  Levels are 8-bit dB codes, 0.5 dB per step, 0 = nothing / below range:
//    acceleration  dB re 1 g    code = 2 * (dB + 100)   10 ug .. 23.7 g
//    angular rate  dB re 1 dps  code = 2 * (dB + 70)    0.3 mdps .. 750 dps
//  Band values are the RMS in the band, peak values the RMS of the tone.
// ---------------------------------------------------------------------
#define ARIADNA_VIB_BANDS      31     // 0.5 Hz .. 500 Hz, 1/3 octave
#define ARIADNA_VIB_PEAKS       3     // strongest tones per channel
#define ARIADNA_VIB_CHANNELS    4

// Channels. Part 0 carries channels 0-1, part 1 channels 2-3.
// "Axial" is the TriSense Y axis (the thrust axis), "lateral" the power sum
// of X and Z, so the lateral spectra do not depend on roll.
#define ARIADNA_VIB_CH_ACC_AX   0     // acceleration along the thrust axis [g]
#define ARIADNA_VIB_CH_ACC_LAT  1     // lateral acceleration [g]
#define ARIADNA_VIB_CH_GYR_LAT  2     // pitch + yaw rate [deg/s]
#define ARIADNA_VIB_CH_GYR_ROLL 3     // roll rate about the thrust axis [deg/s]

// ariadna_vib_t.stat
#define ARIADNA_VIB_ST_FRESH0   (1u << 0)  // 63-500 Hz bands new in this frame
#define ARIADNA_VIB_ST_FRESH1   (1u << 1)  // 5-50 Hz bands new in this frame
#define ARIADNA_VIB_ST_FRESH2   (1u << 2)  // 0.5-4 Hz bands new (every 4th frame)
#define ARIADNA_VIB_ST_OVERRUN  (1u << 3)  // samples lost core 0 -> core 1 since the last frame
#define ARIADNA_VIB_ST_LOWRATE  (1u << 4)  // IMU below 1.8 kHz: bands above 315 Hz are void
#define ARIADNA_VIB_ST_FLIGHT   (1u << 5)  // Master state ASCENT..LANDED when computed

typedef struct {
    uint8_t  part;                              // 0: channels 0-1, 1: channels 2-3
    uint8_t  seq;                               // frame counter, both parts share it
    uint8_t  stat;                              // ARIADNA_VIB_ST_*
    uint8_t  n_avg;                             // 63-500 Hz spectra averaged in this frame
    uint16_t fs_dhz;                            // measured IMU sample rate, 0.1 Hz
    uint16_t peak_f[2][ARIADNA_VIB_PEAKS];      // tone frequency, 0.01 Hz, strongest first (0 = none)
    uint8_t  band[2][ARIADNA_VIB_BANDS];        // band RMS, dB codes
    uint8_t  peak_amp[2][ARIADNA_VIB_PEAKS];    // tone RMS, dB codes
    uint8_t  rms[2];                            // whole range 0.45-561 Hz RMS, dB code
} ariadna_vib_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_vib_t) == 88, "vib layout changed");

// ISO 266 1/3-octave centre frequencies [Hz]; band k spans
// fc * 2^(-1/6) .. fc * 2^(+1/6) around the exact centre 1000 * 10^((k-33)/10).
#define ARIADNA_VIB_BAND_HZ_INIT { 0.5f, 0.63f, 0.8f, 1.0f, 1.25f, 1.6f, 2.0f, 2.5f, 3.15f, \
    4.0f, 5.0f, 6.3f, 8.0f, 10.0f, 12.5f, 16.0f, 20.0f, 25.0f, 31.5f, 40.0f, 50.0f,         \
    63.0f, 80.0f, 100.0f, 125.0f, 160.0f, 200.0f, 250.0f, 315.0f, 400.0f, 500.0f }


// --- ariadna_master_state_t.flags ------------------------------------
#define ARIADNA_MST_ARMED        (1u << 0)   // RBF removed and software armed
#define ARIADNA_MST_RBF_OUT      (1u << 1)   // Remove-Before-Flight pin pulled
#define ARIADNA_MST_BREAKWIRE    (1u << 2)   // breakwire broken -> launch detected
#define ARIADNA_MST_TEST         (1u << 3)   // test mode, pyros inhibited
#define ARIADNA_MST_LOGGING      (1u << 4)   // flash log is running
#define ARIADNA_MST_ABORT        (1u << 5)
#define ARIADNA_MST_RAW_IMU      (1u << 6)   // GUI asks the Position MCU for ariadna_raw_imu_t
#define ARIADNA_MST_PYRO_INHIBIT (1u << 7)   // HIL safe mode: guidance/sequencer run, physical pyros inhibited

// --- ariadna_master_state_t.flags2 -----------------------------------
#define ARIADNA_MST2_POLARITY_TEST    (1u << 0) // bench TVC+fin polarity check on real IMU attitude (pyros OFF)
#define ARIADNA_MST2_POL_THRUST_SHIFT 1u        // bits 1..7: 0 = default avg(mean, median); 1..121 -> 10..250 N (2 N step)
#define ARIADNA_MST2_POL_THRUST_MASK  0xFEu

static inline uint8_t ariadna_pol_thrust_encode(float thrust_n)
{
    if (thrust_n <= 0.0f) return 0u;
    if (thrust_n < 10.0f) thrust_n = 10.0f;
    if (thrust_n > 250.0f) thrust_n = 250.0f;
    int code = (int)((thrust_n - 10.0f) * 0.5f + 0.5f) + 1;
    if (code < 1) code = 1;
    if (code > 121) code = 121;
    return (uint8_t)((uint8_t)code << ARIADNA_MST2_POL_THRUST_SHIFT);
}

static inline float ariadna_pol_thrust_decode(uint8_t flags2)
{
    uint8_t code = (uint8_t)((flags2 & ARIADNA_MST2_POL_THRUST_MASK) >> ARIADNA_MST2_POL_THRUST_SHIFT);
    if (code == 0u || code > 121u) return 0.0f;
    return 10.0f + 2.0f * (float)(code - 1u);
}

// Polarity-test airspeed override carried in ariadna_master_state_t.t_launch_ms
// ONLY while (flags2 & ARIADNA_MST2_POLARITY_TEST) && state == ARIADNA_STATE_IDLE
// (t_launch_ms is unused in IDLE). 0 = default (40 m/s); otherwise 5..70 m/s.
static inline uint32_t ariadna_pol_speed_encode(float speed_ms)
{
    if (speed_ms <= 0.0f) return 0u;
    if (speed_ms < 5.0f)  speed_ms = 5.0f;
    if (speed_ms > 70.0f) speed_ms = 70.0f;
    return (uint32_t)(int)(speed_ms + 0.5f);
}

static inline float ariadna_pol_speed_decode(uint32_t raw)
{
    if (raw == 0u)  return 0.0f;
    if (raw < 5u)   return 5.0f;
    if (raw > 70u)  return 70.0f;
    return (float)raw;
}

/** Master flight state machine. Broadcast to both XIAOs at 10 Hz. */
typedef struct {
    uint32_t t_ms;         // master mission clock
    uint32_t t_launch_ms;  // t_ms at launch detect, 0 before
    uint16_t vbat_mv;
    uint16_t current_ma;
    uint8_t  state;        // ariadna_state_t
    uint8_t  flags;        // ARIADNA_MST_* bits
    uint8_t  nav_events;   // ARIADNA_EV_* from the Navigation MCU (legs open -> lidar)
    uint8_t  flags2;       // ARIADNA_MST2_* bits
} ariadna_master_state_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_master_state_t) == 16, "master_state layout changed");

/**
 * Master flight state machine.
 *
 * The Navigation MCU has its own, narrower phase (dg_phase_t) which
 * governs only the landing burn. This one governs the mission.
 */
typedef enum {
    ARIADNA_STATE_BOOT     = 0,   // powering up, self tests running
    ARIADNA_STATE_IDLE     = 1,   // safe, RBF in place, pyros inhibited
    ARIADNA_STATE_ARMED    = 2,   // on the pad, ready, waiting for breakwire
    ARIADNA_STATE_ASCENT   = 3,   // powered / coasting up
    ARIADNA_STATE_APOGEE   = 4,   // vertical speed through zero
    ARIADNA_STATE_DESCENT  = 5,   // falling, above guidance entry altitude
    ARIADNA_STATE_GUIDANCE = 6,   // below 85 m, Navigation MCU has authority
    ARIADNA_STATE_LANDED   = 7,
    ARIADNA_STATE_RECOVERY = 8,   // beacon, slow telemetry, log flushed
    ARIADNA_STATE_ABORT    = 9,
    ARIADNA_STATE_TEST     = 10,
    ARIADNA_STATE_ERROR    = 11
} ariadna_state_t;

/** Master -> XIAO commands. Event driven, sent three times for reliability. */
typedef struct {
    uint32_t arg32;
    uint8_t  cmd;          // ariadna_cmd_id_t
    uint8_t  arg;
    uint8_t  _pad[2];
} ariadna_cmd_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_cmd_t) == 8, "cmd layout changed");

/**
 * One parameter, Master -> Position and Navigation. Streamed round-robin
 * while the vehicle is on the ground; see ariadna_params.h.
 */
typedef struct {
    float    value;
    uint8_t  id;           // ARIADNA_P_*
    uint8_t  count;        // ARIADNA_PARAM_COUNT at the sender, a layout check
    uint8_t  _pad[2];
} ariadna_param_pkt_t;
ARIADNA_STATIC_ASSERT(sizeof(ariadna_param_pkt_t) == 8, "param packet layout changed");

typedef enum {
    ARIADNA_CMD_NOP        = 0,
    ARIADNA_CMD_SET_PAD_REF= 1,   // capture pad pressure / GPS origin
    ARIADNA_CMD_CAL_GYRO   = 2,   // vehicle must be still
    ARIADNA_CMD_ARM        = 3,
    ARIADNA_CMD_DISARM     = 4,
    ARIADNA_CMD_ABORT      = 5,   // park actuators, inhibit pyros, latch
    ARIADNA_CMD_TEST_MODE  = 6,   // arg: 1 enter, 0 leave
    ARIADNA_CMD_ZERO_CLOCK = 7,   // align mission clocks at launch detect
    ARIADNA_CMD_REBOOT     = 8    // ground-only watchdog reset (arg: 0 all, 1 pos, 2 nav)
} ariadna_cmd_id_t;

// ---------------------------------------------------------------------
//  LoRa downlink packet
//
//  Packed to 50 bytes because airtime, not RAM, is the constraint. LoRa
//  payload symbols come in blocks: at SF7 a 48..50-byte payload costs one
//  block more than a 47-byte one (48.8 ms on air instead of 46.2 ms at
//  BW 250 kHz), and a 51st byte would cost another and push a 10 Hz
//  downlink past half the channel. So 50 is the ceiling, not a target. Raising the rate or the
//  size eats that margin directly — check ARIADNA_TLM_HZ in Master_MCU.ino
//  before adding a field. The most recent addition was the single UWB
//  status byte, and it was argued for on exactly those grounds: one byte
//  of airtime against being able to see a dead anchor from the pad.
//
//  Field order is 4-byte, then 2-byte, then 1-byte, so every member is
//  naturally aligned even though the struct is packed; only the two bytes
//  of tail padding are removed.
//
//  ground_visualizer.py must be updated in lockstep. Its struct format
//  string is asserted against this layout by ../../test/link_test.cpp.
// ---------------------------------------------------------------------
#define ARIADNA_TLM_VERSION  4

// Sentinel for t_event_ds: no countdown is known.
#define ARIADNA_TLM_T_UNKNOWN  (-32768)

#pragma pack(push, 1)
typedef struct {
    uint32_t t_ms;         //  0  master mission clock
    int32_t  lat;          //  4  1e-7 deg
    int32_t  lon;          //  8  1e-7 deg
    int16_t  alt_dm;       // 12  m above pad * 10
    int16_t  vz_dms;       // 14  m/s * 10, NEGATIVE descending
    int16_t  vh_dms;       // 16  horizontal speed, m/s * 10
    int16_t  acc_cg;       // 18  |a| in g * 100
    // Attitude as a quaternion (body -> pad-ENU), "smallest three" style:
    // x, y, z scaled by 32767 with the sign chosen so that w >= 0, and w
    // recovered on the ground as sqrt(1 - x^2 - y^2 - z^2). Six bytes, the
    // same as the Euler triple it replaced, and usable at any attitude.
    int16_t  qx;           // 20
    int16_t  qy;           // 22
    int16_t  qz;           // 24
    int16_t  tvc_x_cdeg;   // 26  TVC servo deg * 100
    int16_t  tvc_y_cdeg;   // 28
    int16_t  thrust_n;     // 30  estimated thrust, N
    // The countdown, in 0.1 s. Before the ignition command (nav_phase
    // DESCENT) it is the time to the command; from the command on it is the
    // time to the planned touchdown. ARIADNA_TLM_T_UNKNOWN when unknown.
    int16_t  t_event_ds;   // 32
    uint8_t  version;      // 34  == ARIADNA_TLM_VERSION
    uint8_t  state;        // 35  ariadna_state_t
    uint8_t  nav_phase;    // 36  dg_phase_t
    uint8_t  clamp_pct;    // 37  thrust clamp, percent
    uint8_t  vbat_cv;      // 38  (V - 5.0) * 50: 5.0..10.1 V in 20 mV steps (2S)
    uint8_t  curr_da;      // 39  amps * 10
    uint8_t  hdop_x10;     // 40
    uint8_t  sats;         // 41
    uint8_t  pyro;         // 42  low nibble continuity, high nibble fired
    uint8_t  health;       // 43  ARIADNA_HLT_* bits
    uint8_t  flags;        // 44  ARIADNA_TF_* bits
    uint8_t  events;       // 45  ARIADNA_EV_* bits: what the sequencer has done
    uint8_t  uwb;          // 46  ARIADNA_TUWB_* — see below
    uint8_t  t_flight_s;   // 47  seconds since launch detect, saturating at 255
    int8_t   px_m;         // 48  metres East of the pad, saturating at +-127
    int8_t   py_m;         // 49  metres North of the pad
} ariadna_tlm_t;
#pragma pack(pop)
ARIADNA_STATIC_ASSERT(sizeof(ariadna_tlm_t) == 50, "telemetry layout changed - update ground_visualizer.py");

// --- ariadna_tlm_t.uwb ------------------------------------------------
//
// One byte, because that is what the airtime budget had left. It carries
// the two things the pad crew cannot work out any other way: HOW MANY
// anchors are answering, and whether the filter is actually using them.
//
//   bits 0-3   anchors that contributed to the last solve, 0..15
//   bits 4-5   solution mode: 0 none, 1 line-of-sight, 2 two-D, 3 three-D
//   bit  6     a UWB fix was accepted by the navigation filter recently
//   bit  7     the DWM1000 itself is alive and ranging
//
// Reading 0x00 during a countdown means the anchors are not powered.
// Reading 0x84 (alive, four anchors, no accepted fix) means they are
// powered and the filter is rejecting them — which is a survey error or
// a reflection, and is fixable in the ten minutes before launch.
#define ARIADNA_TUWB_N_MASK    0x0F
#define ARIADNA_TUWB_MODE_MASK 0x30
#define ARIADNA_TUWB_MODE_SHIFT   4
#define ARIADNA_TUWB_AIDED     0x40
#define ARIADNA_TUWB_ALIVE     0x80

// --- ariadna_tlm_t.health --------------------------------------------
#define ARIADNA_HLT_POS_LINK   (1u << 0)   // Position MCU talking
#define ARIADNA_HLT_NAV_LINK   (1u << 1)   // Navigation MCU talking
#define ARIADNA_HLT_NAV_VALID  (1u << 2)   // its solution is usable
#define ARIADNA_HLT_FLASH_OK   (1u << 3)
#define ARIADNA_HLT_LOGGING    (1u << 4)
#define ARIADNA_HLT_SERVO_OK   (1u << 5)   // PCA9685 responding
#define ARIADNA_HLT_GPS_FIX    (1u << 6)
#define ARIADNA_HLT_POST_PASS  (1u << 7)   // all boards passed self test

// --- ariadna_tlm_t.flags ---------------------------------------------
#define ARIADNA_TF_ARMED       (1u << 0)
#define ARIADNA_TF_RBF_OUT     (1u << 1)
#define ARIADNA_TF_BREAKWIRE   (1u << 2)
#define ARIADNA_TF_TEST        (1u << 3)
#define ARIADNA_TF_ABORT       (1u << 4)
#define ARIADNA_TF_ERR_MASK    (7u << 5)   // 3-bit error code in the top bits
#define ARIADNA_TF_ERR_SHIFT   5

/** Ground station -> PC. The downlink packet plus link quality. */
#pragma pack(push, 1)
typedef struct {
    ariadna_tlm_t tlm;
    int8_t        rssi;    // dBm
    int8_t        snr;     // dB
} ariadna_gs_serial_t;
#pragma pack(pop)
ARIADNA_STATIC_ASSERT(sizeof(ariadna_gs_serial_t) == 52, "gs serial layout changed");

// ---------------------------------------------------------------------
//  Default rates
// ---------------------------------------------------------------------
// The navigation state is NOT sent on a timer. It is emitted by the
// Position MCU the instant its estimator finishes a step, so the number
// below is the estimator's rate rather than a transmit schedule — see
// "Event-driven, not timed" in Position_MCU.ino.
//
// 240 Hz, feeding a 200 Hz control loop. Running the producer FASTER than
// the consumer is the point: at equal rates two free-running crystals beat
// against each other and a tick occasionally finds no new frame. At 1.2
// frames per tick every tick has one.
#define ARIADNA_NAV_STATE_HZ   240   // Position -> Navigation state stream
#define ARIADNA_ACTUATOR_HZ    200   // Navigation -> Master servo commands
#define ARIADNA_STATUS_HZ       20   // housekeeping both ways
#define ARIADNA_MASTER_HZ       10   // Master state broadcast
#define ARIADNA_RAW_IMU_HZ      25   // ariadna_raw_imu_t, only on request
#define ARIADNA_UWB_DIAG_HZ      2   // ariadna_uwb_diag_t, per-anchor UWB health
// ariadna_vib_t: one frame per 128 samples of the 250 Hz stage (0.512 s at
// 2 kHz), two packets each - not a timer, the analyser's own clock.

// ---------------------------------------------------------------------
//  LoRa radio
//
//  Defined here, not in the two sketches, because the vehicle and the
//  ground station must agree on all five. A mismatch in any one of them is
//  a radio that hears nothing, with no error message to show for it.
//
//  BANDWIDTH IS 250 kHz, NOT THE USUAL 125 kHz. That halves airtime, which
//  is what makes a 10 Hz downlink possible at all:
//
//      46-byte payload, SF7, CR4/5      BW 125 kHz    BW 250 kHz
//          time on air                     92.4 ms       46.2 ms
//          duty cycle at 10 Hz             92.4 %        46.2 %
//
//  At 125 kHz a 10 Hz downlink would need the transmitter on 92 % of the
//  time, which is not a margin, it is a coincidence.
//
//  The cost is 3 dB of receiver sensitivity, -123 dBm to -120 dBm. That is
//  nothing here: at 2 km and +20 dBm the received signal is about -71 dBm,
//  roughly 49 dB of margin. Airtime is the scarce resource in this link,
//  not sensitivity. If you ever do need the range back, SF8 at 250 kHz
//  buys most of it and still beats SF7/125k on airtime.
//
//  ⚠️ DUTY CYCLE REGULATION. 433.05-434.79 MHz is an ISM band, and in the
//  EU it is generally limited to a 10 % duty cycle at 10 mW ERP under
//  ETSI EN 300 220. 10 Hz at +20 dBm is well outside that. Check your
//  competition rules and your national regulator before flying it; drop
//  ARIADNA_TLM_HZ to 5 (23 %) or 2 (9 %), or reduce TX power, if you need
//  to comply. This is your call to make, not the firmware's, so nothing
//  here enforces it — but do not discover it at the pad.
// ---------------------------------------------------------------------
#define ARIADNA_LORA_FREQ_HZ   433000000UL
#define ARIADNA_LORA_SF                 7
#define ARIADNA_LORA_BW_HZ         250000UL
#define ARIADNA_LORA_CR4                5    // 4/5
#define ARIADNA_LORA_TX_DBM            20
#define ARIADNA_LORA_PREAMBLE           8

// Master -> ground station. 10 Hz is 46 % duty at the settings above;
// ../../test/link_test.cpp prints the figure and fails if it goes past a
// half. See the regulatory note before raising it.
#define ARIADNA_TLM_HZ          10

/**
 * LoRa time on air, in microseconds, for a payload of `pl` bytes.
 *
 * The SX1276/78 datasheet formula, with an explicit header and CRC on. Put
 * here rather than in a spreadsheet so the firmware, the ground station
 * and the test all get the same number from the same source — and so that
 * changing a radio setting immediately shows up as a changed duty cycle in
 * the test output instead of as a surprise on the pad.
 *
 * Integer arithmetic throughout: this is also called on the RP2350, where
 * a stray double would be software-emulated.
 */
static inline uint32_t ariadna_lora_airtime_us(uint16_t pl)
{
    const uint32_t sf = ARIADNA_LORA_SF;
    const uint32_t cr = ARIADNA_LORA_CR4 - 4;          // 1..4

    // Symbol time in nanoseconds, to keep the integer maths honest.
    const uint32_t t_sym_ns = (uint32_t)(((uint64_t)(1u << sf) * 1000000000ULL)
                                         / ARIADNA_LORA_BW_HZ);

    // Payload symbol count. DE (low data rate optimise) is off: it only
    // applies when the symbol time exceeds 16 ms, and SF7 is nowhere near.
    int32_t num = 8 * (int32_t)pl - 4 * (int32_t)sf + 28 + 16;   // IH = 0, CRC = 1
    int32_t den = 4 * (int32_t)sf;
    int32_t blocks = (num + den - 1) / den;                      // ceil
    if (blocks < 0) blocks = 0;
    uint32_t n_payload = 8 + (uint32_t)blocks * (cr + 4);

    // Preamble is n + 4.25 symbols; x4 keeps the quarter symbol exact.
    uint32_t sym_x4 = (ARIADNA_LORA_PREAMBLE * 4 + 17) + n_payload * 4;

    return (uint32_t)(((uint64_t)sym_x4 * t_sym_ns) / 4000ULL);
}

// =====================================================================
//  CRC-16/CCITT-FALSE
//
//  poly 0x1021, init 0xFFFF, no reflection, no final xor. Bit-identical
//  to the routine in Daidalos_Landing_Guidance.ino so the whole vehicle
//  has one checksum. Bitwise rather than table-driven: a 96-byte frame is
//  ~770 shift-xor pairs, well under 10 us on a 150 MHz M33, and a 512-byte
//  table is not worth the flash for that.
// =====================================================================
static inline uint16_t ariadna_crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
    }
    return crc;
}

// =====================================================================
//  Encoder
//
//  Builds a complete frame into `out`, which must hold ARIADNA_FRAME_MAX
//  bytes. Returns the total frame length, or 0 if the payload is too big.
//
//  Callers write the whole frame in ONE port write. Splitting it lets a
//  receiver see a torn frame during a reset and burn a resync cycle.
// =====================================================================
static inline uint16_t ariadna_encode(uint8_t *out, uint8_t type,
                                      const void *payload, uint8_t len)
{
    if (len > ARIADNA_PAYLOAD_MAX) return 0;

    out[0] = ARIADNA_SYNC0;
    out[1] = ARIADNA_SYNC1;
    out[2] = type;
    out[3] = len;
    if (len && payload) memcpy(&out[4], payload, len);

    uint16_t crc = ariadna_crc16(&out[2], (uint16_t)(len + 2));
    out[4 + len] = (uint8_t)(crc & 0xFF);
    out[5 + len] = (uint8_t)(crc >> 8);

    return (uint16_t)(ARIADNA_HDR_LEN + len + ARIADNA_CRC_LEN);
}

// =====================================================================
//  Decoder
//
//  Byte-at-a-time state machine. It never blocks and never waits for a
//  whole frame, so a truncated packet costs one control tick and nothing
//  else — the property that matters in a 200 Hz loop.
//
//  Resynchronisation is the part worth reading carefully, because it is
//  what decides how much good data a single corrupted byte destroys.
//
//  Two hazards, both handled:
//
//   1. A rejected second byte may itself be the start of the real frame.
//      Without that case, the sequence 0xA5 0xA5 0x1D never syncs.
//
//   2. This is a LENGTH-PREFIXED protocol, so a corrupted length byte
//      makes the parser wait for a frame that will never arrive while
//      good frames stream past inside the bogus one. The naive fix — drop
//      everything and start again — throws away up to 102 bytes, which at
//      200 Hz is two whole actuator commands.
//
//      Instead, a frame rejected on CRC or on an impossible length is
//      RESCANNED: the parser looks for the next sync pair inside the bytes
//      it already holds and carries on from there. The real frame hiding
//      inside the bogus one is usually recovered in the same call.
//
//      The guarantee this buys, measured in ../../test/link_test.cpp: after
//      arbitrary garbage the parser resynchronises within one frame, and
//      over a randomly corrupted stream it recovers essentially every
//      frame that was not itself hit.
//
//  Every rejection path strictly reduces the buffered byte count, so the
//  retry loop is bounded — there are no unbounded loops in this parser.
// =====================================================================
typedef struct {
    uint8_t  buf[ARIADNA_FRAME_MAX];
    uint16_t n;            // bytes currently in buf
    uint16_t consume;      // bytes of a delivered frame, removed on next call
    uint32_t rx_ok;        // frames accepted
    uint32_t rx_crc;       // frames dropped on CRC
    uint32_t rx_len;       // frames dropped on an impossible length
} ariadna_rx_t;

static inline void ariadna_rx_init(ariadna_rx_t *rx)
{
    memset(rx, 0, sizeof(*rx));
}

/**
 * Discard buf[0 .. from-1] and re-hunt for a frame start in what is left.
 *
 * Called only after a frame has been rejected, so `from` is always >= 1 and
 * the buffered byte count strictly decreases.
 */
static inline void ariadna_rx_resync(ariadna_rx_t *rx, uint16_t from)
{
    for (uint16_t k = from; k + 1 < rx->n; k++) {
        if (rx->buf[k] == ARIADNA_SYNC0 && rx->buf[k + 1] == ARIADNA_SYNC1) {
            memmove(rx->buf, &rx->buf[k], (size_t)(rx->n - k));
            rx->n = (uint16_t)(rx->n - k);
            return;
        }
    }

    // No complete sync pair left. A trailing lone SYNC0 may still be the
    // first byte of the next frame, so keep it rather than lose a frame to
    // an unlucky split.
    if (rx->n > from && rx->buf[rx->n - 1] == ARIADNA_SYNC0) {
        rx->buf[0] = ARIADNA_SYNC0;
        rx->n = 1;
    } else {
        rx->n = 0;
    }
}

/**
 * Feed one received byte.
 *
 * Returns the packet type (> 0) when a frame passes its CRC, and sets
 * *payload / *len to point into rx->buf. The pointer stays valid until the
 * next call, so copy anything you intend to keep.
 *
 * Returns 0 when the frame is still incomplete or was discarded.
 */
static inline uint8_t ariadna_rx_byte(ariadna_rx_t *rx, uint8_t b,
                                      const uint8_t **payload, uint8_t *len)
{
    // --- retire the frame handed out last call -----------------------
    // Delivery returns a pointer into buf, so the frame cannot be removed
    // until the caller has had it. Anything after it is the start of the
    // next frame and must survive.
    if (rx->consume) {
        if (rx->n > rx->consume) {
            memmove(rx->buf, &rx->buf[rx->consume],
                    (size_t)(rx->n - rx->consume));
            rx->n = (uint16_t)(rx->n - rx->consume);
        } else {
            rx->n = 0;
        }
        rx->consume = 0;
    }

    // --- byte 0: hunt for SYNC0 --------------------------------------
    if (rx->n == 0) {
        if (b != ARIADNA_SYNC0) return 0;
        rx->buf[0] = b;
        rx->n = 1;
        return 0;
    }

    // --- byte 1: must be SYNC1, else re-hunt without losing this byte -
    if (rx->n == 1) {
        if (b == ARIADNA_SYNC1) {
            rx->buf[1] = b;
            rx->n = 2;
        } else if (b == ARIADNA_SYNC0) {
            rx->buf[0] = ARIADNA_SYNC0;      // this may be the real start
            rx->n = 1;
        } else {
            rx->n = 0;
        }
        return 0;
    }

    if (rx->n >= ARIADNA_FRAME_MAX) rx->n = 0;   // unreachable; never overrun
    rx->buf[rx->n++] = b;

    // --- try to complete a frame, retrying after each rejection -------
    for (;;) {
        if (rx->n < ARIADNA_HDR_LEN) return 0;

        uint8_t plen = rx->buf[3];
        if (plen > ARIADNA_PAYLOAD_MAX) {
            rx->rx_len++;
            ariadna_rx_resync(rx, 1);
            continue;
        }

        uint16_t want = (uint16_t)(ARIADNA_HDR_LEN + plen + ARIADNA_CRC_LEN);
        if (rx->n < want) return 0;

        uint16_t got = (uint16_t)rx->buf[4 + plen] |
                       ((uint16_t)rx->buf[5 + plen] << 8);

        if (ariadna_crc16(&rx->buf[2], (uint16_t)(plen + 2)) == got) {
            rx->rx_ok++;
            rx->consume = want;
            if (payload) *payload = &rx->buf[4];
            if (len)     *len     = plen;
            return rx->buf[2];
        }

        rx->rx_crc++;
        ariadna_rx_resync(rx, 1);
    }
}

// =====================================================================
//  TRANSMIT RING
//
//  ---------------------------------------------------------------------
//  WHY THIS EXISTS
//  ---------------------------------------------------------------------
//  The RP2350's UART has a 32-byte hardware transmit FIFO. At 921600 baud
//  a byte takes 10.9 us to shift out, so a frame longer than 32 bytes
//  cannot be handed over in one go — something has to wait for the rest:
//
//      Master forwards a 94-byte nav_state @240 Hz
//          62 bytes past the FIFO x 10.9 us  =   673 us per frame
//          at 240 Hz                         =  16.2 % of a core
//
//      Navigation sends a 42-byte actuator @200 Hz
//          10 bytes past the FIFO            =   109 us per frame
//          at 200 Hz                         =   2.2 % of a core
//
//  A blocking write spends that time spinning. Worse than the wasted
//  cycles, on the Master those 673 us land INSIDE the forwarding path —
//  the one place in the vehicle where latency was deliberately minimised.
//  Forwarding the frame before parsing it saves microseconds; blocking on
//  the FIFO immediately afterwards gives back a millisecond.
//
//  So frames go into this ring instead, and DMA drains it into the UART
//  while the processor does something useful. The producer never waits.
//
//  For comparison, the arithmetic this module does — CRC plus the byte
//  parser — costs about 1 % of a core at full traffic. That is why there
//  is no DMA anywhere else in this project: everything else is already
//  cheap, and DMA that saves nothing only adds ways to be wrong.
//
//  ---------------------------------------------------------------------
//  The ring is kept HERE, with no hardware dependency, so it can be tested
//  on a workstation. The DMA binding lives in ariadna_uart_dma.h. An
//  off-by-one in this bookkeeping loses a servo command, which is not
//  something to discover on the pad.
//
//  Single producer, single consumer, both on the SAME core. The consumer
//  is a DMA channel that only ever reads, so no lock is needed — but the
//  ring must not be serviced from two cores.
// =====================================================================
#define ARIADNA_TX_RING_SZ   512               // must be a power of two
#define ARIADNA_TX_RING_MASK (ARIADNA_TX_RING_SZ - 1)

typedef struct {
    uint8_t  buf[ARIADNA_TX_RING_SZ];
    uint16_t head;       // producer writes here
    uint16_t tail;       // oldest byte not yet handed to the hardware
    uint16_t inflight;   // bytes currently being sent; tail is frozen mean-
                         // while, which is what protects them from the producer
    uint32_t sent;
    uint32_t dropped;    // frames refused because the ring was full
} ariadna_tx_ring_t;

static inline void ariadna_tx_init(ariadna_tx_ring_t *r)
{
    memset(r, 0, sizeof(*r));
}

static inline uint16_t ariadna_tx_used(const ariadna_tx_ring_t *r)
{
    return (uint16_t)((r->head - r->tail) & ARIADNA_TX_RING_MASK);
}

/**
 * Queue a complete frame. Returns 0 if it did not fit.
 *
 * All or nothing: a partially queued frame would be transmitted as a
 * truncated one, which costs the receiver a resync. Dropping it whole
 * costs one packet. Note that `used` is measured from tail, which has not
 * advanced past the in-flight bytes — so the region DMA is reading is
 * counted as occupied and can never be overwritten.
 */
static inline int ariadna_tx_push(ariadna_tx_ring_t *r,
                                  const uint8_t *frame, uint16_t n)
{
    if ((uint32_t)ariadna_tx_used(r) + n > ARIADNA_TX_RING_SZ - 1) {
        r->dropped++;
        return 0;
    }
    for (uint16_t i = 0; i < n; i++) {
        r->buf[r->head] = frame[i];
        r->head = (uint16_t)((r->head + 1) & ARIADNA_TX_RING_MASK);
    }
    return 1;
}

/**
 * Claim the next contiguous run for the hardware.
 *
 * Returns 0 when there is nothing to send or a transfer is still in
 * flight. The run stops at the end of the buffer, so a wrapped ring simply
 * takes two transfers — cheaper than the alternative of forcing frames to
 * be contiguous.
 */
static inline uint16_t ariadna_tx_next(ariadna_tx_ring_t *r, const uint8_t **out)
{
    if (r->inflight) return 0;

    uint16_t used = ariadna_tx_used(r);
    if (!used) return 0;

    uint16_t run = (uint16_t)(ARIADNA_TX_RING_SZ - r->tail);
    if (run > used) run = used;

    *out = &r->buf[r->tail];
    r->inflight = run;
    return run;
}

/** The hardware has finished the run claimed by ariadna_tx_next(). */
static inline void ariadna_tx_complete(ariadna_tx_ring_t *r)
{
    r->tail = (uint16_t)((r->tail + r->inflight) & ARIADNA_TX_RING_MASK);
    r->sent += r->inflight;
    r->inflight = 0;
}

/**
 * Copy a decoded payload into a typed struct, refusing a length mismatch.
 *
 * A frame can pass its CRC and still be the wrong shape — an old binary on
 * the other end of the link, most likely. Checking the length here means
 * that shows up as a dropped packet rather than as a struct read off the
 * end of the buffer.
 */
static inline int ariadna_unpack(const uint8_t *payload, uint8_t len,
                                 void *dst, size_t expect)
{
    if (len != expect) return 0;
    memcpy(dst, payload, expect);
    return 1;
}

// =====================================================================
//  Bidirectional LoRa TDMA (Sync Beacon + Uplink Commands, fw 3.34)
//
//  Every ARIADNA_LORA_WIN_PERIOD_MS (10 s) — aligned to UTC 10 s boundaries
//  when GPS UTC is available, or monotonic 10 s otherwise — the Rocket
//  pauses downlink TX and opens a 300 ms RX window. During an active
//  launch countdown, an extra mandatory 300 ms final-abort window ALWAYS
//  opens centered at T - 1.000 s (T - 1150 ms .. T - 850 ms).
//
//  How <= 5 ms time sync is achieved (works WITH or WITHOUT GPS):
//    1. Master MCU transmits a compact 28-byte ariadna_lora_sync_t beacon
//       at 1 Hz (and immediately after every RX window as an ACK, plus at
//       T-3 s / T-2 s), stamped with the exact `next_rx_in_ms` from TX start.
//    2. Ground Station receives it at local `gs_rx_ms` and computes:
//         gs_win_open_ms = gs_rx_ms + next_rx_in_ms - (airtime_us / 1000)
//       giving ~2 ms phase lock independent of absolute clock offsets.
//    3. If downlink fades, Ground Station falls back to PC UTC 10 s
//       boundaries matching Rocket's GPS UTC 10 s boundaries.
// =====================================================================
#define ARIADNA_LORA_WIN_PERIOD_MS   10000u   // periodic RX window interval
#define ARIADNA_LORA_WIN_DUR_MS        300u   // RX window duration (ms)
#define ARIADNA_LORA_FINAL_WIN_MS     1000u   // mandatory T-1 s final abort window center
#define ARIADNA_LORA_FINAL_HALF_MS     150u   // opens at T-1150 ms, closes at T-850 ms
#define ARIADNA_LORA_TX_GUARD_MS        70u   // stop downlink TX this far before RX window
#define ARIADNA_LORA_UL_OFFSET1_MS      55u   // GS 1st uplink TX offset inside 300 ms window
#define ARIADNA_LORA_UL_OFFSET2_MS     165u   // GS 2nd (redundant) TX offset for ABORT/CD
#define ARIADNA_UTC_UNKNOWN      0xFFFFFFFFu

#define ARIADNA_LORA_SYNC_MAGIC       0xA6u
#define ARIADNA_LORA_UPLINK_MAGIC     0xA9u
#define ARIADNA_LORA_PROTO_VER           1u

/** Ground Station -> Rocket uplink command IDs. */
typedef enum {
    ARIADNA_UL_NOP         = 0,  // ping / UTC time sync only
    ARIADNA_UL_LAUNCH_SOON = 1,  // "start je blizko": fresh PADREF + ready Rampa + alert
    ARIADNA_UL_COUNTDOWN   = 2,  // schedule launch in arg_ms (5 s .. 3600 s) via Rampa
    ARIADNA_UL_ABORT       = 3,  // immediate launch abort & Rampa disarm (highest priority)
    ARIADNA_UL_REBOOT      = 4,  // ground-only reboot (target: 0=all, 1=pos, 2=nav)
    ARIADNA_UL_PADREF      = 5,  // re-capture baro/GPS pad reference
    ARIADNA_UL_DISARM      = 6   // software disarm & cancel prepare
} ariadna_ul_cmd_t;

/** Safety confirmation tokens required for sensitive uplink commands. */
#define ARIADNA_UL_TOK_NONE      0x0000u
#define ARIADNA_UL_TOK_PREP      0x5052u
#define ARIADNA_UL_TOK_COUNTDOWN 0xD41Du
#define ARIADNA_UL_TOK_ABORT     0xAB07u
#define ARIADNA_UL_TOK_REBOOT    0x5E5Eu

/** Uplink command result codes echoed back in ariadna_lora_sync_t.last_cmd_rc. */
typedef enum {
    ARIADNA_ULRC_NONE          = 0,  // no command received yet
    ARIADNA_ULRC_OK            = 1,  // accepted and applied
    ARIADNA_ULRC_REJECT_FLIGHT = 2,  // refused: vehicle is in flight
    ARIADNA_ULRC_REJECT_STATE  = 3,  // refused: wrong mission state or Rocket fault
    ARIADNA_ULRC_REJECT_RAMPA  = 4,  // refused: Rampa offline / key off / no continuity / fault
    ARIADNA_ULRC_REJECT_TOKEN  = 5,  // refused: bad safety token or out-of-range arg
    ARIADNA_ULRC_ABORTED       = 6   // ABORT executed (countdown cancelled, Rampa disarmed)
} ariadna_ul_rc_t;

// --- ariadna_lora_sync_t.sync_flags ----------------------------------
#define ARIADNA_SYNCF_GPS_UTC      (1u << 0)  // Rocket has valid GPS UTC clock
#define ARIADNA_SYNCF_FINAL_WIN    (1u << 1)  // next_rx_in_ms points to T-1 s final abort window
#define ARIADNA_SYNCF_RAMPA_DETACH (1u << 2)  // Rampa I2C cleanly detached for liftoff
#define ARIADNA_SYNCF_LAUNCH_SOON  (1u << 3)  // PREPARE / launch-soon posture active
#define ARIADNA_SYNCF_CD_ACTIVE    (1u << 4)  // synchronized T-0 countdown active
#define ARIADNA_SYNCF_ROCKET_READY (1u << 5)  // Rocket Go/No-Go passes (POST+links+NAV_VALID)

// --- ariadna_lora_uplink_t.flags -------------------------------------
#define ARIADNA_ULF_FINAL_WIN      (1u << 0)  // sent inside the T-1 s final abort window
#define ARIADNA_ULF_RETRY          (1u << 1)  // redundant 2nd copy inside same window

#pragma pack(push, 1)
/** Rocket -> Ground Station LoRa sync/ACK/Rampa status packet (28 bytes). */
typedef struct {
    uint8_t  magic;            //  0  ARIADNA_LORA_SYNC_MAGIC (0xA6)
    uint8_t  version;          //  1  ARIADNA_LORA_PROTO_VER (1)
    uint16_t crc;              //  2  CRC-16 over bytes 4..27
    uint32_t rocket_t_ms;      //  4  Master MCU millis() at TX start
    uint32_t utc_ms;           //  8  UTC ms-of-day (ARIADNA_UTC_UNKNOWN if none)
    uint16_t next_rx_in_ms;    // 12  exact ms from TX start until next RX window opens
    uint16_t rx_dur_ms;        // 14  duration of that RX window (ms)
    int32_t  t_launch_rem_ms;  // 16  ms remaining until T-0 (-1 if no countdown)
    uint8_t  last_cmd_seq;     // 20  seq of last processed uplink command
    uint8_t  last_cmd_rc;      // 21  ariadna_ul_rc_t
    uint8_t  rampa_state;      // 22  ariadna_rampa_state_t (0=OFFLINE..7=FAULT)
    uint8_t  rampa_flags;      // 23  ARIADNA_RMP_*
    uint8_t  rampa_fault;      // 24  ARIADNA_RMPF_*
    uint8_t  sync_flags;       // 25  ARIADNA_SYNCF_*
    uint16_t rampa_vbat_mv;    // 26  Rampa battery voltage, mV
} ariadna_lora_sync_t;

/** Ground Station -> PC USB framed sync wrapper (30 bytes, ARIADNA_PKT_GS_SYNC). */
typedef struct {
    ariadna_lora_sync_t sync;
    int8_t              rssi;  // dBm
    int8_t              snr;   // dB
} ariadna_gs_sync_t;

/** Ground Station -> Rocket LoRa uplink command packet (20 bytes). */
typedef struct {
    uint8_t  magic;            //  0  ARIADNA_LORA_UPLINK_MAGIC (0xA9)
    uint8_t  version;          //  1  ARIADNA_LORA_PROTO_VER (1)
    uint8_t  seq;              //  2  command sequence number (1..255, wraps)
    uint8_t  cmd;              //  3  ariadna_ul_cmd_t
    uint32_t utc_ms;           //  4  GS UTC ms-of-day (ARIADNA_UTC_UNKNOWN if none)
    uint32_t arg_ms;           //  8  countdown remaining ms at TX start (or 0)
    uint16_t token;            // 12  ARIADNA_UL_TOK_*
    uint8_t  target;           // 14  reboot target (0..2) or Rampa pyro ch (1..3)
    uint8_t  flags;            // 15  ARIADNA_ULF_*
    uint16_t _pad;             // 16  0
    uint16_t crc;              // 18  CRC-16 over bytes 0..17
} ariadna_lora_uplink_t;
#pragma pack(pop)

ARIADNA_STATIC_ASSERT(sizeof(ariadna_lora_sync_t) == 28, "lora_sync layout changed");
ARIADNA_STATIC_ASSERT(sizeof(ariadna_gs_sync_t) == 30, "gs_sync layout changed");
ARIADNA_STATIC_ASSERT(sizeof(ariadna_lora_uplink_t) == 20, "lora_uplink layout changed");

static inline void ariadna_lora_sync_seal(ariadna_lora_sync_t *s)
{
    s->magic   = ARIADNA_LORA_SYNC_MAGIC;
    s->version = ARIADNA_LORA_PROTO_VER;
    s->crc     = ariadna_crc16(((const uint8_t *)s) + 4u, (uint16_t)(sizeof(*s) - 4u));
}

static inline int ariadna_lora_sync_decode(const uint8_t *buf, size_t n,
                                           ariadna_lora_sync_t *out)
{
    if (n != sizeof(*out)) return 0;
    ariadna_lora_sync_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (tmp.magic != ARIADNA_LORA_SYNC_MAGIC || tmp.version != ARIADNA_LORA_PROTO_VER)
        return 0;
    if (ariadna_crc16(buf + 4u, (uint16_t)(sizeof(tmp) - 4u)) != tmp.crc)
        return 0;
    *out = tmp;
    return 1;
}

static inline void ariadna_lora_uplink_seal(ariadna_lora_uplink_t *u)
{
    u->magic   = ARIADNA_LORA_UPLINK_MAGIC;
    u->version = ARIADNA_LORA_PROTO_VER;
    u->_pad    = 0;
    u->crc     = ariadna_crc16((const uint8_t *)u, (uint16_t)(sizeof(*u) - 2u));
}

static inline int ariadna_lora_uplink_decode(const uint8_t *buf, size_t n,
                                             ariadna_lora_uplink_t *out)
{
    if (n != sizeof(*out)) return 0;
    ariadna_lora_uplink_t tmp;
    memcpy(&tmp, buf, sizeof(tmp));
    if (tmp.magic != ARIADNA_LORA_UPLINK_MAGIC || tmp.version != ARIADNA_LORA_PROTO_VER)
        return 0;
    if (ariadna_crc16(buf, (uint16_t)(sizeof(tmp) - 2u)) != tmp.crc)
        return 0;
    *out = tmp;
    return 1;
}

/**
 * Compute ms until the next LoRa RX window opens.
 *
 * Uses UTC 10 s boundaries when `utc_valid`, otherwise `now_ms` 10 s
 * boundaries. When a launch countdown is active (`t_rem_ms > 0`), also
 * considers the mandatory final abort window opening at
 * `T - (ARIADNA_LORA_FINAL_WIN_MS + ARIADNA_LORA_FINAL_HALF_MS)` = T - 1150 ms
 * (centered at T - 1.000 s, closing at T - 850 ms), returning whichever
 * window comes first and setting `*is_final_win`.
 */
static inline uint32_t ariadna_lora_next_window_ms(uint32_t now_ms,
                                                   uint32_t utc_ms,
                                                   int utc_valid,
                                                   int32_t t_rem_ms,
                                                   int *is_final_win)
{
    const uint32_t base = utc_valid ? utc_ms : now_ms;
    const uint32_t rem  = base % ARIADNA_LORA_WIN_PERIOD_MS;
    uint32_t next_reg   = (rem == 0u) ? ARIADNA_LORA_WIN_PERIOD_MS
                                      : (ARIADNA_LORA_WIN_PERIOD_MS - rem);
    // Avoid scheduling a regular 10 s window overlapping the T-1 s final window
    // or within 800 ms of liftoff (when Rampa detaches).
    if (t_rem_ms > 0) {
        const int32_t reg_at_rem = t_rem_ms - (int32_t)next_reg;
        if (reg_at_rem < 1500 && reg_at_rem > -500)
            next_reg += ARIADNA_LORA_WIN_PERIOD_MS;
    }

    int final_w = 0;
    uint32_t best = next_reg;
    const int32_t final_open_rem = (int32_t)(ARIADNA_LORA_FINAL_WIN_MS + ARIADNA_LORA_FINAL_HALF_MS);
    if (t_rem_ms > final_open_rem) {
        const uint32_t to_final = (uint32_t)(t_rem_ms - final_open_rem);
        if (to_final < best) {
            best = to_final;
            final_w = 1;
        }
    }
    if (is_final_win) *is_final_win = final_w;
    return best;
}

#endif // ARIADNA_LINK_H
