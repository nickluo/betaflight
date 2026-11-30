/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software: you can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight is distributed in the hope that it
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#if defined(USE_CUSTOM_LINK)

#include <stdbool.h>
#include <stdint.h>

#include "common/time.h"

//
// Custom high-frequency bidirectional link to a companion computer (host).
//
// Frame format (all multi-byte fields little-endian):
//
//   0xEB 0x90 | MsgID u8 | Len u8 | SeqNum u8 | Payload (Len bytes) | CRC16 lo hi
//
// CRC-16-CCITT (poly 0x1021, MSB-first), init 0 (CRC-16/XMODEM), computed over
// MsgID + Len + SeqNum + Payload and appended little-endian.
//
// Downlink SeqNum is a single FC-side counter shared by all message ids so the
// host can detect the loss of any downlink frame. Uplink frames are sequenced
// by the command_seq field inside the control payload.
//
// All payload structs below are packed and must only be memcpy'd to/from the
// frame payload; big-endian hosts must deserialize field by field.
//

#define CUSTOM_LINK_SYNC1            0xEB
#define CUSTOM_LINK_SYNC2            0x90

#define CUSTOM_LINK_FRAME_OVERHEAD   7                     // sync(2) + msgId + len + seq + crc16
#define CUSTOM_LINK_MAX_PAYLOAD      80
#define CUSTOM_LINK_FRAME_MAX        (CUSTOM_LINK_FRAME_OVERHEAD + CUSTOM_LINK_MAX_PAYLOAD)

typedef enum {
    CUSTOM_LINK_MSG_FC_FAST        = 0x10,   // 200 Hz gyro/acc/attitude
    CUSTOM_LINK_MSG_FC_MEDIUM      = 0x11,   // 100 Hz baro/temperature/rc channels
    CUSTOM_LINK_MSG_FC_SLOW        = 0x12,   // 10 Hz battery/gps/flight mode
    CUSTOM_LINK_MSG_FC_MOTORS      = 0x13,   // 200 Hz mixer motor outputs (SITL)
    CUSTOM_LINK_MSG_FC_ODOMETRY    = 0x14,   // 100 Hz ARM-relative ENU odometry
    CUSTOM_LINK_MSG_FC_CLI         = 0x15,   // CLI setting read/write response (chunked)
    CUSTOM_LINK_MSG_FC_ESC_TELEMETRY = 0x16, // 100 Hz bidir-DShot ESC eRPM per motor
    CUSTOM_LINK_MSG_FC_ATTITUDE_INC = 0x17,  // simulator only: attitude increment just applied
    CUSTOM_LINK_MSG_HOST_CONTROL   = 0x20,   // 100-200 Hz control setpoints
    CUSTOM_LINK_MSG_HOST_IMU       = 0x21,   // >=200 Hz simulator IMU injection (SITL)
    CUSTOM_LINK_MSG_HOST_ENV       = 0x22,   // 10-50 Hz simulator baro/GPS injection (SITL)
    CUSTOM_LINK_MSG_HOST_RC        = 0x23,   // 50 Hz simulator RC channel injection (SITL)
    CUSTOM_LINK_MSG_HOST_CLI       = 0x24,   // CLI setting read/write request
    CUSTOM_LINK_MSG_HOST_TIMESYNC  = 0x30,   // time sync request (u64 T1)
    CUSTOM_LINK_MSG_FC_TIMESYNC    = 0x31,   // time sync response (T1, T2, T3)
} customLinkMsgId_e;

// 0x10 - 200 Hz IMU and attitude (24 bytes)
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // FC micros() timestamp
    int16_t gyro[3];            // filtered gyro, 0.1 deg/s (roll right +,
                                // pitch nose-down +, yaw CCW +)
    int16_t acc[3];             // accelerometer, 1 mg (FLU: X fwd, Y LEFT, Z up;
                                // level reads +1000 on Z)
    int16_t quat[4];            // attitude quaternion w,x,y,z, each x16384.
                                // Rotation body-FLU -> world-ENU: at level
                                // attitude the euler angles extracted from it
                                // keep the legacy semantics (roll right +,
                                // pitch NOSE-DOWN +, yaw 0 = east, CCW +) with
                                // no +/-90 deg pitch singularity. Level nose
                                // north encodes as (11585,0,0,11585).
} clPayloadFast_t;

// Optional 4-byte trailer of a 0x10 frame (frame length 28), simulator sessions with 0x21
// injection only: the controller clock reading of the attitude solution's last update. The
// attitude task runs at 100 Hz and this 200 Hz task reports it, so on alternate frames the
// attitude is one sensor-task period old: a host that compares it with the simulator truth
// needs that time to compare like with like.
typedef struct __attribute__((packed)) {
    uint32_t att_us;            // controller micros() of the last attitude update
} clPayloadFastAttTs_t;

// 0x11 - 100 Hz barometer, temperature, RC channels and link quality (47 bytes)
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // FC micros() timestamp
    uint32_t baro_pa;           // absolute pressure, Pa
    int32_t baro_alt_cm;        // barometric altitude, cm
    int16_t temp_cdeg;      // fused temperature, 0.01 degC: barometer
                                // sensor > IMU > ISA estimate (20 degC at sea
                                // level, -0.6 degC per 100 m climb)
    uint16_t rc[16];            // RC channel pulse widths, us (1000-2000)
    uint8_t rssi_pct;           // RC link quality, percent 0..100
} clPayloadMedium_t;

// 0x12 - 10 Hz power, GPS and survey status (36 bytes)
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // FC micros() timestamp
    uint16_t vbat_mv;           // battery voltage, mV
    int32_t current_ma;         // battery current, mA
    int16_t mah;                // consumed charge, mAh (saturated at 32767)
    uint8_t fix;                // 0 = no fix, 1 = fix (3D for ublox; 2D is not exposed)
    uint8_t sats;               // satellites in use
    int32_t lat_e7;             // latitude, deg * 1e7
    int32_t lon_e7;             // longitude, deg * 1e7
    int32_t alt_msl_cm;         // altitude above mean sea level, cm
    uint16_t gspeed_cms;        // ground speed, cm/s
    uint16_t course_cdeg;       // ground course, 0.01 deg
    uint32_t mode_flags;        // flightModeFlags (see flightModeFlags_e)
    uint16_t status;            // bit0 = armed, bit1 = failsafe active
} clPayloadSlow_t;

// 0x14 - 100 Hz, same sampling epoch for position, velocity, attitude and gyro (66 bytes).
// Sent only while armed with a 3D GPS fix, a GPS origin captured at ARM, and valid fusion.
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // FC telemetry sample timestamp
    uint16_t flags;
    uint16_t origin_id;         // increments on each successful ARM (wraps at 65536)
    int32_t position_cm[3];     // ENU, relative to the ARM position
    int16_t velocity_cms[3];    // ENU
    int16_t quat[4];            // attitude quaternion as 0x10 (FLU -> ENU, x16384)
    int16_t gyro_dps_x10[3];    // FLU body angular velocity
    float position_variance[3]; // m^2, ENU diagonal
    float velocity_variance[3]; // (m/s)^2, ENU diagonal
    int16_t arm_yaw_cdeg;       // yaw captured at ARM, CCW from North, [-18000, 18000]
} clPayloadOdometry_t;

#define CL_ODOM_GPS_3D_FIX           0x0001
#define CL_ODOM_ARM_ORIGIN          0x0002
#define CL_ODOM_ESTIMATE_VALID      0x0004
#define CL_ODOM_ARMED               0x0008
#define CL_ODOM_VALID_FLAGS         (CL_ODOM_GPS_3D_FIX | CL_ODOM_ARM_ORIGIN | CL_ODOM_ESTIMATE_VALID | CL_ODOM_ARMED)

_Static_assert(sizeof(clPayloadOdometry_t) == 66, "odometry payload size");

#define CL_STATUS_ARMED              0x0001
#define CL_STATUS_FAILSAFE           0x0002

// 0x20 - 100-200 Hz control command (20 bytes)
typedef struct __attribute__((packed)) {
    uint64_t host_ts_us;        // host monotonic timestamp at send time
    uint16_t cmd_seq;           // command sequence number
    uint8_t arm;                // 0 = request disarm, 1 = request arm
    uint8_t mode_req;           // 0 manual, 1 offboard MOTOR-DIRECT (bench: pure collective, PID differential bypassed;
                                //   honored only while the FC's custom_link_motor_direct gate is on, else treated as 0),
                                //   2 offboard rates, 3 offboard ANGLE (roll/pitch deg, yaw deg/s)
    uint16_t throttle;          // throttle, us-style 1000-2000 (clamped)
    int16_t rate_x10[3];        // roll/pitch/yaw rate targets, 0.1 deg/s,
                                // in the same frame as the 0x10 gyro: roll
                                // right +, pitch nose-down +, yaw CCW +
} clPayloadControl_t;

// 0x30 - time sync request (8 bytes)
typedef struct __attribute__((packed)) {
    uint64_t t1;                // host timestamp when the request was sent
} clPayloadTimesyncReq_t;

// 0x31 - time sync response (16 bytes)
typedef struct __attribute__((packed)) {
    uint64_t t1;                // T1 echoed from the request
    uint32_t t2_isr_us;         // FC micros() captured in the RX ISR when the request completed
    uint32_t t3_tx_us;          // FC micros() captured immediately before the response was sent
} clPayloadTimesyncResp_t;

//
// CLI setting read/write channel (0x24 up / 0x15 down). The host issues get/
// set/info commands against the Betaflight settings table - the same engine
// the serial CLI and MSP2_CLI_SETTING use - without opening a CLI session on
// the port. Writes are RAM-only (CLI "set" without "save") and range-checked
// exactly like the CLI; there is deliberately no armed guard, matching MSP.
//
// Responses longer than one frame are streamed as consecutive 0x15 chunks
// carrying offset/total_len so the host can reassemble and detect gaps; a
// new request replaces any response still in flight (last request wins).
//

#define CL_CLI_CMD_GET              0   // args = setting name -> "name = value"
#define CL_CLI_CMD_SET              1   // args = "name = value" -> readback on success
#define CL_CLI_CMD_INFO             2   // args = setting name -> metadata (type/min/max/values/default)
#define CL_CLI_CMD_BIND_RX          3   // no args -> "binding..." (same engine as CLI bind_rx)
#define CL_CLI_CMD_SAVE             4   // no args (or "noreboot") -> "saving...": persist, then reboot
#define CL_CLI_CMD_APPLY_PID        5   // "check" -> profile; "<index>" -> apply RAM PID at zero output

#define CL_CLI_STATUS_OK            0   // data[] carries response bytes (see flags)
#define CL_CLI_STATUS_ERR           1   // data[] carries a short error text

#define CL_CLI_FLAG_MORE            0x01    // more chunks follow for this req_id

#define CL_CLI_MAX_ARGS             (CUSTOM_LINK_MAX_PAYLOAD - 4)
#define CL_CLI_MAX_DATA             (CUSTOM_LINK_MAX_PAYLOAD - 8)

// 0x24 - host -> FC CLI request (4..64 bytes). args must be NUL-terminated
// within the frame payload; bytes after the terminator are ignored.
typedef struct __attribute__((packed)) {
    uint16_t req_id;            // echoed in every 0x15 response frame
    uint8_t cmd;                // CL_CLI_CMD_*
    uint8_t reserved;           // must be 0 (forward compatibility)
    char args[CUSTOM_LINK_MAX_PAYLOAD - 4];
} clPayloadCliReq_t;

// 0x15 - FC -> host CLI response (8..64 bytes)
typedef struct __attribute__((packed)) {
    uint16_t req_id;            // from the request
    uint16_t total_len;         // length of the complete response text
    uint16_t offset;            // offset of data[0] within the complete text
    uint8_t status;             // CL_CLI_STATUS_*
    uint8_t flags;              // CL_CLI_FLAG_* (MORE clear on the final chunk)
    char data[CUSTOM_LINK_MAX_PAYLOAD - 8];
} clPayloadCliResp_t;

typedef struct {
    uint16_t reqId;
    uint8_t cmd;
    char args[CUSTOM_LINK_MAX_PAYLOAD - 4 + 1];  // NUL-terminated copy
} clCliRequest_t;

// 0x16 - bidirectional DShot ESC telemetry, mechanical RPM per motor (22 bytes).
// Streamed at the medium task rate while the motor driver is enabled; with
// bidirectional DShot off (e.g. dshot_bidir = OFF), or before the first valid
// eRPM frame of a motor, that motor's valid bit is clear and rpm[] reads 0.
// The FC converts eRPM to mechanical rpm itself via the motor_poles setting
// (rpm = eRPM / (motor_poles / 2), the same conversion erpmToRpm() applies),
// so hosts never need the pole count.
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // FC micros() timestamp
    uint8_t count;              // number of reported motors
    uint8_t valid;              // bitmask: bit i = live RPM for motor i
    uint16_t rpm[8];            // mechanical RPM per motor, rounded
} clPayloadEscTelemetry_t;

_Static_assert(sizeof(clPayloadEscTelemetry_t) == 22, "esc telemetry payload size");

//
// Simulation frames (SITL). A simulator acting as the host replaces the real
// sensors: 0x21/0x22/0x23 feed the virtual sensor drivers (the same path the
// UDP FDM bridge uses on SITL targets) and 0x13 returns the mixer motor
// outputs. Axes/units mirror the telemetry frames above so a host can feed
// back what it once decoded. The Betaflight body conventions, confirmed
// end-to-end (closed loop) by src/test/sitl/sitl_custom_link_frames_test.py:
//
//   gyro   = FLU angular velocity, verbatim: roll right +, pitch nose-down +
//            (both are the FLU right-handed +axis rotation), yaw CCW +
//            (note fc/rc.c negates the yaw stick, so a positive 0x20 yaw
//            rate command yaws LEFT; stick-right = negative)
//   acc    = FLU specific force: X forward +, Y LEFT +, Z up + (+1 g level)
//   euler  roll right +, pitch nose-down + (FLU algebra), yaw right-handed
//          math angle (CCW +, 0 = north)
//
// gyro 0.1 deg/s, acc 1 mg. The quaternion is the Betaflight internal
// attitude quaternion (its euler extraction yields attitude.values above;
// relative to a plain FLU->world quaternion, the y and z components are
// negated); each component is scaled by 16384.
//

// 0x13 - mixer motor outputs (17 bytes)
typedef struct __attribute__((packed)) {
    uint8_t count;              // number of valid motor entries
    uint16_t motor[8];          // external motor values, us domain (as MSP_MOTOR)
} clPayloadMotors_t;

// 0x21 - simulator IMU injection (24 bytes)
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // simulator timestamp
    int16_t gyro[3];            // body angular rate, 0.1 deg/s
    int16_t acc[3];             // body specific force, 1 mg (level: z = +1000)
    int16_t quat[4];            // attitude quaternion w/x/y/z, x 16384
} clPayloadHostImu_t;

// Optional trailer of a 0x21 frame: 12 bytes after clPayloadHostImu_t (frame length 36).
// A rotation of the body that the frame's gyro does NOT carry because the simulator applied
// it in one step (collision ground lock, kinematics lock): the simulator's IMU reports only
// the kinematics twist. The rotation is DATED - it is the one missing at the attitude time
// att_us, in the body frame of that time - and the controller inserts it into its attitude
// solution at that time, once and exactly, not through the rate loop, and tells the host
// with a 0x17 frame. The gyro fields of every 0x21 and 0x10 frame stay the plain twist.
typedef struct __attribute__((packed)) {
    uint32_t att_us;            // controller clock: the attitude time it belongs to (a 0x10 trailer att_us)
    int16_t inc_cdeg[3];        // rotation vector, 0.01 deg, body axes at that time (same as gyro)
    uint16_t magic;             // CL_HOST_IMU_INC_MAGIC
} clPayloadHostImuInc_t;
#define CL_HOST_IMU_INC_MAGIC   0xA17CU

// 0x17 - an attitude increment was inserted into the controller's attitude solution (12 bytes)
typedef struct __attribute__((packed)) {
    uint32_t at_us;             // controller clock: the attitude time it belongs to; a strapdown integrator inserts it there
    int16_t inc_cdeg[3];        // the rotation, 0.01 deg, body axes at that time (same as gyro)
    int16_t reserved;           // 0
} clPayloadAttitudeInc_t;

// 0x22 - simulator environment injection (34 bytes)
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // simulator timestamp
    uint32_t baro_pa;           // absolute pressure, Pa
    int16_t temp_cdeg;          // temperature, 0.01 degC (0 = sensor default)
    int32_t lat_e7;             // latitude, deg * 1e7
    int32_t lon_e7;             // longitude, deg * 1e7
    int32_t alt_msl_cm;         // altitude above mean sea level, cm
    int16_t vel_ned[3];         // NED velocity, cm/s
    uint16_t gspeed_cms;        // ground speed, cm/s
    uint16_t course_cdeg;       // ground course, 0.01 deg
    uint8_t fix;                // 0 = no fix, 1 = 3D fix
    uint8_t sats;               // satellites in use
} clPayloadHostEnv_t;

// 0x23 - simulator RC channel injection (36 bytes)
typedef struct __attribute__((packed)) {
    uint32_t ts_us;             // simulator timestamp
    uint16_t rc[16];            // RC channel pulse widths, us (1000-2000)
} clPayloadHostRc_t;

typedef struct {
    uint8_t msgId;
    uint8_t len;
    uint8_t seq;
    uint8_t payload[CUSTOM_LINK_MAX_PAYLOAD];
} clFrame_t;

//
// Encoder
//

// Computes the CRC of a frame header+payload the way clEncodeFrame appends it.
uint16_t clCrc(const clFrame_t *frame);

// Encodes the wire attitude quaternion for 0x10/0x14: composes the Betaflight
// internal attitude quaternion (qIn, w first: body-FLU -> world-NWU, as
// exported by imuGetQuaternion) with a +90 deg earth-frame z rotation, giving
// body-FLU -> world-ENU, then scales each component by 16384 into out
// (constrained to int16). ZYX euler extraction of the result reproduces the
// legacy euler semantics exactly (roll right +, pitch nose-down +, yaw shifted
// +90 deg so 0 = east) while remaining continuous through +/-90 deg pitch.
// A non-finite input encodes as identity (16384,0,0,0).
void clQuatEncodeEnu(const float qIn[4], int16_t out[4]);

// Serializes one frame into out; returns the total frame size or 0 on error
// (payload too large or output buffer too small).
uint8_t clEncodeFrame(uint8_t msgId, uint8_t seq, const void *payload, uint8_t payloadLen, uint8_t *out, uint8_t outSize);

//
// CLI request/response helpers (pure logic, time-independent)
//

// Validates a HOST_CLI frame into a request. Fills out->reqId whenever the
// payload is at least two bytes (so a caller can still NAK a malformed
// request); returns false on bad length, missing terminator, unknown cmd or
// nonzero reserved.
bool clCliParseRequest(const clFrame_t *frame, clCliRequest_t *out);
bool clPidApplyIsSafe(bool armed, bool offboard, bool fresh, float throttle,
    const volatile float commandedRates[3], const float measuredRates[3]);

// Sizes and fills a response chunk header covering args[offset, offset+n) of
// a total_len-byte response; returns the 0x15 payload length (8 + n). n is
// clamped to CL_CLI_MAX_DATA and to the remaining bytes.
uint8_t clCliResponseHeader(clPayloadCliResp_t *resp, uint16_t reqId,
    uint16_t totalLen, uint16_t offset, uint8_t status, uint8_t n);

//
// Parser state machine
//
// Feed one received byte at a time together with a timestamp. Resynchronizes
// by preamble scanning, drops frames with an impossible length or a bad CRC,
// and resets on an inter-byte timeout. Valid frames are handed to handler with
// the timestamp of the byte that completed them (this is T2 for time sync).
//

typedef void (*clFrameHandler_t)(const clFrame_t *frame, timeUs_t frameCompleteUs, void *ctx);

typedef enum {
    CL_PARSER_SYNC1 = 0,
    CL_PARSER_SYNC2,
    CL_PARSER_HDR,
    CL_PARSER_PAYLOAD,
    CL_PARSER_CRC_LO,
    CL_PARSER_CRC_HI,
} clParserState_e;

typedef struct {
    uint8_t state;
    uint8_t hdrPos;
    uint8_t payloadPos;
    timeUs_t lastByteUs;
    timeUs_t interByteTimeoutUs;
    uint16_t crc;
    clFrame_t frame;
} clParser_t;

void clParserInit(clParser_t *parser, timeUs_t interByteTimeoutUs);
void clParserProcessByte(clParser_t *parser, uint8_t c, timeUs_t nowUs, clFrameHandler_t handler, void *ctx);

//
// Uplink control authority (pure logic, time injected for testability)
//

typedef enum {
    CL_EVENT_NONE = 0,
    CL_EVENT_ARM_REQUEST,       // host arm bit went 0 -> 1
    CL_EVENT_DISARM_REQUEST,    // host arm bit went 1 -> 0
} clEvent_e;

typedef enum {
    CL_AUTHORITY_NONE = 0,
    CL_AUTHORITY_API,
    CL_AUTHORITY_RC,
} clAuthority_e;

typedef struct {
    uint64_t lastHostTsUs;
    uint32_t lastFrameMs;
    uint16_t lastCmdSeq;
    uint8_t arm;
    uint8_t modeReq;
    uint16_t throttle;          // clamped to 1000-2000
    int16_t rateX10[3];
    bool haveFrame;
    clAuthority_e authority;
    uint32_t pilotModes;
    bool havePilotModes;
    bool apiRequestPending;
    bool apiBlocked;
    bool handoverArm;
    bool pilotArm;
    bool pilotDisarmed;
} clControlState_t;

void clControlReset(clControlState_t *state);

// Applies a (validated) host control frame. Only CUSTOM_LINK_MSG_HOST_CONTROL
// frames are accepted; returns the arm edge event, if any. allowMotorDirect
// gates mode_req=1 (motor-direct bench mode) - when false such frames degrade
// to manual and cannot grant offboard authority.
clEvent_e clControlApplyFrame(clControlState_t *state, const clFrame_t *frame, uint32_t nowMs,
    bool allowMotorDirect);

// True while the most recent control frame is younger than watchdogMs.
bool clControlIsFresh(const clControlState_t *state, uint32_t nowMs, uint16_t watchdogMs);

// pilotModes contains flight-mode boxes, excluding ARM and OFFBOARD.
void clControlUpdateAuthority(clControlState_t *state, uint32_t pilotModes,
    bool pilotModesValid, bool offboardSwitch, bool rescueSwitch, bool pilotArm, bool armed, bool fresh);
bool clControlModeRequested(const clControlState_t *state);
bool clControlHostArmActive(const clControlState_t *state, bool armed, bool fresh);

#endif // USE_CUSTOM_LINK
