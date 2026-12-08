#ifndef GIMBAL_LINK_H
#define GIMBAL_LINK_H
#include <stdint.h>
#include <stddef.h>

/* Classic CAN1. W: gravity-aligned shared frame; B: chassis;
 * Y: yaw link; P: pitch/muzzle link (x forward, y left, z up).
 * SI on wire. No raw IMU stream, ACK, sequence, or reserved fields. */
#define GIMBAL_AIM_ID  0x350U
#define GIMBAL_POSE_ID 0x351U
#define GIMBAL_YAW_OBSERVATION_ID 0x353U
/* Reserved, disabled-by-default chassis->gimbal evidence frame.  Merely
 * defining this ABI creates no CAN traffic. */
#define GIMBAL_RELEASE_OBSERVATION_ID 0x354U
#define GIMBAL_LINK_PERIOD_US 20000U

enum { GIMBAL_LOADER_DISABLED = 255U };
enum { GIMBAL_LINK_DISABLED = 0, GIMBAL_LINK_WORLD = 1, GIMBAL_LINK_JOINT = 2 };
#pragma pack(push, 1)
typedef struct {
    int16_t yaw_position_q, yaw_velocity_q, yaw_acceleration_q;
    int16_t pitch_position_q, pitch_velocity_q, pitch_acceleration_q;
    uint16_t sample_age_us; /* filled at first enqueue; no shared clock needed */
    uint8_t mode;
} GimbalAimPacket; /* 15 + 4 framing bytes: three CAN frames */

typedef struct {
    float chassis_rotation_vector[3]; /* SO(3) rotation vector, rad; no redundant quaternion scalar */
    uint16_t yaw_encoder;       /* raw mechanical encoder, 0..8191 */
    uint16_t sample_age_us;
} GimbalPosePacket; /* 16 + 4 framing bytes: three CAN frames */

typedef struct {
    int16_t yaw_position_q,yaw_velocity_q;
    uint16_t sample_age_us;
} GimbalYawObservationPacket; /* one atomic classic-CAN frame */

typedef struct {
    float rate_hz;
    uint8_t mode; /* load_mode_e, or DISABLED; burst is a refreshed level */
    /* Monotonic single-shot request count. Repeated transport frames do not
     * create extra shots; a short link outage can recover the count delta. */
    uint8_t fire_request_sequence;
} LoaderPacket; /* only the loader is on the other board */
typedef struct {
    uint16_t event_sequence;
    /* Age of the physical observation at first enqueue.  The gimbal board
     * converts this to its own clock before forwarding it to the host. */
    uint16_t event_age_us;
    uint16_t sigma_us;
    uint8_t source;        /* ReleaseObservationSource */
    uint8_t confidence_q8; /* 0..255 */
} ReleaseObservationPacket;
enum {
    RELEASE_OBSERVATION_REFEREE = 1U,
    RELEASE_OBSERVATION_FRICTION_DECEL = 2U,
    RELEASE_OBSERVATION_LOADER_FEEDBACK = 3U,
    RELEASE_OBSERVATION_FUSED = 4U
};
typedef struct {
    float vx_m_s,vy_m_s,wz_rad_s,offset_rad;
    uint8_t mode;
} ChassisDrivePacket;
/* Actual wheel-derived body twist, never the commanded drive velocity.
 * Chassis motor feedback is sampled before CAN publication. CANComm rewrites
 * sample_age_us at first enqueue; receiver converts it to its local clock. */
typedef struct {
    float vx_m_s,vy_m_s,wz_rad_s,residual_m2_s2;
    uint16_t sample_age_us;
    uint8_t valid;
} ChassisWheelPacket;
#pragma pack(pop)
_Static_assert(sizeof(GimbalAimPacket) == 15, "aim wire ABI");
_Static_assert(sizeof(GimbalPosePacket) == 16, "pose wire ABI");
_Static_assert(sizeof(GimbalYawObservationPacket) == 6, "yaw observation wire ABI");
_Static_assert(sizeof(LoaderPacket) == 6, "loader wire ABI");
_Static_assert(sizeof(ReleaseObservationPacket) == 8, "release observation wire ABI");
_Static_assert(sizeof(ChassisDrivePacket) == 17, "drive wire ABI");
_Static_assert(sizeof(ChassisWheelPacket) == 19, "wheel wire ABI");
#endif
