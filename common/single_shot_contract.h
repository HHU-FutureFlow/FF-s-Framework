#ifndef SINGLE_SHOT_CONTRACT_H
#define SINGLE_SHOT_CONTRACT_H

#include <stdint.h>

/* The complete request/transport/loader logic is compiled, but live feeding
 * remains disabled until the dedicated launcher session is requested. */
#define SINGLE_SHOT_EXECUTION_ENABLED 0U
/* Independent sustained-fire path.  It does not reuse or remove the
 * sequence-counted single-shot path above. */
#define CONTINUOUS_FIRE_EXECUTION_ENABLED 1U
#define CONTINUOUS_FIRE_COMMAND_TIMEOUT_US 30000U
#define CONTINUOUS_FIRE_RATE_HZ (8.0f)

/* Temporary live-debug contract (2026-11-30): left-middle + right-down is
 * the sole firing permission and feeds at 8 Hz even when the upper computer
 * is stopped or sends control-only PVA.  Set this to 0 before competition;
 * the ordinary mode=2/mode=3 upper-computer fire contract remains compiled
 * below and needs no other source change. */
#define REMOTE_ONLY_DEBUG_CONTINUOUS_FIRE 1U

/* ReleaseTimingObservation transport is reserved but intentionally disabled.
 * Enabling a physical producer is a later calibration task; pure continuous
 * fire must not spend CAN bandwidth on empty observations. */
#define RELEASE_TIMING_OBSERVATION_ENABLED 0U

typedef struct
{
    uint8_t synced;
    uint8_t last_sequence;
} SingleShotSequenceState;

/* Consume a continuously repeated producer counter. Returns the number of
 * newly observed requests. reset_baseline is used while the producer is
 * explicitly disabled; max_recoverable_delta distinguishes a short link gap
 * from a producer reboot. No ACK or blocking handshake is required. */
static inline uint8_t SingleShotSequenceConsume(
    SingleShotSequenceState *state, uint8_t sequence,
    uint8_t reset_baseline, uint8_t max_recoverable_delta,
    uint8_t *resynchronized)
{
    uint8_t delta;
    *resynchronized = 0U;
    if (reset_baseline || !state->synced)
    {
        state->synced = 1U;
        state->last_sequence = sequence;
        return 0U;
    }

    delta = (uint8_t)(sequence - state->last_sequence);
    state->last_sequence = sequence;
    if (delta > max_recoverable_delta)
    {
        *resynchronized = 1U;
        return 0U;
    }
    return delta;
}

#endif
