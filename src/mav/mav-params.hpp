#pragma once
#include <cstdint>

/* How long (milliseconds) an operator DISARM waits for its answer -- a refusing
 * COMMAND_ACK, or an autopilot heartbeat showing it disarmed -- before it is
 * reported unanswered. Not a config option: ArduPilot answers a disarm at once
 * and heartbeats about once a second, so this only bounds how long the operator
 * waits to hear that no answer came. The heartbeat loop checks it about once a
 * second, later if its own send is held up by a slow link. */
inline constexpr uint32_t default_disarm_reply_timeout_ms = 3000;

/* Airframe / tuning parameters for the MAV connection, grouped into one struct so
 * the MAV and mav_connection constructors do not take a long list of same-typed
 * positional arguments (which is easy to transpose at a call site). The defaults
 * mirror the FmuConfig defaults; the App builds one of these from the loaded
 * config. */
struct MavParams
{
    /* Altitude a goto is flown at (metres AGL, relative to home), already clamped
     * to [altitude_floor_m, altitude_cap_m]. */
    uint16_t goto_altitude_m{ 50 };
    /* Regulatory altitude bounds (metres AGL) used to clamp commanded altitudes. */
    uint16_t altitude_floor_m{ 10 };
    uint16_t altitude_cap_m{ 122 };
    /* Intervals (microseconds) the autopilot is asked to stream position and
     * battery at. */
    uint32_t position_stream_interval_us{ 200000 };
    uint32_t battery_stream_interval_us{ 1000000 };
    /* Upper bound (milliseconds) on a MAV TCP connect attempt, and on a
     * blocking MAV send (SO_SNDTIMEO / TCP_USER_TIMEOUT) — see
     * mav_connection::connectWithTimeout()/connect_to_mav(). FmuConfig
     * stores these in seconds; the App that builds this struct converts
     * to milliseconds, matching the position/battery stream interval
     * fields' ms->us convention just above. */
    uint32_t mav_connect_timeout_ms{ 5000 };
    uint32_t mav_send_timeout_ms{ 2000 };
    /* See default_disarm_reply_timeout_ms. A field only so tests can shorten
     * it. */
    uint32_t disarm_reply_timeout_ms{ default_disarm_reply_timeout_ms };
};
