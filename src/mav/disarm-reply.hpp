#pragma once

#include <cstdint>
#include <optional>

#include <ardupilotmega/mavlink.h>

#include "../fmu-core-types.hpp"

/* What a COMMAND_ACK from the autopilot says about an outstanding operator
 * DISARM, or nullopt when it says nothing about one.
 *
 * Only an ack for MAV_CMD_COMPONENT_ARM_DISARM counts, and only one addressed to
 * this FMU (its system and component) or to nobody in particular: the FMU
 * usually reaches the autopilot through MAVProxy, which forwards acks for
 * other ground stations' and components' commands too, and an ack for someone
 * else's disarm must not settle ours. A target of 0 is accepted because
 * MAVLink 1 acks carry no target at all and parse as 0, and ArduPilot before
 * about 4.1 leaves it 0 too: against such firmware another ground station's
 * or component's ARM/DISARM ack, arriving while ours is outstanding, can
 * settle it.
 *
 * Because of that last gap, and because an ack can be lost, the caller takes
 * only refused as an answer; accepted is confirmed by the autopilot's heartbeat
 * showing it disarmed (mav_connection's HEARTBEAT handling).
 *
 * MAV_RESULT_IN_PROGRESS is not an answer yet. Every other result except
 * MAV_RESULT_ACCEPTED means the autopilot did not disarm -- for an unforced
 * disarm in flight, ArduPilot answers MAV_RESULT_FAILED. To a disarm when
 * already disarmed it answers MAV_RESULT_ACCEPTED. */
inline auto
disarm_reply_from_ack (const mavlink_command_ack_t &ack, uint8_t own_sys_id, uint8_t own_comp_id)
    -> std::optional<DisarmResult>
{
    if (ack.command != MAV_CMD_COMPONENT_ARM_DISARM)
    {
        return std::nullopt;
    }
    if (ack.target_system != 0 && ack.target_system != own_sys_id)
    {
        return std::nullopt;
    }
    if (ack.target_component != 0 && ack.target_component != own_comp_id)
    {
        return std::nullopt;
    }
    if (ack.result == MAV_RESULT_IN_PROGRESS)
    {
        return std::nullopt;
    }
    return ack.result == MAV_RESULT_ACCEPTED ? DisarmResult::accepted : DisarmResult::refused;
}
