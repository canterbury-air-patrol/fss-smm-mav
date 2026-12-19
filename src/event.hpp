#pragma once
#include "fmu-core-types.hpp"
#include "fmu-types.hpp"
#include "fss/fmu-fss-types.hpp"
#include "smm/smm-types.hpp"
#include <memory>
#include <variant>

struct ReachedPoint
{
    int point;
};
struct OtherAircraftReport
{
    PositionData pd;
};
struct Nudge
{
};

/* The autopilot restarted underneath the FMU while both links stayed up.
 * Distinct from MavCommsStatus: a typical ArduPilot reboot is a ~3s heartbeat
 * gap, well under the 5s link-down timeout, so neither the MAV comms status nor
 * the FSS connection changes — but the autopilot has lost its commanded mode
 * and its uploaded mission all the same. Carries nothing; the state machine
 * re-applies the state it already holds. */
struct MavAutopilotRestart
{
};

/* The autopilot's answer to an operator DISARM sent by IMAV::requestDisarm(),
 * from the MAV recv thread (its COMMAND_ACK) or the heartbeat thread (no reply
 * by the deadline). The state machine decides from it whether the DISARM took
 * effect, and the event loop acks the waiting command accordingly. */
struct MavDisarmResult
{
    /* The id IMAV::requestDisarm() returned for the DISARM this answers, so an
     * answer still queued behind a newer DISARM cannot be taken for the newer
     * one's. */
    uint64_t request_id{ 0 };
    DisarmResult result{ DisarmResult::no_reply };
};

/* An action produced by the SMM worker thread, fed back through the event queue
 * so it is applied on the event-loop thread. SmmLoadSearch is only applied while
 * the FMU is still searching or waiting for tasking, so a stale action that
 * raced a higher-priority command (rtl/terminate/latch) is simply dropped —
 * keeping the single-threaded state machine the sole arbiter of priority. SmmRtl
 * flows unconditionally into FMUStateMachine::SMMNewCommand, whose own priority
 * arbitration performs the equivalent suppression. */
struct SmmLoadSearch
{
    std::shared_ptr<SMMSearch> search;
};
struct SmmRtl
{
};

/* An operator-issued SMM command ('AS'/'MC' via smm_asset_last_command()), fed
 * back the same way: through the event queue to FMUStateMachine::SMMNewCommand,
 * whose existing priority arbitration resolves any conflict with an in-flight
 * acquire-failure RTL, keeping the state machine the sole decision maker rather
 * than SMM commanding it directly. */
struct SmmOperatorCommand
{
    SMMCommand command;
};

/* An FSS command together with the responder that acks its resolution back to
 * FSS. The responder is carried through the event queue so the ack is sent from
 * the same thread that runs the state machine, once the command resolves. */
struct FSSCommandEvent
{
    FSSCommand command{ fss_cmd_unknown };
    /* The goto/altitude target this command carries (default for commands that
     * carry none), delivered with the command so the state machine actions it
     * from the event rather than an FSS side-channel. */
    FSSCommandTarget target{};
    fss_command_ack_responder ack;
};

using event = std::variant<FSSCommandEvent, FSSCommsStatus, MavCommsStatus, MavAutopilotRestart, MavDisarmResult,
                           SMMSettings, PositionData, BatteryData, ReachedPoint, OtherAircraftReport, SmmLoadSearch,
                           SmmRtl, SmmOperatorCommand, Nudge>;
