#include "addr-resolve.hpp"
#include "altitude-units.hpp"
#include "battery-voltage.hpp"
#include "disarm-reply.hpp"
#include "failsafe-params.hpp"
#include "internal.hpp"
#include "latlon-encoding.hpp"
#include "mav-comms.hpp"
#include "mav.hpp"
#include "mission-plan.hpp"
#include "smm/search-altitude.hpp"
#include "util.hpp"
#include "velocity.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <ardupilotmega/mavlink.h>

constexpr int BUFFER_LEN = 2048;

constexpr uint8_t SYS_ID = 200;
constexpr uint8_t COMP_ID = 1;
/* The SYSID_MYGCS check (failsafe-params.hpp) warns when the autopilot's GCS
 * failsafe is watching a system id other than the one we heartbeat as. It
 * needs the value in a header; this keeps the copy honest. */
static_assert (SYS_ID == fmu_gcs_sys_id, "the SYSID_MYGCS check must expect the system id we actually heartbeat as");

/* The autopilot this FMU talks to. Every direct command (mode, arm/disarm,
 * terminate, altitude, stream requests) targets this system/component pair;
 * only mission traffic differs (see MISSION_TARGET_SYS_ID below). */
constexpr uint8_t TARGET_SYS_ID = 1;
constexpr uint8_t TARGET_COMP_ID = 1;
/* Mission upload (MISSION_COUNT, mission items, MISSION_SET_CURRENT) targets
 * sysid 0 rather than TARGET_SYS_ID — a deliberate ArduPilot-ism (broadcast
 * mission upload accepted by whichever system is listening), not an
 * oversight; kept distinct from TARGET_SYS_ID so a future change to one
 * cannot accidentally also move the other. */
constexpr uint8_t MISSION_TARGET_SYS_ID = 0;
constexpr mavlink_channel_t MAV_RECV_CHANNEL = MAVLINK_COMM_0;
constexpr mavlink_channel_t MAV_SEND_CHANNEL = MAVLINK_COMM_1;

void
mav_connection::sendHeartBeat ()
{
    mavlink_message_t msg;
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_heartbeat_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0,
                                     MAV_STATE_ACTIVE);
    this->sendMavLinkMsgLocked (&msg);
}

void
mav_connection::heartbeat_loop ()
{
    constexpr uint64_t heartbeat_timeout_ms = 5000;
    while (!this->stopping)
    {
        bool fd_open = this->fd.load () != -1;
        if (fd_open)
        {
            this->sendHeartBeat ();
        }
        /* This loop is the single authority for the MAV comms status: it edge-
         * triggers the callback on every up<->down change. mav_comms_ok holds the
         * last reported state, initialised to "up" to match the state machine's
         * optimistic default, so the first down observation (no link / no
         * heartbeat yet at cold start) reports a failure and corrects it. A real
         * heartbeat then reports the link back up. Keeping the report in one place
         * also means the callback is only ever invoked from this thread. */
        uint64_t now = current_timestamp_ms ();
        /* An operator DISARM the autopilot never answered must still resolve:
         * the operator is waiting on it. Checked here because this loop is the
         * connection's only timer. */
        this->checkDisarmReplyDeadline (now);
        uint64_t last_heartbeat = this->last_heartbeat_ts.load ();
        bool up = mav_comms_is_up (fd_open, now, last_heartbeat, heartbeat_timeout_ms);
        if (up != this->mav_comms_ok.load ())
        {
            this->mav_comms_ok.store (up);
            if (!up)
            {
                this->logger.log (LogLevel::warning, std::string ("Autopilot link down (")
                                                         + (fd_open ? "no heartbeat" : "no link")
                                                         + ") — MAV comms failure");
                /* Deliberately no `broken = true` here. Reporting the link down
                 * and retiring the socket are different decisions on different
                 * evidence — see the level-triggered check below, which is where
                 * a half-open link is flagged. */
                /* A goto's MISSION_COUNT can reach the autopilot with the rest
                 * of the upload (request-driven) never completing if the link
                 * then drops. The state machine does re-drive the goto once
                 * the link is back — the up edge re-enters fmu_state_goto and
                 * commandGoto() starts a fresh upload — but nothing between
                 * here and there would report that the goto was doing nothing
                 * in the meantime, so make that gap visible rather than
                 * silent. */
                bool goto_upload_lost;
                {
                    std::lock_guard<std::mutex> state_lk{ this->state_lock };
                    goto_upload_lost = this->goto_ack_pending;
                    this->goto_ack_pending = false;
                }
                if (goto_upload_lost)
                {
                    this->logger.log (LogLevel::warning,
                                      "MAV link lost with a goto mission upload in flight (MISSION_COUNT sent, "
                                      "no MISSION_ACK) — the goto did not take effect");
                }
            }
            if (this->mav_comms_cb)
            {
                this->mav_comms_cb (up ? MavCommsStatus::ok : MavCommsStatus::failure);
            }
        }
        /* Whether to retire the socket is checked on every pass, not on the down
         * edge above, because the two decisions no longer coincide: the down edge
         * fires on the loop's very first pass after a connect (nothing has been
         * heard from a socket that is milliseconds old), which is exactly when the
         * socket must NOT be retired, and by the time the silence has genuinely
         * lasted a timeout the edge has long since been consumed. A level check
         * costs one comparison per second and cannot miss the transition.
         *
         * Only flag it here — attemptReconnect() (the reconnector thread, the sole
         * owner of actual teardown; see docs/threading.md) tears it down and dials
         * a fresh connection on its next pass. */
        if (mav_link_should_retire (fd_open, now, last_heartbeat, this->connected_since_ts.load (),
                                    heartbeat_timeout_ms))
        {
            /* exchange, so the warning is emitted once per retire rather than on
             * every pass until the reconnector gets to it — and stays silent when
             * another path (a failed send, the recv thread's EOF) already flagged
             * the connection and logged its own, more specific, reason. */
            if (!this->broken.exchange (true))
            {
                this->logger.log (LogLevel::warning,
                                  "Autopilot link silent for longer than the heartbeat timeout — retiring "
                                  "the socket so the reconnector can dial a fresh connection");
            }
        }
        std::unique_lock<std::mutex> lk (this->heartbeat_mutex);
        this->heartbeat_cv.wait_for (lk, std::chrono::seconds (1), [this] { return this->stopping.load (); });
    }
}

void
mav_connection::sendADSB (uint32_t icao_address, double lat, double lng, double altitude_m, uint8_t altitude_type,
                          uint16_t heading, uint16_t hor_vel, uint16_t ver_vel, char *callsign, uint8_t emitter_type,
                          uint8_t tslc, uint16_t flags, uint16_t squawk)
{
    mavlink_message_t msg;
    /* ADSB_VEHICLE.altitude is millimetres; PositionData carries metres. */
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_adsb_vehicle_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, icao_address, degrees_to_degE7 (lat),
                                        degrees_to_degE7 (lng), altitude_type, metres_to_mav_mm (altitude_m), heading,
                                        hor_vel, static_cast<int16_t> (ver_vel), callsign, emitter_type, tslc, flags,
                                        squawk);
    this->sendMavLinkMsgLocked (&msg);
}

void
mav_connection::warnUnresolvedMode (MavModeCommand command)
{
    this->logger.log (LogLevel::warning, std::string (mav_mode_command_name (command))
                                             + " command received before the autopilot type is known (no heartbeat "
                                               "yet); deferring");
}

auto
mav_connection::invalidateInFlightUploadLocked () -> bool
{
    bool was_in_flight = this->goto_ack_pending || this->search_loading;
    if (this->search_loading)
    {
        /* The abandoned search never reached search_loaded, so there is no
         * completed mission to resume; drop the reference so a later
         * MISSION_REQUEST for the abandoned upload's sequence numbers finds
         * nothing to serve rather than reusing it. A search that was
         * already loaded (search_loaded, not search_loading) keeps its
         * `search` reference — only the `search_loaded` flag below is
         * cleared for it, same as every other clear_search_loaded caller,
         * because control has left whatever mission was active. */
        this->search = nullptr;
    }
    this->goto_active = false;
    this->goto_ack_pending = false;
    this->search_loading = false;
    this->search_loaded = false;
    return was_in_flight;
}

void
mav_connection::logUploadInvalidated (const std::string &action_name)
{
    this->logger.log (LogLevel::warning, action_name
                                             + " invalidated an in-flight goto/search mission upload; its "
                                               "MISSION_ACK, if it arrives, will be ignored");
}

void
mav_connection::logUploadSuperseded ()
{
    this->logger.log (LogLevel::info, "a replacement mission upload superseded an in-flight goto/search mission "
                                      "upload; its MISSION_ACK, if it arrives, will be ignored");
}

void
mav_connection::logUploadDropped (MavModeCommand command, UploadDropCause cause)
{
    if (cause == UploadDropCause::supersede)
    {
        this->logUploadSuperseded ();
        return;
    }
    this->logUploadInvalidated (mav_mode_command_name (command));
}

auto
mav_connection::setFlightMode (uint8_t fmode) -> bool
{
    mavlink_message_t msg;
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_set_mode_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, TARGET_SYS_ID,
                                    MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_AUTO_ENABLED
                                        | MAV_MODE_FLAG_GUIDED_ENABLED | MAV_MODE_FLAG_STABILIZE_ENABLED
                                        | MAV_MODE_FLAG_MANUAL_INPUT_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED,
                                    fmode);
    return this->sendMavLinkMsgLocked (&msg);
}

auto
mav_connection::setResolvedMode (MavModeCommand command, bool clear_search_loaded, UploadDropCause cause) -> bool
{
    auto sys = this->systems.findExistingSystem (TARGET_SYS_ID);
    std::optional<uint8_t> fmode = resolve_mav_mode (sys != nullptr ? sys->getAutoPilotType () : 0, command);
    if (!fmode.has_value ())
    {
        bool upload_invalidated = false;
        {
            std::lock_guard<std::mutex> lk{ this->state_lock };
            this->pending_mode_command = command;
            /* The decision to take control has been made even though the SET_MODE
             * itself is deferred; an in-flight upload must not survive to complete
             * once a heartbeat resolves and replays it. */
            if (clear_search_loaded)
            {
                upload_invalidated = this->invalidateInFlightUploadLocked ();
            }
        }
        warnUnresolvedMode (command);
        if (upload_invalidated)
        {
            this->logUploadDropped (command, cause);
        }
        /* Deferred, not transmitted: replayPendingMode() re-sends it once the
         * autopilot type is known, so the deferral recovers itself without
         * the caller's help — which is just as well, since nothing upstream
         * acts on the result any more. Still report not-sent: it is the truth
         * about what reached the wire, and claiming a send that did not happen
         * would mislead any future caller that starts reading it. */
        return false;
    }
    bool sent = this->setFlightMode (*fmode);
    bool upload_invalidated = false;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->pending_mode_command.reset ();
        if (clear_search_loaded)
        {
            upload_invalidated = this->invalidateInFlightUploadLocked ();
        }
    }
    if (upload_invalidated)
    {
        this->logUploadDropped (command, cause);
    }
    return sent;
}

void
mav_connection::replayPendingMode (uint8_t autopilot_type)
{
    std::optional<MavModeCommand> command;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        command = this->pending_mode_command;
    }
    if (!command.has_value ())
    {
        return;
    }
    std::optional<uint8_t> fmode = resolve_mav_mode (autopilot_type, *command);
    if (!fmode.has_value ())
    {
        return;
    }
    this->setFlightMode (*fmode);
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        if (this->pending_mode_command == command)
        {
            this->pending_mode_command.reset ();
        }
        if (*command != MavModeCommand::auto_mode)
        {
            this->search_loaded = false;
        }
    }
}

auto
mav_connection::commandRTL () -> bool
{
    return this->setResolvedMode (MavModeCommand::rtl, true);
}

auto
mav_connection::commandRTLForUpload () -> bool
{
    return this->setResolvedMode (MavModeCommand::rtl, true, UploadDropCause::supersede);
}

auto
mav_connection::sendUnforcedDisarm () -> bool
{
    mavlink_message_t msg;
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_command_long_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, TARGET_SYS_ID, TARGET_COMP_ID,
                                        MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0);
    return this->sendMavLinkMsgLocked (&msg);
}

auto
mav_connection::commandDisARM () -> bool
{
    bool sent = this->sendUnforcedDisarm ();
    bool upload_invalidated;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        upload_invalidated = this->invalidateInFlightUploadLocked ();
    }
    if (upload_invalidated)
    {
        this->logUploadInvalidated ("disarm");
    }
    return sent;
}

auto
mav_connection::requestDisarm () -> std::optional<uint64_t>
{
    /* Arm the wait before transmitting: the autopilot can answer before the
     * send returns, and that answer must find the request outstanding. A repeat
     * request while one is outstanding takes a new id and restarts the
     * deadline.
     *
     * Deliberately not commandDisARM(): that also abandons any mission upload
     * in progress, which is right once the aircraft has disarmed (the accepted
     * path re-enters fmu_state_disarmed, whose actionState() calls it) but
     * wrong for a DISARM the autopilot refuses in flight, after which the goto
     * or search must carry on. */
    uint64_t request_id;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->disarm_reply_pending = true;
        this->disarm_reply_deadline_ms = no_disarm_deadline;
        this->disarm_accept_acked = false;
        request_id = ++this->disarm_request_id;
    }
    const bool sent = this->sendUnforcedDisarm ();
    std::lock_guard<std::mutex> lk{ this->state_lock };
    /* A reply may already have settled it while the send returned; then there
     * is nothing left to time out. */
    const bool still_waiting = this->disarm_reply_pending && this->disarm_request_id == request_id;
    if (sent)
    {
        if (still_waiting)
        {
            /* The reply window opens once the request is on the wire. */
            this->disarm_reply_deadline_ms = current_timestamp_ms () + this->disarm_reply_timeout_ms;
        }
        return request_id;
    }
    /* Never sent: the caller learns of the failure from the return value. A
     * heartbeat showing the aircraft already disarmed may have settled it
     * meanwhile and reported accepted under request_id; the state machine never
     * stored that id, so it discards the report. */
    if (still_waiting)
    {
        this->disarm_reply_pending = false;
    }
    return std::nullopt;
}

void
mav_connection::settleDisarmRequest (DisarmResult result)
{
    uint64_t request_id;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        if (!this->disarm_reply_pending)
        {
            return;
        }
        this->disarm_reply_pending = false;
        request_id = this->disarm_request_id;
    }
    this->reportDisarmResult (request_id, result);
}

void
mav_connection::checkDisarmReplyDeadline (uint64_t now_ms)
{
    uint64_t request_id;
    bool accept_acked;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        if (!this->disarm_reply_pending || now_ms < this->disarm_reply_deadline_ms)
        {
            return;
        }
        this->disarm_reply_pending = false;
        request_id = this->disarm_request_id;
        accept_acked = this->disarm_accept_acked;
    }
    const std::string window = std::to_string (this->disarm_reply_timeout_ms) + " ms";
    this->logger.log (
        LogLevel::warning,
        accept_acked ? "The autopilot acked DISARM accepted but its heartbeat still showed it armed after " + window
                     : "No reply from the autopilot to DISARM within " + window);
    this->reportDisarmResult (request_id, DisarmResult::no_reply);
}

void
mav_connection::noteDisarmAcceptAcked ()
{
    std::lock_guard<std::mutex> lk{ this->state_lock };
    if (this->disarm_reply_pending)
    {
        this->disarm_accept_acked = true;
    }
}

void
mav_connection::reportDisarmResult (uint64_t request_id, DisarmResult result)
{
    if (this->disarm_result_cb)
    {
        this->disarm_result_cb (request_id, result);
    }
}

auto
mav_connection::commandGoto (Point p) -> bool
{
    mavlink_message_t msg;
    // RTL the aircraft so we can load a mission
    this->commandRTLForUpload ();
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->goto_position = p;
        this->goto_active = true;
        this->search_loaded = false;
    }
    bool sent;
    {
        std::lock_guard<std::mutex> lk (this->send_lock);
        mavlink_msg_mission_count_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID,
                                             TARGET_COMP_ID, mission_count_for (0, MissionPlanMode::go_to),
                                             MAV_MISSION_TYPE_MISSION, 0);
        /* The goto is a mission upload: report whether its opening MISSION_COUNT
         * reached the autopilot (the rest is request-driven). A true return is
         * weaker here than for the single-packet mode commands — it says the
         * upload started, not that the goto took effect — and the state machine
         * discards the result either way (FMUStateMachine::actionState()), so
         * the warning logged below is the only place a failed goto becomes
         * visible. */
        sent = this->sendMavLinkMsgLocked (&msg);
    }
    if (sent)
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->goto_ack_pending = true;
    }
    else
    {
        this->logger.log (LogLevel::warning,
                          "goto MISSION_COUNT failed to send (MAV link down); goto did not take effect");
    }
    return sent;
}

auto
mav_connection::commandManual () -> bool
{
    return this->setResolvedMode (MavModeCommand::manual, true);
}

auto
mav_connection::commandHold () -> bool
{
    return this->setResolvedMode (MavModeCommand::hold, true);
}

void
mav_connection::commandAuto ()
{
    this->setResolvedMode (MavModeCommand::auto_mode, false);
}

auto
mav_connection::commandAltitude (uint32_t alt) -> bool
{
    mavlink_message_t msg;
    /* alt is feet (the FSS wire unit). Convert to metres and clamp into the
     * regulatory [floor, cap] range so a direct operator altitude command
     * cannot fly above the ceiling — or below the floor — that the search and
     * goto altitudes already honour. */
    float alt_m = static_cast<float> (clamp_command_altitude (alt, this->altitude_floor_m, this->altitude_cap_m));

    /* MAV_CMD_DO_CHANGE_ALTITUDE:
       Param 1: Altitude (float, meters)
       Param 2: Frame (MAV_FRAME_GLOBAL_RELATIVE_ALT = 3)
    */
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_command_long_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, TARGET_SYS_ID, TARGET_COMP_ID,
                                        MAV_CMD_DO_CHANGE_ALTITUDE, 0, alt_m, MAV_FRAME_GLOBAL_RELATIVE_ALT, 0, 0, 0, 0,
                                        0);
    return this->sendMavLinkMsgLocked (&msg);
}

auto
mav_connection::commandForceDisARM () -> bool
{
    constexpr float force_magic = 21196.0f;
    mavlink_message_t msg;
    bool sent;
    {
        std::lock_guard<std::mutex> lk (this->send_lock);
        mavlink_msg_command_long_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, TARGET_SYS_ID, TARGET_COMP_ID,
                                            MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, force_magic, 0, 0, 0, 0, 0);
        sent = this->sendMavLinkMsgLocked (&msg);
    }
    bool upload_invalidated;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        upload_invalidated = this->invalidateInFlightUploadLocked ();
    }
    if (upload_invalidated)
    {
        this->logUploadInvalidated ("force-disarm");
    }
    return sent;
}

auto
mav_connection::commandTerminate () -> bool
{
    mavlink_message_t msg;
    bool sent;
    {
        std::lock_guard<std::mutex> lk (this->send_lock);
        mavlink_msg_command_long_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, TARGET_SYS_ID, TARGET_COMP_ID,
                                            MAV_CMD_DO_FLIGHTTERMINATION, 0, 1, 0, 0, 0, 0, 0, 0);
        sent = this->sendMavLinkMsgLocked (&msg);
    }
    bool upload_invalidated;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        upload_invalidated = this->invalidateInFlightUploadLocked ();
    }
    if (upload_invalidated)
    {
        this->logUploadInvalidated ("terminate");
    }
    return sent;
}

void
mav_connection::send_waypoint (uint16_t seq, uint8_t mission_type)
{
    constexpr int acceptable_radius = 5;
    mavlink_message_t msg;
    bool local_goto_active;
    bool local_search_loading;
    Point local_goto_position;
    std::shared_ptr<SMMSearch> local_search;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        local_goto_active = this->goto_active;
        local_search_loading = this->search_loading;
        local_goto_position = this->goto_position;
        local_search = this->search;
    }
    /* Only reply while an upload is genuinely open. goto_active/search_loading
     * are exactly what a newer safety-critical mode invalidates when it takes
     * control mid-upload; once cleared, a request that still references the
     * abandoned upload's sequence numbers must not be served from `search`,
     * which can still be non-null (an unrelated, already- resumable search)
     * even though no upload is open. */
    if (!local_goto_active && !local_search_loading)
    {
        return;
    }

    /* In goto mode there is no search, and the point count is irrelevant to the
     * goto layout anyway; read the count without copying the point vector. */
    std::size_t num_points = local_search != nullptr ? static_cast<std::size_t> (local_search->getPointsCount ()) : 0;
    MissionPlanMode mode = local_goto_active ? MissionPlanMode::go_to : MissionPlanMode::search;
    MissionItem item = mission_item_for (seq, num_points, mode);

    std::lock_guard<std::mutex> lk (this->send_lock);
    switch (item.kind)
    {
        case MissionItemKind::rtl:
            mavlink_msg_mission_item_int_pack_chan (
                SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID, TARGET_COMP_ID,
                seq,                           /* Which waypoint is this */
                MAV_FRAME_GLOBAL_RELATIVE_ALT, /* Use altitude relative to the home point */
                MAV_CMD_NAV_RETURN_TO_LAUNCH,  /* Return home */
                0,                             /* Not the current point */
                0,                             /* Auto continue: No */
                0, 0, 0, 0, 0, 0, 0,           /* Parameters ignored */
                mission_type);
            break;
        case MissionItemKind::goto_point:
            /* The scaled int32 lat/lon legitimately sit next to the float altitude in this MAVLink message;
             * clang-tidy's swapped-arguments heuristic cannot tell them apart. */
            // NOLINTNEXTLINE(bugprone-swapped-arguments)
            mavlink_msg_mission_item_int_pack_chan (
                SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID, TARGET_COMP_ID,
                seq,                                                    /* Which waypoint is this */
                MAV_FRAME_GLOBAL_RELATIVE_ALT,                          /* Use altitude relative to the home point */
                MAV_CMD_NAV_WAYPOINT,                                   /* Navigate to a point */
                0,                                                      /* This waypoint is the current target */
                1,                                                      /* Auto continue */
                0,                                                      /* Hold time: 0s */
                acceptable_radius,                                      /* Accept radius: m */
                0,                                                      /* Pass radius: 0m */
                NAN,                                                    /* Yaw: NaN for dont care */
                degrees_to_degE7 (local_goto_position.getLatitude ()),  /* Latitude */
                degrees_to_degE7 (local_goto_position.getLongitude ()), /* Longitude */
                static_cast<float> (this->goto_altitude_m),             /* Altitude (m AGL) */
                mission_type);
            break;
        case MissionItemKind::takeoff:
            /* Most versions of ArduPilot ignore the zeroth mission command, so we need to send the first one twice */
            mavlink_msg_mission_item_int_pack_chan (
                SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID, TARGET_COMP_ID,
                seq,                                                    /* Which waypoint is this */
                MAV_FRAME_GLOBAL_RELATIVE_ALT,                          /* Use altitude relative to the home point */
                MAV_CMD_NAV_TAKEOFF,                                    /* Take off and climb */
                (seq == 1 && local_search->getCurrentPointIdx () == 0), /* Are we at the beginning of the search */
                1,                                                      /* Auto continue: No */
                5,                                                      /* Pitch/climb angle (plane only) */
                0,                                                      /* Ignored */
                0,                                                      /* Ignored */
                0,                                                      /* Yaw angle */
                0,                                                      /* Latitude */
                0,                                                      /* Longitude */
                local_search->getAltitude (),                           /* Altitude */
                mission_type);
            break;
        case MissionItemKind::search_point:
        {
            /* Load each point of the search, the first 2 mission items are setup, so the seq is offset */
            Point p = local_search->getPoint (item.point_index);
            /* The scaled int32 lat/lon legitimately sit next to the float altitude in this MAVLink message;
             * clang-tidy's swapped-arguments heuristic cannot tell them apart. */
            // NOLINTNEXTLINE(bugprone-swapped-arguments)
            mavlink_msg_mission_item_int_pack_chan (
                SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID, TARGET_COMP_ID,
                seq,                           /* Which waypoint is this */
                MAV_FRAME_GLOBAL_RELATIVE_ALT, /* Use altitude relative to the home point */
                MAV_CMD_NAV_WAYPOINT,          /* Navigate to a point */
                (local_search->getCurrentPointIdx () == static_cast<int> (item.point_index)), /* The current target? */
                1,                                                                            /* Auto continue */
                0,                                                                            /* Hold time: 0s */
                acceptable_radius,                                                            /* Accept radius: m */
                0,                                                                            /* Pass radius: 0m */
                NAN,                                               /* Yaw: NaN for dont care */
                degrees_to_degE7 (p.getLatitude ()),               /* Latitude */
                degrees_to_degE7 (p.getLongitude ()),              /* Longitude */
                static_cast<float> (local_search->getAltitude ()), /* Altitude (m) */
                mission_type);
            break;
        }
    }
    this->sendMavLinkMsgLocked (&msg);
}

void
mav_connection::setCurrentWP (uint16_t seq)
{
    mavlink_message_t msg;
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_mission_set_current_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID,
                                               TARGET_COMP_ID, seq);
    this->sendMavLinkMsgLocked (&msg);
}

void
mav_connection::mission_ack (bool accepted)
{
    bool goto_set_current = false;
    bool search_set_current = false;
    bool stale_ack = false;
    uint16_t search_seq = 0;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        /* Correlate the ack with an upload that is still genuinely pending:
         * goto_active alone is long-lived (nothing clears it once an upload
         * completes, so it cannot prove *this* ack belongs to a mission still
         * allowed to complete). goto_ack_pending is the narrower "opening
         * MISSION_COUNT sent, no ack processed yet" signal, and is exactly
         * what a newer safety-critical mode invalidates mid-upload
         * (invalidateInFlightUploadLocked()), so it is the sole gate here.
         * This upload's lifecycle ends with this ack either way — accepted or
         * rejected — so goto_active must not outlive it either, or a later
         * stale/duplicate ack (or an abandoned request for its now-closed
         * sequence numbers) could still be actioned or served. */
        bool goto_was_pending = this->goto_ack_pending;
        this->goto_ack_pending = false;
        if (goto_was_pending)
        {
            this->goto_active = false;
            if (accepted)
            {
                goto_set_current = true;
            }
        }
        if (this->search_loading)
        {
            this->search_loading = false;
            if (accepted)
            {
                this->search_loaded = true;
                search_set_current = true;
                if (this->search != nullptr)
                {
                    /* getCurrentPointIdx is a search-point index; the autopilot
                     * needs the mission sequence number, which is offset past the
                     * two setup/takeoff items. */
                    search_seq = search_point_mission_seq (this->search->getCurrentPointIdx ());
                }
            }
            else
            {
                this->search = nullptr;
            }
        }
        /* An accepted ack that neither branch consumed is either a duplicate/
         * retransmitted delivery for an upload already completed, or one
         * invalidated by a newer safety-critical mode while still in flight —
         * both must be logged and ignored, never actioned. */
        stale_ack = accepted && !goto_set_current && !search_set_current;
    }
    if (stale_ack)
    {
        this->logger.log (LogLevel::warning,
                          "accepted MISSION_ACK ignored — no goto/search upload was genuinely pending "
                          "(superseded by a newer safety-critical mode, already completed, or a duplicate delivery)");
    }
    if (goto_set_current)
    {
        /* Select the freshly-uploaded mission item before engaging AUTO. ArduPilot
         * can otherwise race the mode change against its post-upload mission
         * current reset and stay in the previous mode. */
        this->setCurrentWP (0);
        this->commandAuto ();
    }
    if (search_set_current)
    {
        /* Keep the search-resume path in the same post-upload order as goto. */
        this->setCurrentWP (search_seq);
        this->commandAuto ();
    }
}

auto
mav_connection::uploadSearch (const std::shared_ptr<SMMSearch> &t_search) -> bool
{
    /* Enter RTL while loading the search */
    this->commandRTLForUpload ();
    /* Load the existing search into the FC, and jump to the current target point */
    /* Tell the FC how many items there are: 2 setup slots, the N search points,
     * and one RTL terminator (mission_count_for). The count must include the RTL
     * slot, otherwise the FC never requests it and the search has no return-home
     * item at the end. */
    mavlink_message_t msg;
    std::size_t count;
    const std::size_t num_points = static_cast<std::size_t> (t_search->getPointsCount ());
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->goto_active = false;
        /* A pending goto upload is superseded by this search upload, not lost
         * to a link drop; nothing to warn about. */
        this->goto_ack_pending = false;
        this->search_loaded = false;
        /* The RTL above displaced whatever upload was still open, and a search
         * upload takes its `search` down with it — including, when this call
         * is itself the second load of a search whose first upload is still
         * unacked, the very one being uploaded here. Re-establish it from the
         * caller's own reference rather than trusting the member to have
         * survived: this upload is for t_search by definition, and
         * send_waypoint() dereferences `search` unguarded for every item of a
         * loading search, so search_loading must never be set while `search` is
         * null. */
        this->search = t_search;
        this->search_loading = true;
        count = mission_count_for (num_points, MissionPlanMode::search);
        /* MISSION_COUNT is a 16-bit field. A real search has a handful of
         * waypoints so this never trips, but log if it ever does rather than
         * silently uploading a truncated mission with no idea why. */
        if (count > UINT16_MAX)
        {
            this->logger.log (LogLevel::warning, "search has " + std::to_string (num_points)
                                                     + " waypoints; mission count " + std::to_string (count)
                                                     + " exceeds the 16-bit MAVLink field and will be truncated");
        }
    }
    bool sent;
    {
        std::lock_guard<std::mutex> lk (this->send_lock);
        mavlink_msg_mission_count_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, MISSION_TARGET_SYS_ID,
                                             TARGET_COMP_ID, static_cast<uint16_t> (count), MAV_MISSION_TYPE_MISSION,
                                             0);
        /* Report whether the opening MISSION_COUNT reached the autopilot; the
         * remaining items are request-driven. */
        sent = this->sendMavLinkMsgLocked (&msg);
    }
    if (!sent)
    {
        /* Nothing upstream reads the result — the state machine re-drives a
         * search once the link is back — so, as for the equivalent goto
         * failure, this line is the only place the gap becomes visible. */
        this->logger.log (LogLevel::warning,
                          "search MISSION_COUNT failed to send (MAV link down); the search was not loaded");
    }
    return sent;
}

void
mav_connection::loadSearch (const std::shared_ptr<SMMSearch> &t_search)
{
    bool need_reload = false;
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        if (this->search != t_search || !this->search_loaded)
        {
            this->search = t_search;
            need_reload = (this->search != nullptr);
        }
    }
    if (need_reload)
    {
        this->uploadSearch (t_search);
    }
}

void
mav_connection::requestStream (int sysid, int compid, uint32_t command, uint32_t interval)
{
    mavlink_message_t msg;
    std::lock_guard<std::mutex> lk (this->send_lock);
    mavlink_msg_command_long_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, sysid, compid,
                                        MAV_CMD_SET_MESSAGE_INTERVAL, 0, static_cast<float> (command),
                                        static_cast<float> (interval), 0, 0, 0, 0, 1);
    this->sendMavLinkMsgLocked (&msg);
}

void
mav_connection::checkFailsafeConfig (uint8_t autopilot_type)
{
    for (const auto &check : expected_failsafe_params (autopilot_type, this->term_action))
    {
        /* param_id is a fixed 16-byte field, not a NUL-terminated C string;
         * mavlink_msg_param_request_read_pack_chan always reads 16 bytes from
         * the pointer it is given, so a source shorter than that (every name
         * here is) must first be copied into a buffer that size, zero-padded
         * (pack_fixed_width_field(), mav-comms.hpp) — same idiom as
         * sendADSB()'s callsign handling in mav.cpp. Passing check.name
         * directly would be an out-of-bounds read. */
        char param_id_buf[MAVLINK_MSG_PARAM_REQUEST_READ_FIELD_PARAM_ID_LEN];
        pack_fixed_width_field (param_id_buf, sizeof (param_id_buf), check.name);
        mavlink_message_t msg;
        std::lock_guard<std::mutex> lk (this->send_lock);
        mavlink_msg_param_request_read_pack_chan (SYS_ID, COMP_ID, MAV_SEND_CHANNEL, &msg, TARGET_SYS_ID,
                                                  TARGET_COMP_ID, param_id_buf, /*param_index=*/-1);
        this->sendMavLinkMsgLocked (&msg);
    }
}

void
mav_connection::checkFailsafeParamReply (const std::string &param_id, float value)
{
    auto sys = this->systems.findExistingSystem (TARGET_SYS_ID);
    if (!sys)
    {
        return;
    }
    auto params = expected_failsafe_params (sys->getAutoPilotType (), this->term_action);
    auto match = std::find_if (params.begin (), params.end (),
                               [&] (const FailsafeParamCheck &check) { return param_id == check.name; });
    /* Each check judges its own value: an enable flag says the failsafe
     * fires, not what it does when it does, so "nonzero" is not a sufficient
     * test for every param here. See FailsafeParamCheck on why the predicates
     * compare floats exactly. */
    if (match != params.end () && !match->accept (value))
    {
        /* Name the value that was actually read: the warnings say what is wrong
         * with the configuration, and an operator fixing it needs to see what
         * the autopilot is currently holding. Params here are integers/enums/
         * bitmasks carried as float, so render them as integers when they are
         * whole and fall back to the raw value if one ever is not. */
        std::string value_text = std::isfinite (value) && value == std::trunc (value)
                                     ? std::to_string (static_cast<long> (value))
                                     : std::to_string (value);
        this->logger.log (LogLevel::warning, param_id + "=" + value_text + " on the autopilot: " + match->warning);
    }
}

auto
mav_connection::isFromAutopilot (const mavlink_message_t *msg) -> bool
{
    if (msg->sysid == TARGET_SYS_ID)
    {
        return true;
    }
    /* Component ID is deliberately not restricted here: nothing else in this
     * file pins the autopilot to a single component (requestStream targets
     * whichever compid's message completed setup), so sysid alone is the
     * vehicle-identity boundary worth enforcing. */
    this->logger.log (LogLevel::debug, "Ignoring MAVLink msg id " + std::to_string (msg->msgid) + " from sysid "
                                           + std::to_string (msg->sysid) + " (not the configured autopilot system "
                                           + std::to_string (TARGET_SYS_ID) + ")");
    return false;
}

void
mav_connection::noteTimeBootMs (uint32_t time_boot_ms)
{
    if (time_boot_ms == 0)
    {
        /* MAVLink's "field not populated" value, not an uptime. Discard it
         * outright rather than let it overwrite a good baseline below — a sender
         * that never fills the field would otherwise erase the only evidence a
         * later restart is detected against. */
        return;
    }
    if (autopilot_restarted (this->last_time_boot_ms, time_boot_ms, autopilot_restart_margin_ms))
    {
        this->handleAutopilotRestart ();
    }
    /* Record unconditionally, including the post-restart value: the counter
     * starts again from the reboot, so the new (lower) reading is the one later
     * samples must be compared against. */
    this->last_time_boot_ms = time_boot_ms;
}

void
mav_connection::handleAutopilotRestart ()
{
    this->logger.log (LogLevel::warning,
                      "Autopilot restart detected (time_boot_ms went backwards) — re-requesting streams and "
                      "re-applying commanded state");
    /* The reboot discarded the SET_MESSAGE_INTERVAL overrides and the
     * failsafe-config answers; re-arm both latches so the next message from the
     * autopilot re-issues them. */
    this->systems.resetAllSetup ();
    /* It also discarded the uploaded mission, so this end's belief about what is
     * loaded is now wrong. Clearing it is what lets the re-applied state
     * genuinely re-upload: SMM's resume path treats loadSearch as a no-op while
     * search_loaded still claims the mission is on the autopilot. */
    bool upload_lost = false;
    {
        std::lock_guard<std::mutex> lk (this->state_lock);
        upload_lost = this->invalidateInFlightUploadLocked ();
    }
    if (upload_lost)
    {
        this->logUploadInvalidated ("an autopilot restart");
    }
    if (this->autopilot_restart_cb)
    {
        this->autopilot_restart_cb ();
    }
}

void
mav_connection::processMavLinkMsg (mavlink_message_t *msg, mavlink_status_t *status __attribute__ ((unused)))
{
    auto sys = this->systems.findSystem (msg->sysid);
    /* ensure this component is registered (find-or-create side effect); the
     * returned component object is not needed here. */
    (void)sys->findComponent (msg->compid);

    if (!sys->isSetup ())
    {
        if (msg->sysid == TARGET_SYS_ID)
        {
            /* Request the position and battery streams at the configured
             * intervals (microseconds; defaults are 200ms position / 1s
             * battery). Restricted to the autopilot system: any other system
             * whose first message arrives on this link (e.g. another GCS)
             * would only ignore or NAK the request. */
            this->requestStream (msg->sysid, msg->compid, MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                                 this->position_stream_interval_us);
            this->requestStream (msg->sysid, msg->compid, MAVLINK_MSG_ID_BATTERY_STATUS,
                                 this->battery_stream_interval_us);
            /* GPS fix health does not need to be faster than the battery cadence,
             * so reuse it rather than adding a new config key. */
            this->requestStream (msg->sysid, msg->compid, MAVLINK_MSG_ID_GPS_RAW_INT, this->battery_stream_interval_us);
        }
        sys->setupComplete ();
    }

    switch (msg->msgid)
    {
        case MAVLINK_MSG_ID_HEARTBEAT:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* Record the autopilot metadata BEFORE the receipt timestamp. The
             * comms-up signal is driven off last_heartbeat_ts by heartbeat_loop(),
             * the single owner of the comms status; recording the type first means
             * "link up" implies the FMU can already resolve airframe-specific
             * commands, so a command issued the instant the link comes up is not
             * needlessly deferred. */
            uint8_t autopilot_type = mavlink_msg_heartbeat_get_type (msg);
            sys->setAutoPilotMode (autopilot_type);
            sys->setFlightMode (mavlink_msg_heartbeat_get_custom_mode (msg));
            /* The autopilot's armed state is what an operator DISARM's answer
             * rests on: disarmed while one is outstanding means it took effect
             * (or the aircraft was already disarmed, which ArduPilot accepts
             * too), whatever became of the ack. Only the flight controller's
             * own heartbeat counts: a gimbal or companion computer sharing the
             * autopilot's system id also heartbeats, with no armed flag and
             * MAV_AUTOPILOT_INVALID. */
            if (mavlink_msg_heartbeat_get_autopilot (msg) != MAV_AUTOPILOT_INVALID
                && (mavlink_msg_heartbeat_get_base_mode (msg) & MAV_MODE_FLAG_SAFETY_ARMED) == 0)
            {
                this->settleDisarmRequest (DisarmResult::accepted);
            }
            this->last_heartbeat_ts.store (current_timestamp_ms ());
            this->replayPendingMode (autopilot_type);
            if (!sys->checkedFailsafeFor (autopilot_type))
            {
                this->checkFailsafeConfig (autopilot_type);
                sys->markFailsafeCheckedFor (autopilot_type);
            }
        }
        break;
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* GLOBAL_POSITION_INT is the fastest stream carrying the autopilot's
             * uptime, so it is the primary restart detector. */
            this->noteTimeBootMs (mavlink_msg_global_position_int_get_time_boot_ms (msg));
            /* New position data */
            int32_t lat = mavlink_msg_global_position_int_get_lat (msg);
            int32_t lng = mavlink_msg_global_position_int_get_lon (msg);
            int32_t alt = mavlink_msg_global_position_int_get_alt (msg);
            int32_t relative_alt = mavlink_msg_global_position_int_get_relative_alt (msg);
            double latd = degE7_to_degrees (lat);
            double lngd = degE7_to_degrees (lng);
            uint16_t heading = mavlink_msg_global_position_int_get_hdg (msg);
            int16_t vx = mavlink_msg_global_position_int_get_vx (msg);
            int16_t vy = mavlink_msg_global_position_int_get_vy (msg);
            int16_t vz = mavlink_msg_global_position_int_get_vz (msg);
            uint16_t vh = horizontal_velocity (vx, vy);
            {
                std::lock_guard<std::mutex> lk (this->state_lock);
                this->last_position = Point (latd, lngd);
            }
            /* GLOBAL_POSITION_INT itself has no fix-validity field (it is just the
             * EKF's estimate); GPS_RAW_INT.fix_type is the autopilot's own signal
             * for whether that estimate is backed by a real GPS fix. */
            bool fix_valid = this->gps_fix_type >= GPS_FIX_TYPE_2D_FIX;
            /* GLOBAL_POSITION_INT.alt is millimetres; PositionData carries metres.
             * relative_alt is AGL (the frame altitude_cap_m uses), distinct from
             * alt (MSL) — plumbed through separately for the altitude-cap breach
             * check; see PositionData::alt_agl_m. */
            this->report_position (latd, lngd, mav_mm_to_metres (alt), heading, vh, vz, fix_valid,
                                   mav_mm_to_metres (relative_alt));
        }
        break;
        case MAVLINK_MSG_ID_BATTERY_STATUS:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* Battery Status */
            int32_t current_consumed = mavlink_msg_battery_status_get_current_consumed (msg);
            int8_t remaining = mavlink_msg_battery_status_get_battery_remaining (msg);
            uint16_t voltages[10] = { 0 };
            mavlink_msg_battery_status_get_voltages (msg, voltages);
            this->report_battery_status (remaining, current_consumed, battery_pack_voltage_v (voltages[0]));
        }
        break;
        case MAVLINK_MSG_ID_MISSION_ITEM_REACHED:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* Reached a new waypoint, update the current search progress */
            uint16_t seq = mavlink_msg_mission_item_reached_get_seq (msg);
            this->report_reached (seq);
        }
        break;
        case MAVLINK_MSG_ID_MISSION_REQUEST:
        {
            if (this->isFromAutopilot (msg) && mavlink_msg_mission_request_get_target_system (msg) == SYS_ID
                && mavlink_msg_mission_request_get_target_component (msg) == COMP_ID)
            {
                /* Getting asked for a specific point in mission */
                uint16_t seq = mavlink_msg_mission_request_get_seq (msg);
                uint8_t mt = mavlink_msg_mission_request_get_mission_type (msg);
                this->send_waypoint (seq, mt);
            }
        }
        break;
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        {
            if (this->isFromAutopilot (msg) && mavlink_msg_mission_request_int_get_target_system (msg) == SYS_ID
                && mavlink_msg_mission_request_int_get_target_component (msg) == COMP_ID)
            {
                /* Getting asked for a specific point in mission */
                uint16_t seq = mavlink_msg_mission_request_int_get_seq (msg);
                uint8_t mt = mavlink_msg_mission_request_int_get_mission_type (msg);
                this->send_waypoint (seq, mt);
            }
        }
        break;
        case MAVLINK_MSG_ID_MISSION_ACK:
        {
            if (this->isFromAutopilot (msg) && mavlink_msg_mission_ack_get_target_system (msg) == SYS_ID
                && mavlink_msg_mission_ack_get_target_component (msg) == COMP_ID)
            {
                /* Our mission was acknowledged */
                this->mission_ack (mavlink_msg_mission_ack_get_type (msg) == MAV_MISSION_ACCEPTED);
            }
        }
        break;
        case MAVLINK_MSG_ID_GPS_RAW_INT:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* The autopilot's own no-fix/2D/3D health indicator, tracked for
             * the next GLOBAL_POSITION_INT's fix-validity flag. */
            this->gps_fix_type = mavlink_msg_gps_raw_int_get_fix_type (msg);
        }
        break;
        case MAVLINK_MSG_ID_SYSTEM_TIME:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* Nothing here consumes the autopilot's clock; SYSTEM_TIME is
             * handled purely as a second source of time_boot_ms, so a restart is
             * still detected when the position stream is not flowing (no fix, or
             * the stream request lost to an earlier reboot). */
            this->noteTimeBootMs (mavlink_msg_system_time_get_time_boot_ms (msg));
        }
        break;
        case MAVLINK_MSG_ID_PARAM_VALUE:
        {
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            /* param_id is a fixed 16-byte field, NOT guaranteed NUL-terminated
             * on the wire (a full 16-char name has no terminator) — same
             * over-read hazard as STATUSTEXT's text field below. */
            char param_id_buf[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1] = { 0 };
            mavlink_msg_param_value_get_param_id (msg, param_id_buf);
            /* ArduPilot always transmits param_value as float on the wire,
             * regardless of the declared param_type, including for
             * integer/bool params like AFS_ENABLE. */
            float value = mavlink_msg_param_value_get_param_value (msg);
            this->checkFailsafeParamReply (param_id_buf, value);
        }
        break;
        case MAVLINK_MSG_ID_COMMAND_ACK:
        {
            /* Only the answer to an operator DISARM is acted on; every other
             * command this FMU sends is judged by its effect (the mode in the
             * next heartbeat, the mission handshake), not by its ack. */
            if (!this->isFromAutopilot (msg))
            {
                break;
            }
            mavlink_command_ack_t ack;
            mavlink_msg_command_ack_decode (msg, &ack);
            auto reply = disarm_reply_from_ack (ack, SYS_ID, COMP_ID);
            /* A refusal settles it. An ACCEPTED ack does not: the next
             * heartbeat showing the aircraft disarmed does (see the HEARTBEAT
             * case), so an ack that cannot be attributed to us (older firmware
             * sends targetless acks) can never report a disarm that did not
             * happen. */
            if (reply == DisarmResult::refused)
            {
                this->settleDisarmRequest (*reply);
            }
            else if (reply == DisarmResult::accepted)
            {
                this->noteDisarmAcceptAcked ();
            }
        }
        break;
        case MAVLINK_MSG_ID_ADSB_VEHICLE:
        case MAVLINK_MSG_ID_COLLISION:
        case MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN:
        case MAVLINK_MSG_ID_SYS_STATUS:
        case MAVLINK_MSG_ID_TIMESYNC:
        case MAVLINK_MSG_ID_SCALED_PRESSURE2:
        case MAVLINK_MSG_ID_HOME_POSITION:
        case MAVLINK_MSG_ID_COMMAND_LONG:
        case MAVLINK_MSG_ID_AIRSPEED_AUTOCAL:
        case MAVLINK_MSG_ID_MISSION_CURRENT:
        case MAVLINK_MSG_ID_CAMERA_FEEDBACK:
        case MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT:
        case MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT:
        case MAVLINK_MSG_ID_HWSTATUS:
        case MAVLINK_MSG_ID_WIND:
        case MAVLINK_MSG_ID_AOA_SSA:
        case MAVLINK_MSG_ID_TERRAIN_REPORT:
        case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
        case MAVLINK_MSG_ID_VIBRATION:
        case MAVLINK_MSG_ID_EKF_STATUS_REPORT:
        case MAVLINK_MSG_ID_ATTITUDE:
        case MAVLINK_MSG_ID_AHRS:
        case MAVLINK_MSG_ID_AHRS2:
        case MAVLINK_MSG_ID_AHRS3:
        case MAVLINK_MSG_ID_SCALED_PRESSURE:
        case MAVLINK_MSG_ID_RAW_IMU:
        case MAVLINK_MSG_ID_SCALED_IMU2:
        case MAVLINK_MSG_ID_SCALED_IMU3:
        case MAVLINK_MSG_ID_SIM_STATE:
        case MAVLINK_MSG_ID_RC_CHANNELS:
        case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW:
        case MAVLINK_MSG_ID_VFR_HUD:
        case MAVLINK_MSG_ID_SIMSTATE:
        case MAVLINK_MSG_ID_MEMINFO:
        case MAVLINK_MSG_ID_SENSOR_OFFSETS:
        case MAVLINK_MSG_ID_TERRAIN_REQUEST:
        case MAVLINK_MSG_ID_POWER_STATUS:
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
        case MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4:
            break;
        case MAVLINK_MSG_ID_STATUSTEXT:
        {
            /* The STATUSTEXT text field is a fixed 50 bytes and is NOT guaranteed
             * NUL-terminated on the wire (a full 50-char message has no
             * terminator). Size the buffer one larger and zero-initialise it so
             * the trailing byte is always 0; get_text() writes only the 50 field
             * bytes, leaving that terminator intact. Printing the raw field
             * directly would over-read past the copied bytes. */
            char text_buf[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN + 1] = { 0 };
            mavlink_msg_statustext_get_text (msg, text_buf);
            this->logger.log (LogLevel::info, std::string ("Status: ") + text_buf);
        }
        break;
        default:
            /* A genuinely unrecognised message id (everything we expect is
             * enumerated above). Keep it to a single concise debug-level line —
             * the old multi-field stdout dump fanned out across the operator
             * console and, for any unexpected high-rate stream, would behave as
             * a firehose at the default log level too. */
            this->logger.log (LogLevel::debug, "unhandled MAVLink msg id " + std::to_string (msg->msgid) + " from sys "
                                                   + std::to_string (msg->sysid) + " comp "
                                                   + std::to_string (msg->compid));
    }
}

/* Resolve the MAV endpoint to every address worth dialling, best first.
 *
 * AF_UNSPEC deliberately: which family reaches the autopilot is a property of
 * the deployment, not something this end should decide. What that costs is that
 * a name can answer with several addresses, so the result is a list and
 * connect_to_mav() tries them in turn -- see addr-resolve.hpp for why using only
 * the first is a permanent failure rather than a slow one.
 *
 * An empty return means "nothing to dial", from either a resolver failure or a
 * result with no usable IPv4/IPv6 address in it; both are logged here, since the
 * caller cannot tell them apart and a silent return is exactly the failure this
 * change is about. */
static auto
resolve_mav_endpoints (const std::string &addr, uint16_t port, ILogger &logger) -> std::vector<sockaddr_storage>
{
    struct addrinfo hints = {};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;

    /* Null service: the port is configuration (mav_port), not part of the name
     * being resolved, so it is written into each result by sockaddr_endpoints(). */
    struct addrinfo *ai = nullptr;
    int rc = getaddrinfo (addr.c_str (), nullptr, &hints, &ai);
    if (rc != 0)
    {
        logger.log (LogLevel::warning, "Failed to resolve MAV address " + addr + ": " + gai_strerror (rc));
        return {};
    }

    auto endpoints = sockaddr_endpoints (ai, port);
    freeaddrinfo (ai);
    if (endpoints.empty ())
    {
        logger.log (LogLevel::warning, "MAV address " + addr + " resolved to no usable IPv4 or IPv6 address");
    }
    return endpoints;
}

void
mav_connection::processMessages ()
{
    int cur_fd;
    while ((cur_fd = this->fd.load ()) != -1)
    {
        char buf[BUFFER_LEN];
        mavlink_message_t msg;
        mavlink_status_t status;
        ssize_t received = recv (cur_fd, buf, sizeof (buf), 0);
        if (received > 0)
        {
            for (ssize_t i = 0; i < received; i++)
            {
                if (mavlink_parse_char (MAV_RECV_CHANNEL, buf[i], &msg, &status))
                {
                    this->processMavLinkMsg (&msg, &status);
                }
            }
            continue;
        }
        if (received < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
        {
            continue;
        }
        break;
    }
    /* Recv thread cannot tear itself down — flag for the reconnector. */
    this->broken = true;
}

static void
recv_mav_thread (mav_connection *conn)
{
    conn->processMessages ();
}

auto
mav_connection::connectWithTimeout (int sock, const struct sockaddr *remote, socklen_t remote_len,
                                    const std::string &target) -> bool
{
    int flags = fcntl (sock, F_GETFL, 0);
    if (flags == -1 || fcntl (sock, F_SETFL, flags | O_NONBLOCK) == -1)
    {
        perror ("Failed to set MAV socket non-blocking for connect");
        return false;
    }

    if (connect (sock, remote, remote_len) < 0 && errno != EINPROGRESS)
    {
        perror (("Failed to connect to " + target).c_str ());
        return false;
    }

    /* connect() may also have completed immediately (e.g. genuinely-local
     * loopback): poll() still behaves correctly, it just returns POLLOUT right
     * away. Loop only on EINTR, recomputing the remaining time each pass, so an
     * unrelated interrupted poll() cannot silently extend the wait past
     * connect_timeout_ms. */
    auto deadline = std::chrono::steady_clock::now () + std::chrono::milliseconds (this->connect_timeout_ms);
    while (true)
    {
        auto remaining
            = std::chrono::duration_cast<std::chrono::milliseconds> (deadline - std::chrono::steady_clock::now ());
        if (remaining.count () <= 0)
        {
            this->logger.log (LogLevel::warning, "Connect to " + target + " timed out after "
                                                     + std::to_string (this->connect_timeout_ms) + "ms");
            return false;
        }
        struct pollfd pfd = { .fd = sock, .events = POLLOUT, .revents = 0 };
        int poll_rc = poll (&pfd, 1, static_cast<int> (remaining.count ()));
        if (poll_rc < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            perror ("poll() failed while connecting to MAV");
            return false;
        }
        if (poll_rc == 0)
        {
            this->logger.log (LogLevel::warning, "Connect to " + target + " timed out after "
                                                     + std::to_string (this->connect_timeout_ms) + "ms");
            return false;
        }
        break;
    }

    int so_error = 0;
    socklen_t so_error_len = sizeof (so_error);
    if (getsockopt (sock, SOL_SOCKET, SO_ERROR, &so_error, &so_error_len) < 0 || so_error != 0)
    {
        errno = so_error != 0 ? so_error : errno;
        perror (("Failed to connect to " + target).c_str ());
        return false;
    }

    if (fcntl (sock, F_SETFL, flags) == -1)
    {
        perror ("Failed to restore MAV socket to blocking mode after connect");
        return false;
    }
    return true;
}

void
mav_connection::connect_to_mav ()
{
    /* Stamp the attempt here, in the dial itself, rather than in
     * attemptReconnect()'s backoff arithmetic: start() dials too, and it is the
     * only dial that can leave fd == -1 with an unstamped last_tried. The
     * reconnector's first pass runs immediately after start() (see
     * App::fss_reconnector), so without this a failed start() would be redialled
     * microseconds later — last_tried == 0 makes every elapsed_time comparison
     * true — burning a second connect timeout before the loop ever slept. */
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->last_tried = current_timestamp_ms ();
    }

    auto endpoints = resolve_mav_endpoints (this->addr, this->port, this->logger);
    if (endpoints.empty ())
    {
        return;
    }

    /* Dial each resolved address in turn until one connects. The socket has to
     * be created inside the loop because its family comes from the address, and
     * a failed attempt's descriptor is closed before the next one is opened.
     *
     * connect_timeout_ms bounds each attempt individually rather than the set of
     * them (README says so too). Dividing one budget across N addresses would
     * make every attempt shorter the more addresses a name happens to answer
     * with, so a working-but-slow endpoint would be abandoned for no reason
     * relating to it; the reconnector's own interval is what bounds the total
     * time this call can take.
     *
     * Build the socket in a local descriptor and only publish it once it is fully
     * connected and configured. A send must never observe a half-open fd (one
     * returned by socket() but not yet connected), and the fd must not become
     * visible — or its number reused — until the previous connection has been
     * fully retired by disconnect_from_mav(). */
    int new_fd = -1;
    for (size_t i = 0; i < endpoints.size (); i++)
    {
        const struct sockaddr_storage &remote = endpoints[i];
        /* Both the configured name and the address it resolved to: the name
         * alone cannot say which of several addresses an attempt was against,
         * and that is the whole point of logging the failed ones. */
        const std::string target = this->addr + " (" + describe_sockaddr (remote) + ")";
        int sock = socket (remote.ss_family, SOCK_STREAM, IPPROTO_TCP);
        if (sock < 0)
        {
            perror (("Failed to create MAV socket for " + target).c_str ());
        }
        else if (this->connectWithTimeout (sock, reinterpret_cast<const struct sockaddr *> (&remote),
                                           sockaddr_len_for_family (remote.ss_family), target))
        {
            new_fd = sock;
            break;
        }
        else
        {
            close (sock);
        }
        /* Say so when an address failed and others remain, so "it never tried
         * the working one" cannot be the silent reading of the log. The last
         * address needs no such line: connectWithTimeout has already reported
         * why it failed, and there is nothing further to try. */
        if (i + 1 < endpoints.size ())
        {
            this->logger.log (LogLevel::warning, "MAV connect to " + target + " failed; trying "
                                                     + std::to_string (endpoints.size () - i - 1) + " more of "
                                                     + std::to_string (endpoints.size ()) + " resolved addresses");
        }
    }
    if (new_fd < 0)
    {
        return;
    }

    /* Wake recv() periodically so the thread can notice fd being torn down. */
    struct timeval rcv_timeout = { .tv_sec = 1, .tv_usec = 0 };
    setsockopt (new_fd, SOL_SOCKET, SO_RCVTIMEO, &rcv_timeout, sizeof (rcv_timeout));

    /* Bound a blocking send() the same way: a peer that stops reading, or a
     * network path that silently disappears, must not pin a sender — including
     * the event-loop thread issuing a safety command — indefinitely.
     * SO_SNDTIMEO bounds each blocking send() call; TCP_USER_TIMEOUT
     * additionally bounds data that is locally "sent" but never acknowledged
     * (or never even transmitted, e.g. a zero window), which SO_SNDTIMEO alone
     * does not cover. Guarded by #ifdef because TCP_USER_TIMEOUT is
     * Linux-specific. */
    struct timeval snd_timeout = { .tv_sec = static_cast<time_t> (this->send_timeout_ms / 1000),
                                   .tv_usec = static_cast<suseconds_t> ((this->send_timeout_ms % 1000) * 1000) };
    setsockopt (new_fd, SOL_SOCKET, SO_SNDTIMEO, &snd_timeout, sizeof (snd_timeout));
#ifdef TCP_USER_TIMEOUT
    unsigned int user_timeout_ms = this->send_timeout_ms;
    setsockopt (new_fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout_ms, sizeof (user_timeout_ms));
#endif

    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        this->retry_count = 0;
    }
    this->broken = false;
    /* Deliberately do NOT seed last_heartbeat_ts here: a freshly (re)connected
     * socket has not yet produced a heartbeat, so the link stays "down" until the
     * autopilot is actually heard from. heartbeat_loop() owns mav_comms_ok and
     * reports the link up only once a real heartbeat lands. */
    /* Stamp when this socket became usable instead. That is what stops the same
     * "no heartbeat yet" state from also retiring the socket: heartbeat_loop()
     * measures silence from the later of this and last_heartbeat_ts, so a socket
     * gets a full heartbeat-timeout window to produce its first heartbeat, the
     * same window a live link gets between heartbeats. Without it, the first
     * heartbeat_loop() pass after every connect read last_heartbeat_ts (0, or the
     * previous socket's) as infinitely stale and flagged a healthy link broken,
     * and the reconnector then tore it down and redialled on its next pass.
     * Stored before the fd is published below, so the heartbeat thread can never
     * pair the new socket with the previous connection's long-past stamp. */
    this->connected_since_ts.store (current_timestamp_ms ());

    /* Publish the ready fd under send_lock so a concurrent send sees either the
     * old fd, -1, or this fully-connected one — never an intermediate state. */
    {
        std::lock_guard<std::mutex> lk{ this->send_lock };
        this->fd.store (new_fd);
    }
    this->recv_thread = std::thread (recv_mav_thread, this);
}

void
mav_connection::disconnect_from_mav ()
{
    int orig_fd;
    {
        /* Read and retire the fd atomically under send_lock: an in-flight send
         * (which holds send_lock for its whole syscall) completes on the still-open
         * descriptor, every later send short-circuits on fd == -1 rather than
         * landing on a descriptor about to be closed and reused, and the captured
         * orig_fd cannot be a value a concurrent connect_to_mav() is publishing. */
        std::lock_guard<std::mutex> lk{ this->send_lock };
        orig_fd = this->fd.exchange (-1);
    }
    if (orig_fd != -1)
    {
        /* Wake the recv thread out of its blocking recv() so it observes the
         * teardown and exits, without yet closing the descriptor. */
        shutdown (orig_fd, SHUT_RDWR);
    }
    /* Join before close(): closing a descriptor another thread is blocked in
     * recv() on is undefined on Linux, so the recv thread must have left recv()
     * (and returned) before the fd is closed and its number freed for reuse. */
    if (this->recv_thread.joinable ())
    {
        this->recv_thread.join ();
    }
    if (orig_fd != -1)
    {
        close (orig_fd);
    }
    /* Re-arm the per-system setup latches so a reconnect re-requests the streams
     * and re-runs the failsafe-config check. The old link's runtime
     * SET_MESSAGE_INTERVAL overrides cannot be assumed to have survived — the
     * autopilot may have rebooted, or the reconnect may reach a different
     * instance entirely — and without this they were issued exactly once per FMU
     * process. Deliberately outside the send_lock region above: mav_systems::lock
     * never nests with send_lock (see docs/threading.md). */
    this->systems.resetAllSetup ();
}

mav_connection::mav_connection (std::string t_addr, uint16_t t_port, const MavParams &t_params, ILogger &t_logger,
                                terminate_action t_term_action)
    : addr (std::move (t_addr)), port (t_port), goto_altitude_m (t_params.goto_altitude_m),
      altitude_floor_m (t_params.altitude_floor_m), altitude_cap_m (t_params.altitude_cap_m),
      position_stream_interval_us (t_params.position_stream_interval_us),
      battery_stream_interval_us (t_params.battery_stream_interval_us),
      connect_timeout_ms (t_params.mav_connect_timeout_ms), send_timeout_ms (t_params.mav_send_timeout_ms),
      disarm_reply_timeout_ms (t_params.disarm_reply_timeout_ms), term_action (t_term_action), logger (t_logger)
{
}

void
mav_connection::start ()
{
    /* Idempotent: a second call must not overwrite the (joinable) heartbeat
     * thread handle — which would std::terminate — nor open a second recv
     * connection that leaks the first. Only the first call does any work. */
    bool expected = false;
    if (!this->started.compare_exchange_strong (expected, true))
    {
        return;
    }
    /* Deferred so the recv and heartbeat threads — which invoke the registered
     * callbacks — do not exist until the owner has finished registering them.
     * Starting them in the constructor would race a recv/heartbeat thread's
     * read of a callback against the main thread still assigning it. */
    this->connect_to_mav ();
    this->heartbeat_thread = std::thread ([this] { this->heartbeat_loop (); });
}

mav_connection::~mav_connection ()
{
    /* Set the flag under heartbeat_mutex, not just before the notify: the
     * heartbeat loop evaluates `stopping` as its wait predicate under that mutex,
     * so an unlocked store here can slip into the window between its check and
     * its block. The loop would then miss the notify and sleep out its full
     * 1-second wait_for, delaying every destructor behind this join by that long.
     * Matches the shutdown pattern used elsewhere (Logger::stopWorker, SMM::~SMM,
     * FSS::stopWorker, App::signal_waiter). */
    {
        std::lock_guard<std::mutex> lk (this->heartbeat_mutex);
        this->stopping = true;
    }
    this->heartbeat_cv.notify_one ();
    if (this->heartbeat_thread.joinable ())
    {
        this->heartbeat_thread.join ();
    }
    /* Tear the link down through the shared path: shutdown + join the recv thread
     * before closing the fd, so teardown is not racy at process exit either. */
    this->disconnect_from_mav ();
}

auto
mav_connection::sendMavLinkMsgLocked (mavlink_message_t *msg) -> bool
{
    int cur_fd = this->fd.load ();
    if (cur_fd == -1)
    {
        /* The link is down: there is nothing to send on. Skip the syscall
         * (send(-1) would only return EBADF), do NOT flag `broken` — there is no
         * live connection to tear down — and stay silent so a disconnected window
         * (cold start, reconnect) does not spam WARN; the heartbeat loop already
         * reports comms-down once. State-machine actions dispatched while the link
         * is down (e.g. the comms-loss failsafe RTL) are therefore best-effort,
         * with ArduPilot's own failsafe as the backstop. */
        return false;
    }
    uint8_t buf[BUFFER_LEN];
    size_t to_send = mavlink_msg_to_send_buffer (buf, msg);
    size_t sent = 0;
    while (sent < to_send)
    {
        ssize_t transfered = send (cur_fd, buf + sent, to_send - sent, 0);
        if (transfered <= 0)
        {
            /* 0 is not reachable here: the socket is blocking, the loop
             * condition guarantees a non-zero length, and SO_SNDTIMEO reports a
             * stalled peer as -1/EAGAIN rather than a short-of-everything 0. It
             * is still handled as a failure rather than looped over, because
             * `sent` would not advance on it and the loop would then spin
             * forever holding send_lock. */
            /* Preserve the failure detail before tearing anything down. errno is
             * only meaningful for the -1 case. */
            this->logger.log (LogLevel::warning, std::string ("MAV send() failed: ")
                                                     + (transfered < 0 ? std::strerror (errno) : "sent 0 bytes"));
            /* Only flag the connection broken and let the reconnector tear it
             * down. We must not call disconnect_from_mav() here: sendMavLinkMsg
             * can run on the recv thread (via processMessages), and that path
             * would join the recv thread to itself and deadlock. */
            this->broken = true;
            return false;
        }
        sent += transfered;
    }
    return true;
}

auto
mav_connection::sendMavLinkMsg (mavlink_message_t *msg) -> bool
{
    std::lock_guard<std::mutex> lk (this->send_lock);
    return this->sendMavLinkMsgLocked (msg);
}

void
mav_connection::attemptReconnect ()
{
    constexpr uint64_t msecs_in_sec = 1000;
    if (this->broken)
    {
        this->disconnect_from_mav ();
        this->broken = false;
    }
    if (this->fd.load () == -1)
    {
        uint64_t ts = current_timestamp_ms ();
        bool try_now = false;
        {
            std::lock_guard<std::mutex> lk{ this->state_lock };
            uint64_t elapsed_time = ts - this->last_tried;
            switch (this->retry_count)
            {
                case 0:
                    try_now = (elapsed_time > msecs_in_sec);
                    break;
                case 1:
                    try_now = (elapsed_time > 2 * msecs_in_sec);
                    break;
                case 2:
                    try_now = (elapsed_time > 4 * msecs_in_sec);
                    break;
                case 3:
                    try_now = (elapsed_time > 8 * msecs_in_sec);
                    break;
                case 4:
                    try_now = (elapsed_time > 15 * msecs_in_sec);
                    break;
                default:
                    try_now = (elapsed_time > 30 * msecs_in_sec);
                    break;
            }
            if (try_now)
            {
                this->retry_count++;
            }
        }
        if (try_now)
        {
            /* connect_to_mav() stamps last_tried itself, so the backoff advances
             * whether the dial came from here or from start(). */
            this->connect_to_mav ();
        }
    }
}

void
mav_connection::report_battery_status (int8_t remaining, int32_t consumed, double voltage)
{
    if (this->battery_cb)
    {
        this->battery_cb (BatteryData (remaining, consumed, voltage));
    }
}

void
mav_connection::report_position (double lat, double lng, double alt, uint16_t hdg, uint16_t vh, int16_t vv,
                                 bool fix_valid, double alt_agl)
{
    if (this->position_cb)
    {
        uint16_t flags = fix_valid ? POSITION_FLAG_VALID_COORDS : 0;
        this->position_cb (PositionData (lat, lng, alt, hdg, vh, vv, flags, alt_agl));
    }
}

void
mav_connection::report_reached (int point)
{
    /* seq 0/1 (< search_first_point_seq) are the setup/takeoff items, which
     * have no corresponding search point and are dropped rather than passed
     * on (a goto/RTL's own reached events must also be
     * gated by isSearching() upstream, not just this check). The translation
     * for a real search-point seq is next_search_point_after_reached_seq's
     * "resume from the next point" mapping, not mission_item_for's inverse.
     */
    if (this->reached_cb && point >= search_first_point_seq)
    {
        this->reached_cb (next_search_point_after_reached_seq (static_cast<uint16_t> (point)));
    }
}

void
mav_connection::registerPositionCB (notify_position_cb cb)
{
    this->position_cb = std::move (cb);
}

void
mav_connection::registerReachedCB (notify_reached_cb cb)
{
    this->reached_cb = std::move (cb);
}

void
mav_connection::registerBatteryCB (notify_battery_status_cb cb)
{
    this->battery_cb = std::move (cb);
}

void
mav_connection::registerMavCommsStatusCB (notify_mav_comms_cb cb)
{
    this->mav_comms_cb = std::move (cb);
}

void
mav_connection::registerAutopilotRestartCB (notify_autopilot_restart_cb cb)
{
    this->autopilot_restart_cb = std::move (cb);
}

void
mav_connection::registerDisarmResultCB (notify_disarm_result_cb cb)
{
    this->disarm_result_cb = std::move (cb);
}
