#pragma once
#include <ardupilotmega/mavlink.h>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <list>
#include <mutex>
#include <optional>
#include <string>
#include <sys/socket.h>
#include <thread>

#include "../fmu-types.hpp"
#include "../ilogger.hpp"
#include "../smm/smm.hpp"
#include "../util.hpp"
#include "mav-params.hpp"
#include "mav.hpp"
#include "mode-resolve.hpp"

class mav_comp
{
  private:
    uint8_t compid;

  public:
    explicit mav_comp (uint8_t t_compid) : compid (t_compid) {};
    auto
    getCompId () -> uint8_t
    {
        return this->compid;
    };
};

/* The autopilot_type/flight_mode/setup/failsafe_checked scalars are written
 * on the recv thread (via processMavLinkMsg) and read on the event-loop
 * thread (getAutoPilotType() in commandRTL/Hold/Manual/Auto), so they are
 * atomic to make that cross-thread access well-defined. The components list
 * is only ever touched on the recv thread (findComponent from
 * processMavLinkMsg), so it needs no lock. */
class mav_sys
{
  private:
    uint8_t sysid;
    std::list<std::shared_ptr<mav_comp>> components{};
    std::atomic<uint8_t> autopilot_type{ 0 };
    std::atomic<uint8_t> flight_mode{ 0 };
    std::atomic<bool> setup{ false };
    std::atomic<bool> failsafe_checked{ false };
    std::atomic<uint8_t> failsafe_checked_type{ 0 };

  public:
    explicit mav_sys (uint8_t t_sysid) : sysid (t_sysid) {};
    ~mav_sys () = default;
    auto
    getSysId () -> uint8_t
    {
        return this->sysid;
    };
    auto
    getAutoPilotType () -> uint8_t
    {
        return this->autopilot_type.load ();
    };
    auto
    getFlightMode () -> uint8_t
    {
        return this->flight_mode.load ();
    };
    void
    setAutoPilotMode (uint8_t type)
    {
        this->autopilot_type.store (type);
    };
    void
    setFlightMode (uint8_t mode)
    {
        this->flight_mode.store (mode);
    };
    auto findComponent (uint8_t compid) -> std::shared_ptr<mav_comp>;
    auto
    isSetup () -> bool
    {
        return this->setup.load ();
    };
    void
    setupComplete ()
    {
        this->setup.store (true);
    };
    /* Re-arm both one-shot latches so the next message from this system
     * re-issues the stream requests and re-runs the failsafe-config check.
     * Needed because an autopilot restart discards the runtime
     * SET_MESSAGE_INTERVAL overrides this end asked for: without this the
     * streams are requested exactly once per FMU process and a rebooted
     * autopilot silently falls back to whatever its SRx_* params give. Also
     * called when the link is torn down, since a reconnect may be to a
     * different autopilot instance entirely. */
    void
    resetSetup ()
    {
        this->setup.store (false);
        this->failsafe_checked.store (false);
    };
    /* Whether the failsafe-config sanity check has already been issued for
     * this system for the given (heartbeat-reported) `type`. MAV_TYPE is
     * fixed by firmware and does not change at runtime for a genuine
     * autopilot, so in practice this only ever fires once; it is keyed on
     * `type` (not a plain done/not-done flag) so that if it ever does
     * differ on a later heartbeat — e.g. a second vehicle sharing this
     * sysid on a hub — the check re-runs for whichever type is now claiming
     * this system, rather than staying silent forever on the first-seen
     * type. */
    auto
    checkedFailsafeFor (uint8_t type) -> bool
    {
        return this->failsafe_checked.load () && this->failsafe_checked_type.load () == type;
    };
    void
    markFailsafeCheckedFor (uint8_t type)
    {
        this->failsafe_checked_type.store (type);
        this->failsafe_checked.store (true);
    };
};

/* The systems list is grown on the recv thread (findSystem find-or-create from
 * processMavLinkMsg) and read from the event-loop command paths, so all access
 * to the list is serialised by `lock`. Command paths use findExistingSystem(),
 * which never mutates the list, so dispatching a command cannot race a
 * concurrent recv-thread insertion. */
class mav_systems
{
  private:
    std::list<std::shared_ptr<mav_sys>> systems{};
    std::mutex lock{};

  public:
    mav_systems () = default;
    ~mav_systems () = default;
    /* Find the system for t_sysid, creating it if absent. Recv-thread only. */
    auto findSystem (uint8_t t_sysid) -> std::shared_ptr<mav_sys>;
    /* Return the system for t_sysid if it already exists, else nullptr. Never
     * mutates the list, so it is safe to call from the command paths. */
    auto findExistingSystem (uint8_t t_sysid) -> std::shared_ptr<mav_sys>;
    /* Re-arm every known system's setup/failsafe-check latches. Called from the
     * recv thread on a detected autopilot restart and from the reconnector
     * thread when the link is torn down, so it takes `lock` like every other
     * list access. Must not be called with mav_connection's send_lock held —
     * this lock never nests with it (see docs/threading.md). */
    void resetAllSetup ();
};

/* Why an in-flight goto/search mission upload was dropped. A takeover is a
 * newer safety-critical mode (RTL, hold, manual, disarm, force-disarm,
 * terminate) or an autopilot restart seizing control mid-upload. A supersede is
 * the RTL preamble a replacement mission upload issues as its own scaffolding,
 * which displaces the open upload on its way to starting another. The state
 * cleared is identical either way; only how it is reported differs, because the
 * takeover wording in a flight log reads as an operator or failsafe action and
 * a supersede is neither. */
enum class UploadDropCause : uint8_t
{
    takeover,
    supersede,
};

class mav_connection
{
  private:
    std::string addr;
    uint16_t port;
    /* Atomic because the recv and heartbeat loops read it lock-free on their own
     * threads; send_lock additionally serialises its publish (connect_to_mav) and
     * retire (disconnect_from_mav) against in-flight sends, so the descriptor's
     * lifetime — not just its value — is safe across threads. */
    std::atomic<int> fd{ -1 };
    /* When the last dial was *attempted* (0 = never), stamped by connect_to_mav()
     * on whichever thread dials, so start()'s dial counts towards the backoff
     * exactly as the reconnector's do. attemptReconnect() reads it to decide
     * whether the retry_count'th backoff step has expired. */
    uint64_t last_tried{ 0 };
    uint16_t retry_count{ 0 };
    /* Guards both the socket write and MAVLink's per-channel transmit state.
     * Generated *_pack_chan() helpers update global sequence/status for the
     * channel they finalize on, so packing and sending must be serialized. */
    std::mutex send_lock{};
    std::thread recv_thread{};
    std::thread heartbeat_thread{};
    std::atomic<bool> broken{ false };
    std::atomic<bool> stopping{ false };
    std::atomic<bool> started{ false };
    std::mutex heartbeat_mutex{};
    std::condition_variable heartbeat_cv{};
    std::atomic<uint64_t> last_heartbeat_ts{ 0 };
    /* When the current socket was published by connect_to_mav()
     * (current_timestamp_ms() milliseconds); 0 while no socket has ever been
     * opened. Written on whichever thread dials — the main thread via start(),
     * the FSS reconnector via attemptReconnect() — and read on the heartbeat
     * thread, so it is atomic for the same reason last_heartbeat_ts above is.
     *
     * It is the other half of heartbeat_loop()'s retire decision
     * (mav_link_should_retire(), mav-comms.hpp): silence is measured from the
     * later of this and last_heartbeat_ts, which is what tells "connected a
     * moment ago and not heard from yet" (cold start — must not be retired)
     * apart from "produced heartbeats and then went quiet" (half-open — must
     * be). Deliberately not cleared by disconnect_from_mav(): with fd == -1
     * there is no socket to retire, so the stamp is never consulted again until
     * the next connect has overwritten it. */
    std::atomic<uint64_t> connected_since_ts{ 0 };
    /* Last *reported* MAV comms status, owned solely by heartbeat_loop(). Starts
     * "up" to match the state machine's optimistic default, so the first observed
     * down state (no link/heartbeat at cold start) edge-triggers a failure report
     * that corrects it, rather than the link being silently assumed healthy. */
    std::atomic<bool> mav_comms_ok{ true };
    notify_mav_comms_cb mav_comms_cb{};
    notify_autopilot_restart_cb autopilot_restart_cb{};
    notify_disarm_result_cb disarm_result_cb{};
    mav_systems systems{};
    /* state_lock guards: last_position, search, search_loaded,
     * search_loading, goto_active, goto_position, goto_ack_pending,
     * disarm_reply_pending, disarm_reply_deadline_ms, disarm_request_id,
     * pending_mode_command, retry_count, last_tried. Never held at the same
     * time as send_lock. docs/threading.md's "Data ownership and locks" table
     * is the canonical version of this list (and of the whole cross-thread
     * ownership/lock-ordering model this connection is one piece of): a field
     * added here needs a matching update there, or the document contributors
     * reason from before running TSan drifts out of date. Fields below that
     * are thread-owned (gps_fix_type) or immutable after construction
     * (goto_altitude_m, altitude_floor_m/cap_m, the stream intervals) are
     * deliberately absent from both lists; each says so at its own
     * declaration. */
    std::mutex state_lock{};
    Point last_position{};
    std::shared_ptr<SMMSearch> search{ nullptr };
    notify_position_cb position_cb{};
    notify_battery_status_cb battery_cb{};
    notify_reached_cb reached_cb{};
    bool search_loading{ false };
    bool search_loaded{ false };
    Point goto_position{};
    bool goto_active{ false };
    /* True from a successfully-sent goto MISSION_COUNT until its MISSION_ACK
     * is processed (or it is superseded by a new goto/search). setMode()'s
     * "sent" for a goto only reflects that opening packet — the rest of the
     * upload is request-driven, so a goto can still come to nothing after a
     * successful send, which no single-packet mode command can do. This flag
     * lets a link drop mid-upload be reported instead of silently treated
     * as a successful goto; the state machine re-drives the goto itself once
     * the link is back, so what the flag buys is visibility of the gap, not
     * the recovery. */
    bool goto_ack_pending{ false };
    /* True from an operator DISARM being sent (requestDisarm()) until an
     * autopilot HEARTBEAT shows it disarmed (accepted), a COMMAND_ACK refuses
     * it, or disarm_reply_deadline_ms passes (no_reply), whichever is first;
     * that settles it, once, through disarm_result_cb. Set before the disarm is
     * transmitted, so a reply that beats the send's return still finds it. The
     * deadline is no_disarm_deadline until the send returns, so a send held up
     * behind send_lock cannot time out before the autopilot has had the
     * request. */
    bool disarm_reply_pending{ false };
    uint64_t disarm_reply_deadline_ms{ 0 };
    static constexpr uint64_t no_disarm_deadline = UINT64_MAX;
    /* The autopilot ACKed the outstanding DISARM ACCEPTED. It does not settle
     * it (only a disarmed heartbeat does); it only lets the deadline's warning
     * say that the autopilot accepted but kept reporting armed. */
    bool disarm_accept_acked{ false };
    /* Id of the latest operator DISARM, reported with its answer. A repeat
     * request takes a new id: the autopilot's acks for the two cannot be told
     * apart on the wire, so whichever answer comes first settles the newer
     * request, but an answer the event loop already holds for the older one
     * can then no longer be credited to the newer. */
    uint64_t disarm_request_id{ 0 };
    /* The autopilot's own GPS health indicator (GPS_RAW_INT.fix_type), tracked
     * so a position report can carry whether its coordinates are backed by a
     * real fix. Defaults to NO_GPS — invalid — so a position sent before the
     * first GPS_RAW_INT arrives is not mistaken for a good fix. Written and
     * read only on the recv thread (processMavLinkMsg), so it needs no lock,
     * same as goto_altitude_m above. */
    uint8_t gps_fix_type{ GPS_FIX_TYPE_NO_GPS };
    /* Highest autopilot uptime (time_boot_ms) seen so far, from whichever of
     * GLOBAL_POSITION_INT / SYSTEM_TIME reported it. A backwards jump is the
     * only evidence this end gets of an autopilot restart that was too short to
     * break the link. 0 means nothing has been observed yet. Written and read
     * only on the recv thread (processMavLinkMsg), so it needs no lock, same as
     * gps_fix_type above. */
    uint32_t last_time_boot_ms{ 0 };
    std::optional<MavModeCommand> pending_mode_command{};
    /* Altitude (metres AGL, relative to home) a goto waypoint is flown at;
     * supplied from config, already clamped to [floor, cap]. Set once at
     * construction and only read on the recv thread when building the goto
     * mission item, so it needs no locking. */
    uint16_t goto_altitude_m;
    /* Regulatory altitude bounds (metres AGL), supplied from config and used to
     * clamp a direct FSS altitude command in commandAltitude(). Set once at
     * construction; read on the command path only, so they need no locking. */
    uint16_t altitude_floor_m;
    uint16_t altitude_cap_m;
    /* Intervals (microseconds) the autopilot is asked to stream position and
     * battery at, supplied from config. Set once at construction and read only on
     * the recv thread when requesting the streams, so they need no locking. */
    uint32_t position_stream_interval_us;
    uint32_t battery_stream_interval_us;
    /* Bound (milliseconds) on how long connect_to_mav() waits for a TCP
     * connect to complete before giving up. Set once at construction;
     * read only on whichever thread calls connect_to_mav() (the main
     * thread via start(), or the FSS reconnector thread via
     * attemptReconnect()), so it needs no locking — same pattern as
     * goto_altitude_m above. */
    uint32_t connect_timeout_ms;
    /* Bound (milliseconds) applied as SO_SNDTIMEO and (where available)
     * TCP_USER_TIMEOUT on a freshly connected socket, so a peer that stops
     * reading, or a network path that silently disappears, cannot block a
     * send indefinitely. Set once at construction; read only inside
     * connect_to_mav() when configuring the socket, so it needs no
     * locking. */
    uint32_t send_timeout_ms;
    /* How long an operator DISARM waits for the autopilot's reply. Set once at
     * construction and only read after (requestDisarm(), and the deadline
     * warning), so it needs no locking. */
    uint32_t disarm_reply_timeout_ms;
    /* Selected --terminate-action, needed to decide which failsafe params are
     * worth sanity-checking. Set once at construction; read only on the recv
     * thread (checkFailsafeConfig/checkFailsafeParamReply), so it needs no
     * locking — same pattern as goto_altitude_m above. */
    terminate_action term_action;
    ILogger &logger;
    auto sendMavLinkMsgLocked (mavlink_message_t *msg) -> bool;
    /* Transmit an unforced MAV_CMD_COMPONENT_ARM_DISARM (disarm) and nothing
     * else. */
    auto sendUnforcedDisarm () -> bool;
    /* Settle an outstanding operator DISARM with `result` and report it, if one
     * is outstanding; otherwise do nothing, so a late or duplicate reply cannot
     * be reported twice. Called from the recv thread (a refusing COMMAND_ACK,
     * or a HEARTBEAT showing the autopilot disarmed), never with state_lock
     * held. */
    void settleDisarmRequest (DisarmResult result);
    /* Heartbeat-loop check: settle an outstanding DISARM as no_reply once its
     * deadline has passed. The overdue request is claimed under the same lock
     * that found it overdue, so a repeat DISARM sent meanwhile is not settled
     * in its place, and nothing is logged for a request a reply settled
     * first. */
    void checkDisarmReplyDeadline (uint64_t now_ms);
    /* Record an ACCEPTED ack for the outstanding DISARM, for the deadline's
     * warning; it does not settle it. */
    void noteDisarmAcceptAcked ();
    /* Hand a settled DISARM's answer to disarm_result_cb. */
    void reportDisarmResult (uint64_t request_id, DisarmResult result);
    auto sendMavLinkMsg (mavlink_message_t *msg) -> bool;
    /* Returns whether the SET_MODE was actually transmitted to the autopilot
     * (false when the link is down so the send was skipped). */
    auto setFlightMode (uint8_t fmode) -> bool;
    /* Switch to a resolved flight mode that drops out of an active search (RTL,
     * hold, manual): set the mode and clear the loaded-search flag. An empty
     * fmode means the airframe-specific mode could not be resolved — the
     * autopilot type is not yet known (no heartbeat) — so warn (via
     * warnUnresolvedMode) and do nothing rather than silently dropping the
     * command. The mode is carried as an optional, not a 0 sentinel, because 0
     * is itself a valid mode (e.g. COPTER_MODE_STABILIZE, ROVER_MODE_MANUAL).
     * `command` names the command for the log. `cause` says how to report an
     * upload this mode change drops; it only reaches the log, never the state
     * clearing, and defaults to the takeover every caller but the mission-upload
     * preamble is. Returns whether the mode was actually transmitted now: false
     * when it was deferred (autopilot type not yet known) or the link was down,
     * true once the SET_MODE went out. */
    auto setResolvedMode (MavModeCommand command, bool clear_search_loaded,
                          UploadDropCause cause = UploadDropCause::takeover) -> bool;
    void replayPendingMode (uint8_t autopilot_type);
    /* Log that `command` arrived before the autopilot type was known, so the
     * airframe-specific flight mode could not be resolved. Shared by every
     * command path so the wording stays identical. */
    void warnUnresolvedMode (MavModeCommand command);
    /* Clear goto/search upload state so a MISSION_ACK for an upload that is
     * no longer allowed to complete — because a newer safety-critical mode
     * (RTL, hold, manual, disarm, force-disarm, terminate) just took control
     * mid-upload, or because a replacement upload is starting — cannot select
     * a mission item or command AUTO. Also drops a search that never reached
     * search_loaded, so a lingering MISSION_REQUEST for the abandoned upload's
     * sequence numbers cannot be served from it. A caller that goes on to
     * upload must therefore re-establish `search` itself before setting
     * search_loading, or leave mission_request() dereferencing a null one.
     * Must be called with state_lock already held. Returns whether an upload
     * was genuinely in flight (its ack still pending), so the caller can log
     * it once state_lock is released. */
    auto invalidateInFlightUploadLocked () -> bool;
    /* Log that `action_name` took control of the autopilot while a goto/search
     * mission upload was still in flight, invalidating it. Shared by every
     * command that can take control mid-upload so the wording stays identical.
     * Must be called without state_lock held. */
    void logUploadInvalidated (const std::string &action_name);
    /* The same event for a mission upload's own RTL preamble, which displaces
     * whatever upload was open on its way to starting a replacement. Logged at
     * info, and worded as the supersede it is: the takeover wording and its
     * warning level describe an operator or failsafe action, which this is not.
     * Same no-state_lock contract as logUploadInvalidated. */
    void logUploadSuperseded ();
    /* Pick between the two for a mode change that dropped an upload, so
     * setResolvedMode's deferred and resolved branches make the same choice
     * from the same input. Same no-state_lock contract. */
    void logUploadDropped (MavModeCommand command, UploadDropCause cause);
    /* Whether `msg` originates from the configured autopilot system
     * (TARGET_SYS_ID). Flight-critical message handling — heartbeat,
     * position, GPS fix, battery, mission progress/requests/acks — must gate
     * on this so any other system sharing this MAVLink link (a GCS, a
     * companion computer, or a second vehicle) cannot influence FMU state.
     * Non-matching traffic is expected on a shared link, not anomalous, so a
     * rejection is logged at debug rather than warn/error. */
    auto isFromAutopilot (const mavlink_message_t *msg) -> bool;
    /* Feed an autopilot-reported uptime (GLOBAL_POSITION_INT.time_boot_ms or
     * SYSTEM_TIME.time_boot_ms) to the restart detector, then record it. A
     * backwards jump past autopilot_restart_margin_ms runs
     * handleAutopilotRestart(). Recv thread only. */
    void noteTimeBootMs (uint32_t time_boot_ms);
    /* React to a detected autopilot restart: warn, re-arm the per-system setup
     * latches so the streams and the failsafe-config check are re-issued, drop
     * this end's belief about what mission is loaded (the reboot wiped it), and
     * tell the event loop to re-apply the commanded state. Recv thread only. */
    void handleAutopilotRestart ();
    void processMavLinkMsg (mavlink_message_t *msg, mavlink_status_t *status);
    /* Issue a PARAM_REQUEST_READ for each param expected_failsafe_params()
     * returns for `autopilot_type`/this->term_action. Called once, on the
     * first heartbeat that resolves the autopilot type (see
     * mav_sys::checkedFailsafe()/markFailsafeChecked()). Read-only: never
     * writes an autopilot param, only requests and later compares. */
    void checkFailsafeConfig (uint8_t autopilot_type);
    /* Match a PARAM_VALUE reply's param_id against the current
     * expected_failsafe_params() list; log a loud warning if it is one of
     * them and reads 0. Silent on no match or a nonzero value. */
    void checkFailsafeParamReply (const std::string &param_id, float value);
    /* Attempt a bounded TCP connect: puts `sock` in non-blocking mode, calls
     * connect(), and if it does not complete immediately, poll()s for
     * POLLOUT up to connect_timeout_ms before giving up. Returns true once
     * the socket is confirmed connected (via SO_ERROR); false on any failure
     * or timeout, having logged a distinguishing message either way.
     * Restores `sock` to blocking mode before returning true, since the rest
     * of the connection relies on blocking I/O bounded by
     * SO_RCVTIMEO/SO_SNDTIMEO, not O_NONBLOCK semantics; on false, `sock` is
     * left as-is — the caller always closes it immediately.
     *
     * `target` names the endpoint for the log — the configured address plus the
     * resolved address this attempt is against, which is what makes one failed
     * attempt in a multi-address dial distinguishable from another. */
    auto connectWithTimeout (int sock, const struct sockaddr *remote, socklen_t remote_len, const std::string &target)
        -> bool;
    void connect_to_mav ();
    void disconnect_from_mav ();
    void report_position (double t_lat, double t_lng, double alt, uint16_t t_hdg, uint16_t t_vel_hor, int16_t t_vel_ver,
                          bool fix_valid, double alt_agl);
    void report_battery_status (int8_t, int32_t, double);
    void report_reached (int);
    void send_waypoint (uint16_t, uint8_t);
    void mission_ack (bool);
    void setCurrentWP (uint16_t seq);
    void sendHeartBeat ();
    void heartbeat_loop ();
    /* Upload `t_search` and report whether the opening MISSION_COUNT reached
     * the autopilot. Private, and reachable only through the public
     * loadSearch(shared_ptr) overload below, which is what establishes the
     * precondition this relies on: t_search is non-null. It was public, with
     * MAV::setMode(flight_mode_search) as its only outside caller, and that
     * caller dereferenced a null `search` on any path that had not already
     * acquired one. Nothing issued flight_mode_search --- a search is driven
     * through ISMM::search(), not as a mode --- so the enum member went with it.
     *
     * The search arrives as an argument rather than being read back out of
     * `search`, which the RTL preamble below can null between the caller
     * setting it and this reading it. That is not a precondition a caller can
     * establish, since the invalidation happens inside this call. */
    auto uploadSearch (const std::shared_ptr<SMMSearch> &t_search) -> bool;
    /* The RTL a mission upload issues as its own preamble, to take the
     * autopilot out of AUTO before its mission is replaced. Identical to
     * commandRTL() on the wire; it differs only in reporting an upload it
     * displaces as a supersede rather than a safety takeover. */
    auto commandRTLForUpload () -> bool;

  public:
    mav_connection (std::string t_addr, uint16_t t_port, const MavParams &t_params, ILogger &t_logger,
                    terminate_action t_term_action = terminate_action::none);
    ~mav_connection ();
    mav_connection (mav_connection &) = delete;
    mav_connection (mav_connection &&) = delete;
    auto operator= (mav_connection &) -> mav_connection & = delete;
    auto operator= (mav_connection &&) -> mav_connection & = delete;
    /* Open the connection and start the recv/heartbeat threads. Must be called
     * once, after the callbacks have been registered, to avoid racing those
     * threads against callback registration. */
    void start ();
    void attemptReconnect ();
    void processMessages ();
    /* The command methods used by the state machine's action step return whether
     * the command was transmitted to the autopilot (false when the link is down,
     * or for a mode command, when it was deferred because the autopilot type is
     * not yet known). Nothing outside this class acts on that any more — the
     * state machine collects the result and drops it, since every MAV-link
     * recovery re-applies the current state whether or not the earlier send got
     * through — but commandGoto() still keys its own "the goto never went out"
     * warning off the equivalent result one level down. */
    auto commandRTL () -> bool;
    auto commandGoto (Point p) -> bool;
    auto commandHold () -> bool;
    void commandAuto ();
    auto commandAltitude (uint32_t alt) -> bool;
    auto commandDisARM () -> bool;
    /* An operator DISARM: the same unforced disarm as commandDisARM(), without
     * abandoning a mission upload in progress, plus waiting for the autopilot's
     * answer, which arrives through registerDisarmResultCB's callback. See
     * IMAV::requestDisarm(). */
    auto requestDisarm () -> std::optional<uint64_t>;
    auto commandForceDisARM () -> bool;
    auto commandManual () -> bool;
    auto commandTerminate () -> bool;
    void sendADSB (uint32_t icao_address, double lat, double lng, double altitude_m, uint8_t altitude_type,
                   uint16_t heading, uint16_t hor_vel, uint16_t ver_vel, char *callsign, uint8_t emitter_type,
                   uint8_t tslc, uint16_t flags, uint16_t squawk);
    void requestStream (int sysid, int compid, uint32_t command, uint32_t interval);
    auto
    getLastPosition () -> Point
    {
        std::lock_guard<std::mutex> lk{ this->state_lock };
        return this->last_position;
    };
    void loadSearch (const std::shared_ptr<SMMSearch> &search);
    void registerPositionCB (notify_position_cb cb);
    void registerReachedCB (notify_reached_cb cb);
    void registerBatteryCB (notify_battery_status_cb cb);
    void registerMavCommsStatusCB (notify_mav_comms_cb cb);
    void registerAutopilotRestartCB (notify_autopilot_restart_cb cb);
    void registerDisarmResultCB (notify_disarm_result_cb cb);
};
