#include "fmu.hpp"
#include "altitude-cap.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <mutex>
#include <thread>

auto
map_smm_state (SMMCommand cmd) -> FMUState
{
    FMUState new_state = fmu_state_waiting_for_tasking;

    switch (cmd)
    {
        case smm_cmd_abandon_search:
        case smm_cmd_none:
            new_state = fmu_state_searching;
            break;
        case smm_cmd_mission_complete:
        default:
            new_state = fmu_state_waiting_for_tasking;
            break;
    }
    return new_state;
}

auto
map_fss_state (FSSCommand cmd) -> FMUState
{
    FMUState new_state = fmu_state_searching;
    switch (cmd)
    {
        case fss_cmd_rtl:
            new_state = fmu_state_rtl;
            break;
        case fss_cmd_goto:
            new_state = fmu_state_goto;
            break;
        case fss_cmd_hold:
            new_state = fmu_state_hold;
            break;
        case fss_cmd_altitude:
            new_state = fmu_state_altitude_adjust;
            break;
        case fss_cmd_disarm:
            new_state = fmu_state_disarmed;
            break;
        case fss_cmd_manual:
            new_state = fmu_state_manual;
            break;
        case fss_cmd_terminate:
            new_state = fmu_state_terminate;
            break;
        case fss_cmd_continue:
        /* fss_cmd_unknown means exactly one thing here: no FSS command has ever
         * been received. It is NOT the "garbled/unrecognised command" path —
         * fss_client_ssl::handleCommandFrom() rejects an unrecognised wire
         * command synchronously (command_ack_rejected) and never delivers it to
         * the state machine — so this arm is purely the cold-start default.
         *
         * Deliberate decision: that default is "search", the same as continue.
         * The alternative considered was a fail-passive default (hold, or
         * waiting_for_tasking) so the FMU never self-tasks before being told to.
         * Rejected because the window it covers is now very small and the cost
         * is real: fss_comms_lost starts ENGAGED (see fmu.hpp), so this arm
         * cannot be reached until FSS has actually reported comms okay, and the
         * FSS server dispatches the asset's current command at identify time —
         * within milliseconds of the admission that clears the failsafe. What
         * remains is an asset with no command row set at all, where "resume the
         * search you were tasked with" is the useful behaviour and holding
         * would strand a serviceable aircraft. */
        case fss_cmd_unknown:
            new_state = fmu_state_searching;
            break;
    }
    return new_state;
}

void
FMUStateMachine::assert_event_loop_thread ()
{
#ifndef NDEBUG
    assert (std::this_thread::get_id () == this->event_loop_thread_id
            && "FMUStateMachine method called off the event-loop thread");
#endif
}

auto
FMUStateMachine::commandedState () const -> FMUState
{
    /* fss_cmd_continue and an unknown command map to searching, which then
     * defers to the SMM command (search vs RTL). Every other FSS command maps
     * directly. */
    FMUState desired = map_fss_state (this->fss_command);
    if (desired == fmu_state_searching)
    {
        desired = map_smm_state (this->smm_command);
    }
    return desired;
}

auto
FMUStateMachine::updateState () -> std::optional<FMUState>
{
    /* Priority order: terminate > low battery > comms failure > altitude-cap
     * breach > FSS/SMM command. Comms failure maps to fmu_state_failsafe,
     * which is the default here, so it needs no explicit branch (and the
     * default is never an indeterminate value). */
    FMUState new_state = fmu_state_failsafe;
    if (this->fss_command == fss_cmd_terminate)
    {
        /* Engage the latch; never cleared here, so a later command moving
         * fss_command away from fss_cmd_terminate cannot release it. */
        this->terminated = true;
    }
    if (this->terminated)
    {
        new_state = fmu_state_terminate;
    }
    else if (this->low_battery)
    {
        new_state = fmu_state_low_battery;
    }
    else if (!this->fss_comms_lost && !this->mav_comms_lost)
    {
        /* A sustained breach forces RTL regardless of the commanded state,
         * but -- unlike terminate/low-battery -- is self-clearing: once
         * altitude drops back under the cap (its own debounce, see
         * setCurrentAltitude), control returns to whatever FSS/SMM command
         * is current. */
        new_state = this->altitude_breach ? fmu_state_rtl : this->commandedState ();
    }

    if (new_state != this->current_state)
    {
        this->current_state = new_state;
        return new_state;
    }
    return std::nullopt;
}

auto
FMUStateMachine::resolveFSSCommand (FMUState desired, const std::optional<FMUState> &changed) -> FSSCommandResolution
{
    FSSCommandResolution res;
    res.transitioned = changed.has_value ();
    if (this->current_state == desired)
    {
        /* The aircraft is in the state the command asked for, whether this
         * command moved it there or it was already there. */
        res.outcome = fss_command_actioned;
    }
    else
    {
        /* updateState() selected a different state than the command alone maps
         * to, which only happens when a higher-priority latch (terminate, low
         * battery, comms failsafe, or a sustained altitude-cap breach) is
         * engaged. current_state is that latch's state.
         *
         * Decision: report "superseded" even when the command's effect matches
         * the active latch — e.g. an operator RTL while a low-battery or
         * comms-loss latch (which also flies RTL) is engaged. The latch, not the
         * command, is in control, and the ground station relies on this: the FSS
         * web's supersededRtlInEffect() keys off the superseded outcome and the
         * latch reason to show "low-battery/comms-loss RTL in effect" rather than
         * a failure. Reporting "actioned" here would discard that context. The
         * command is still retained (this->fss_command), so it re-applies if the
         * latch is a recoverable one (comms) that later clears. */
        res.outcome = fss_command_superseded;
        res.superseding_state = this->current_state;
    }
    return res;
}

auto
FMUStateMachine::actionState (FMUState state) -> bool
{
    /* waiting_for_tasking is exempted alongside searching: it is SMM reporting
     * it has nothing to search right now, not a command to stop searching, so
     * the SMM searching role (and its background acquire-retry loop) must stay
     * granted -- cancelling it here would permanently starve the retry loop
     * after the first failure, since nothing else ever re-grants it short of a
     * fresh explicit FSS continue. */
    if (state != fmu_state_searching && state != fmu_state_waiting_for_tasking)
    {
        this->smm.cancelSearch ();
    }
    /* searching is driven by SMM (which owns the mission upload), not a direct MAV
     * action whose transmission we track, so it counts as "sent". */
    bool sent = true;
    switch (state)
    {
        case fmu_state_manual:
            /* Tell MAV to exit auto mode */
            sent = this->mav.setMode (flight_mode_manual);
            break;
        case fmu_state_searching:
            /* Tell SMM to implement the search */
            this->smm.search (this->mav.getCurrentPosition ());
            break;
        case fmu_state_rtl:
        case fmu_state_failsafe:
        case fmu_state_low_battery:
        case fmu_state_waiting_for_tasking:
            /* Tell MAV to RTL. When the MAV link is down (e.g. the comms-loss
             * failsafe fired precisely because telemetry was lost), the send is
             * skipped (sendMavLinkMsg short-circuits with the link down), so the
             * RTL does not reach the autopilot now. ArduPilot's own comms/GCS
             * failsafe is the immediate backstop; in addition, setMavCommsFailure
             * re-commands whatever state is current on the link's down->up edge,
             * so the autopilot is re-driven when the link returns --
             * unconditionally, and without anything here having to record that
             * this send failed.
             * waiting_for_tasking commands the identical RTL flight mode as a real
             * RTL -- only the cancelSearch() exemption above and the FMUState
             * label itself differ. */
            sent = this->mav.setMode (flight_mode_rtl);
            break;
        case fmu_state_goto:
            /* Tell MAV to Goto the commanded position (carried in with the goto
             * command, see fss_command_target). gotoPosition only stashes the
             * target (it transmits nothing), so the goto's transmission result is
             * entirely the following setMode(); that is what `sent` tracks.
             * IMPORTANT: `sent` here only reflects the opening MISSION_COUNT
             * packet, not the whole (request-driven) mission upload, so a true
             * return is not evidence the goto took effect — unlike
             * RTL/failsafe/low-battery/terminate, where the single packet IS the
             * whole command. What that costs is narrower than it once was: a link
             * drop mid-upload IS re-driven, because the down edge takes the FMU
             * to failsafe and the up edge re-enters fmu_state_goto, arriving back
             * here to re-send commandGoto()'s MISSION_COUNT from the start (as
             * does reassertState() after a detected autopilot restart). What
             * nothing re-drives is an upload that dies with the link still up —
             * a MISSION_ACK that is rejected, or that never arrives — because the
             * re-apply is keyed on a comms edge or a restart, not on upload
             * completion, and there is no cheap way to re-drive a mid-upload
             * handshake from here. Nor are the two equally visible:
             * mav_connection warns about the link-drop case as it happens
             * (goto_ack_pending, mavlink.cpp), while a goto killed by a rejected
             * or never-delivered MISSION_ACK on a live link goes unlogged. */
            this->mav.gotoPosition (this->fss_command_target.position);
            sent = this->mav.setMode (flight_mode_goto);
            break;
        case fmu_state_hold:
            /* Tell MAV to Circle/Hold Position */
            sent = this->mav.setMode (flight_mode_hold);
            break;
        case fmu_state_altitude_adjust:
            /* Tell MAV to adjust to the commanded altitude (carried in with the
             * altitude command, see fss_command_target). */
            sent = this->mav.setAltitude (this->fss_command_target.altitude);
            break;
        case fmu_state_disarmed:
            /* Tell MAV to disarm the aircraft */
            sent = this->mav.disarm ();
            break;
        case fmu_state_terminate:
            /* Tell MAV to terminate the flight */
            sent = this->mav.terminate ();
            break;
    }

    if (this->state_change_cb)
    {
        this->state_change_cb (state);
    }
    return sent;
}

auto
FMUStateMachine::latchEngaged () const -> bool
{
    return this->terminated || this->low_battery || this->fss_comms_lost || this->mav_comms_lost
           || this->altitude_breach;
}

auto
FMUStateMachine::requestDisarm () -> FSSCommandResolution
{
    FSSCommandResolution res;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        /* A repeat DISARM replaces one still waiting; the event loop has
         * already acked the earlier one superseded. */
        this->disarm_request.reset ();
        if (this->latchEngaged ())
        {
            /* The latch is in control, exactly as for any other command. Not
             * retained in fss_command: see FSSNewCommand() in fmu.hpp. */
            res.outcome = fss_command_superseded;
            res.superseding_state = this->current_state;
            return res;
        }
    }
    /* Outside the lock, as actionState() is: an IMAV call must not be made from
     * inside the critical section (docs/threading.md). Nothing can answer it
     * before disarm_request is set below: the answer is an event, and this is
     * the event loop. */
    auto request_id = this->mav.requestDisarm ();
    if (!request_id.has_value ())
    {
        res.outcome = fss_command_rejected;
        return res;
    }
    {
        std::lock_guard<std::mutex> lk (this->lock);
        this->disarm_request = request_id;
        this->disarm_request_was_disarmed = this->current_state == fmu_state_disarmed;
    }
    res.outcome = fss_command_pending;
    return res;
}

auto
FMUStateMachine::disarmResult (uint64_t request_id, DisarmResult result) -> std::optional<FSSCommandResolution>
{
    this->assert_event_loop_thread ();
    std::optional<FMUState> changed_to;
    FSSCommandResolution res;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        if (this->disarm_request != request_id)
        {
            return std::nullopt;
        }
        this->disarm_request.reset ();
        if (result != DisarmResult::accepted)
        {
            res.outcome = fss_command_rejected;
            return res;
        }
        this->fss_command = fss_cmd_disarm;
        this->fss_command_target = {};
        changed_to = this->updateState ();
        /* Actioned whatever updateState() chose: the autopilot has disarmed,
         * and that is what the operator needs to hear. A latch that engaged
         * while the answer was in flight still holds current_state, but an
         * aircraft that has disarmed is on the ground; nothing it would do
         * undoes that. So transitioned is not whether the FMU's state moved
         * (under a latch it does not, and FSS would be told noop) but whether
         * the aircraft did: only a DISARM of an aircraft already disarmed
         * (ArduPilot accepts it) is a noop, as any other already-in-state
         * command is. Judged by the FMU's state when the DISARM was sent: a
         * latch engaging during the wait moves current_state off disarmed
         * without the aircraft arming. */
        res.outcome = fss_command_actioned;
        res.transitioned = !this->disarm_request_was_disarmed;
    }
    if (changed_to)
    {
        /* Re-sends a plain disarm the autopilot has just accepted, which it
         * accepts again; the rest of entering the state (cancelling the search,
         * the state-change report) is what this is for. */
        this->actionState (*changed_to);
    }
    return res;
}

auto
FMUStateMachine::FSSNewCommand (FSSCommand cmd, const FSSCommandTarget &target) -> FSSCommandResolution
{
    this->assert_event_loop_thread ();
    if (cmd == fss_cmd_disarm)
    {
        return this->requestDisarm ();
    }
    std::optional<FMUState> changed_to;
    FSSCommandResolution resolution;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        /* This command replaces a DISARM still waiting for the autopilot's
         * answer; the event loop acks that DISARM superseded. */
        this->disarm_request.reset ();
        this->fss_command = cmd;
        /* Retain the command's target atomically with the command itself, so a
         * later re-entry into goto/altitude (e.g. a comms latch clearing) actions
         * the target this command carried. */
        this->fss_command_target = target;
        /* What the command alone maps to, ignoring the priority latches; shared
         * with updateState()'s comms-okay branch so the two cannot diverge. */
        FMUState desired = this->commandedState ();
        changed_to = this->updateState ();
        resolution = this->resolveFSSCommand (desired, changed_to);
    }
    if (changed_to)
    {
        this->actionState (*changed_to);
    }
    return resolution;
}

void
FMUStateMachine::SMMNewCommand (SMMCommand cmd)
{
    this->assert_event_loop_thread ();
    std::optional<FMUState> changed_to;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        this->smm_command = cmd;
        changed_to = this->updateState ();
    }
    if (changed_to)
    {
        this->actionState (*changed_to);
    }
}

void
FMUStateMachine::setLowBattery (bool low)
{
    this->assert_event_loop_thread ();
    std::optional<FMUState> changed_to;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        if (low)
        {
            /* Count consecutive low readings, saturating at the latch count so a
             * long flight cannot overflow the counter. The latch engages once
             * low_battery_latch_count readings have arrived in a row, which
             * rejects a single spurious sample. */
            if (this->low_battery_count < low_battery_latch_count)
            {
                this->low_battery_count++;
            }
            if (this->low_battery_count >= low_battery_latch_count && !this->low_battery)
            {
                this->low_battery = true;
                changed_to = this->updateState ();
            }
        }
        else
        {
            /* A healthy reading resets the run of low samples. The latch itself
             * is deliberately *not* cleared: once a critically low battery has
             * grounded the aircraft, a later optimistic reading must not release
             * it — recovery requires a restart. */
            this->low_battery_count = 0;
        }
    }
    if (changed_to)
    {
        this->actionState (*changed_to);
    }
}

void
FMUStateMachine::setCurrentAltitude (bool fix_valid, double altitude_agl_m)
{
    this->assert_event_loop_thread ();
    std::optional<FMUState> changed_to;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        /* A non-finite reading (NaN/Inf) is treated the same as an invalid
         * fix -- neither trips nor clears the latch, and does not disturb an
         * in-progress debounce run. Deliberately NOT rejecting negative
         * values: AGL can be legitimately negative just after takeoff or on
         * sloped terrain, so a negative reading is real data, not garbage. */
        if (fix_valid && std::isfinite (altitude_agl_m))
        {
            if (over_altitude_cap (altitude_agl_m, this->altitude_cap_m))
            {
                /* Count consecutive over-cap readings, saturating at the latch
                 * count so a long breach cannot overflow the counter. A
                 * healthy-side run in progress is abandoned: an over-cap
                 * reading means the aircraft has not actually cleared the cap
                 * yet. */
                if (this->altitude_breach_count < altitude_breach_latch_count)
                {
                    this->altitude_breach_count++;
                }
                this->altitude_clear_count = 0;
                if (this->altitude_breach_count >= altitude_breach_latch_count && !this->altitude_breach)
                {
                    this->altitude_breach = true;
                    changed_to = this->updateState ();
                }
            }
            else
            {
                /* Mirror image: count consecutive under-cap readings to clear
                 * the latch. Unlike low_battery, this latch is self-clearing
                 * -- once altitude_breach_latch_count readings in a row are
                 * back under the cap, control returns to whatever FSS/SMM
                 * command is current. */
                if (this->altitude_clear_count < altitude_breach_latch_count)
                {
                    this->altitude_clear_count++;
                }
                this->altitude_breach_count = 0;
                if (this->altitude_clear_count >= altitude_breach_latch_count && this->altitude_breach)
                {
                    this->altitude_breach = false;
                    changed_to = this->updateState ();
                }
            }
        }
        /* fix_valid == false: no trustworthy reading, so neither counter nor
         * the latch is touched. */
    }
    if (changed_to)
    {
        this->actionState (*changed_to);
    }
}

void
FMUStateMachine::setCommsFailure (bool failed)
{
    this->assert_event_loop_thread ();
    std::optional<FMUState> changed_to;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        this->fss_comms_lost = failed;
        changed_to = this->updateState ();
    }
    if (changed_to)
    {
        this->actionState (*changed_to);
    }
}

void
FMUStateMachine::setMavCommsFailure (bool failed)
{
    this->assert_event_loop_thread ();
    std::optional<FMUState> changed_to;
    bool recovered = false;
    FMUState reassert = fmu_state_manual;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        /* A genuine down->up edge, not a redundant "still okay" report. The
         * heartbeat loop only ever reports edges, so in production this is
         * simply "the link came back". */
        recovered = this->mav_comms_lost && !failed;
        this->mav_comms_lost = failed;
        changed_to = this->updateState ();
        reassert = this->current_state;
    }
    if (changed_to)
    {
        /* A clearing latch (the comms failsafe itself) transitions back to the
         * commanded state, which re-commands the autopilot on the way in. */
        this->actionState (*changed_to);
    }
    else if (recovered)
    {
        /* The link came back with no transition to re-drive: a non-clearing
         * latch (low-battery, a still-current terminate) held current_state the
         * whole time. Re-command it regardless of whether the original send
         * succeeded — the gap may have been an autopilot reboot, which this end
         * cannot distinguish from a link drop and which leaves the autopilot
         * with no memory of the command. This supersedes an earlier, narrower
         * replay-only-if-the-send-failed rule, which silently lost a
         * successfully-transmitted RTL to a reboot. */
        this->actionState (reassert);
    }
}

void
FMUStateMachine::reassertState ()
{
    this->assert_event_loop_thread ();
    FMUState state = fmu_state_manual;
    {
        std::lock_guard<std::mutex> lk (this->lock);
        state = this->current_state;
    }
    this->actionState (state);
}

auto
FMUStateMachine::isSearching () -> bool
{
    std::lock_guard<std::mutex> lk (this->lock);
    return this->current_state == fmu_state_searching;
}

auto
FMUStateMachine::isWaitingForTasking () -> bool
{
    std::lock_guard<std::mutex> lk (this->lock);
    return this->current_state == fmu_state_waiting_for_tasking;
}

FMUStateMachine::FMUStateMachine (IMAV &t_mav, ISMM &t_smm, int t_low_battery_latch_count, uint16_t t_altitude_cap_m,
                                  int t_altitude_breach_latch_count)
    : low_battery_latch_count (t_low_battery_latch_count), altitude_breach_latch_count (t_altitude_breach_latch_count),
      altitude_cap_m (t_altitude_cap_m), mav (t_mav), smm (t_smm), state_change_cb{}
{
}

void
FMUStateMachine::setStateChangeCB (std::function<void (FMUState)> cb)
{
    std::lock_guard<std::mutex> lk (this->lock);
    this->state_change_cb = std::move (cb);
}