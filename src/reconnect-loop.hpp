#pragma once

#include <chrono>

/* How often the FSS client library is asked to look for a silent or lost
 * server. The library notices silence only when it is asked, and the aircraft
 * must be returning to launch within 30 s of the last FSS message, so this is
 * fixed rather than following reconnect_interval_s. The library backs off dials
 * that fail, but a server that accepts the connection and then drops it is
 * redialled on every check. */
constexpr std::chrono::seconds fss_check_interval{ 1 };

/* Works, then waits, until running() is false: check_fss() on every pass, and
 * retry_links() on the first pass and then once retry_interval has gone by
 * since it last returned. A retry can block, so check_fss() runs again straight
 * after it, unless shutting down: a link that has just come back must not resume the mission on an
 * FSS status that is out of date. wait(d) sleeps for up to d and returns early on
 * shutdown. now() is a parameter so tests can use a fake clock. */
template <typename Running, typename Now, typename CheckFss, typename RetryLinks, typename Wait>
void
run_reconnect_loop (std::chrono::seconds retry_interval, Running running, Now now, CheckFss check_fss,
                    RetryLinks retry_links, Wait wait)
{
    auto next_retry = now ();
    while (running ())
    {
        check_fss ();
        if (now () >= next_retry)
        {
            retry_links ();
            next_retry = now () + retry_interval;
            if (running ())
            {
                check_fss ();
            }
        }
        wait (fss_check_interval);
    }
}
