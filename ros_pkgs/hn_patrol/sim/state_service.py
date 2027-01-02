# SPDX-License-Identifier: Apache-2.0
"""M17 SIM. Bounded zero-timeout polls after the 20 ms control window."""
import time


MIN_SPINS = 6
BUDGET_NS = 1_000_000
PROFILE = dict(min_spins=MIN_SPINS, budget_ns=BUDGET_NS)


def top_up(poll, prior, *, clock=time.monotonic_ns):
    """Give the single-threaded executor a chance to handle queued state and STOP.

    The caller already counted every spin in the normal tick. Supply a zero-argument
    poll that runs one spin_once(timeout_sec=0.). ROS does not indicate whether
    it dispatched a callback, so these counts measure attempts only.

    The time budget limits starting another poll. One callback or OS preemption
    may itself take longer. Report that full cost and propagate callback errors.
    This routine never waits for freshness or reads or rewrites grant timestamps.
    """
    if type(prior) is not int or prior < 0:
        raise ValueError("invalid spin count")
    start = end = clock()
    polls = 0
    while prior + polls < MIN_SPINS and end - start < BUDGET_NS:
        poll()
        polls += 1
        now = clock()
        if now < end:
            raise ValueError("non-monotonic service clock")
        end = now
    return dict(prior=prior, polls=polls, start_ns=start, end_ns=end,
                budget_hit=end-start >= BUDGET_NS)
