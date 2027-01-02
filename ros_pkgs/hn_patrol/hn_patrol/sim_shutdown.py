# SPDX-License-Identifier: Apache-2.0
"""Combine independent SIM shutdown observations, without granting any authority."""


def veto_shutdown(drive, driver, receiver, *, released):
    """A locked, locally supported robot must remain ineligible for normal use."""
    m, a = driver.motion, driver.assessment
    stopped = drive.final_veto_stop_confirmed()
    retired = (receiver["retired"] is True and receiver["velocity"] is None
               and receiver["run_id"] == driver.run == m.run_id
               and receiver["generation"] == driver.gen == m.generation)
    # The simulated device emergency and physical interlock are distinct.
    # A second fault that cuts motor power cannot prove an active local hold.
    locked = a.held_without_authority is True and a.eligible is False and a.estop_latched is False
    return dict(reason=drive.final_veto_reason, local_stop=stopped, released=released,
                receiver_retired=retired, guard_locked=locked,
                confirmed=bool(drive.final_veto_reason and stopped is True and released is True and retired and locked),
                restart_allowed=False)
