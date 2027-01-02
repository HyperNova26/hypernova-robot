# SPDX-License-Identifier: Apache-2.0
"""Independent loopback WSS process crashes during an active two-job patrol."""
import asyncio
import unittest

from cloud_support import CloudFixture


class Restart(CloudFixture):
    async def moving(self):
        async with asyncio.timeout(3):
            while True:
                state = await self.rpc("state")
                if state["goal"] and state["robot"]["speed"] > 0:
                    return state
                await asyncio.sleep(.025)

    async def restart(self, *, relay):
        state = await self.claim()
        for route in (1, 2):
            await self.rpc("command", dict(action="enqueue", request_id=f"m48-job-{route}",
                           ticket=state["session"]["ticket"], params=dict(
                               route_id=route, expected_queue_version=state["queue_version"])))
            state = await self.rpc("state")
        arm = dict(action="arm", request_id="m48-start", ticket=state["session"]["ticket"],
                   params=dict(run_id=None, expected_queue_version=state["queue_version"]))
        await self.rpc("command", arm)
        before = await self.moving()
        old_media, old_token = self.media, self.token
        old_ticket = before["session"]["ticket"]
        queue = [item["id"] for item in before["queue"]]
        self.assertEqual(len(queue), 2)

        victim, survivor = (self.relay, self.robot) if relay else (self.robot, self.relay)
        victim.kill()
        await victim.wait()
        await self.ws.close()
        if relay:
            await self.start_relay()
        else:
            self.robot = await self.launch(*self.robot_args)
        await self.connect()
        self.assertIsNone(survivor.returncode)
        held = await self.rpc("state")
        self.assertEqual(held["store_id"], before["store_id"])
        self.assertEqual(held["event_stream"] == before["event_stream"], relay)
        self.assertEqual(held["reason"], "DISCONNECTED" if relay else "RESTART")
        self.assertEqual(held["queue_state"], "HELD")
        self.assertEqual(held["run_id"], before["run_id"])
        self.assertEqual([item["id"] for item in held["queue"]], queue)
        self.assertIsNone(held["goal"])
        self.assertFalse(any(held["robot"]["command"]))
        self.assertIsNone(held["session"]["owner"])
        self.assertFalse(held["session"]["mine"])
        await self.rpc("release", {}, status=403)
        async with self.http.get(self.origin + "/v1/clips", headers=old_media) as response:
            self.assertEqual(response.status, 403)

        state = await self.claim()
        self.assertNotEqual(self.token, old_token)
        await self.rpc("heartbeat", dict(ticket=old_ticket, seq=1), status=400)
        await self.rpc("command", arm, status=400)
        resume = dict(action="resume", request_id="m48-resume", ticket=old_ticket,
                      params=dict(run_id=before["run_id"], expected_queue_version=state["queue_version"]))
        await self.rpc("command", resume, status=400)
        state = await self.rpc("state")
        self.assertEqual(state["queue_state"], "HELD")
        self.assertFalse(any(state["robot"]["command"]))
        await self.rpc("command", dict(resume, ticket=state["session"]["ticket"]))
        after = await self.moving()
        self.assertEqual(after["run_id"], before["run_id"])
        self.assertEqual(after["attempt"], before["attempt"] + 1)
        self.assertEqual([item["id"] for item in after["queue"]], queue)

    async def test_relay_restart_with_live_robot(self):
        await self.restart(relay=True)

    async def test_robot_restart_with_live_relay(self):
        await self.restart(relay=False)


if __name__ == "__main__":
    unittest.main(verbosity=2)
