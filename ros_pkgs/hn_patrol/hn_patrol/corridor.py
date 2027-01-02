# SPDX-License-Identifier: Apache-2.0
"""Run-scoped route amendments for the single-robot SIM. Never edit the saved route."""
import hashlib
import json
import math
import time

from .energy import RESERVE
from .engine import Patrol, STOP_FRESH_S, join, length
from .localization import ANGLES, ScanLocalizer
from .obstacle import CorridorGuard, SCAN_TTL_NS
from .queue import require
from .route import BODY_RADIUS, CORRIDOR, _xy
from .store import encode


WAIT_S = 3.
DRIFT_M = .04
DRIFT_RAD = .07
PLANNING_MARGIN = .10


def distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    u = ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / (dx*dx+dy*dy) if dx or dy else 0.
    t = min(1., max(0., u))
    return math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)


def clear(path, obstacles, margin=0.):
    """Continuous swept disk, including the endpoint when already at the destination."""
    return bool(path) and all(distance(center, a, b) > BODY_RADIUS + center[2] + margin
                              for a, b in zip(path, path[1:] or path) for center in obstacles)


def covered(a, b, original, depth=0):
    """The capsule around one edge is convex. Subdivide chords spanning corners.

    At the subdivision limit reject uncertain chords, even if both endpoints
    are safe. Sampling just the vertices could authorize a corner shortcut.
    """
    for x, y in zip(original, original[1:] or original):
        if distance(a, x, y) <= CORRIDOR and distance(b, x, y) <= CORRIDOR:
            return True
    if depth >= 10 or a == b:
        return False
    mid = [(x+y)*.5 for x, y in zip(a, b)]
    return covered(a, mid, original, depth+1) and covered(mid, b, original, depth+1)


def valid_path(campus, path, original, obstacles):
    return (clear(path, obstacles) and all(campus.free(*p) for p in path)
            and all(covered(a, b, original) and campus._clear(a, b)
                    for a, b in zip(path, path[1:] or path)))


def bypass(campus, original, remaining, obstacles):
    """Search bounded left/right offsets only on obstructed edges. No free-space fallback."""
    route = [remaining[0]]
    for a, b in zip(remaining, remaining[1:]):
        if clear([a, b], obstacles):
            route.append(b)
            continue
        size = math.dist(a, b)
        require(size > 0 and clear([a], obstacles) and clear([b], obstacles), "INTERVENTION")
        ux, uy = (b[0]-a[0])/size, (b[1]-a[1])/size
        hits = [(x-a[0])*ux + (y-a[1])*uy for x, y, r in obstacles
                if distance((x, y), a, b) <= BODY_RADIUS+r]
        # Keep a straight portion beside the obstruction so smoothing by a
        # tracking controller does not need to pass through a single apex.
        lo = max(.1*size, min(hits)-.5)
        hi = min(.9*size, max(hits)+.5)
        require(lo <= hi, "INTERVENTION")
        for offset in (.36, -.36, .43, -.43, .28, -.28, .47, -.47, .20, -.20):
            middle = [[a[0]+t*ux-offset*uy, a[1]+t*uy+offset*ux] for t in (lo, hi)]
            candidate = [a, *middle, b]
            if (clear(candidate, obstacles, PLANNING_MARGIN)
                    and valid_path(campus, candidate, original, obstacles)):
                route.extend(candidate[1:])
                break
        else:
            raise ValueError("INTERVENTION")
    require(valid_path(campus, route, original, obstacles), "INTERVENTION")
    return route


def near(pose, obs):
    return (math.dist(pose[:2], obs.xy) <= DRIFT_M
            and abs(math.remainder(pose[2]-obs.yaw, math.tau)) <= DRIFT_RAD)


def token(payload):
    return hashlib.sha256(encode(payload).encode()).hexdigest()


def strip_aligned(campus, proposal, pose):
    """Fixed SIM strips permit only short, nearly aligned re-entry.

    Nav2 following a short strip backwards cannot correct arbitrary lateral
    error or heading before it encounters the opposite endpoint.
    """
    a, b = proposal["original"][0], proposal["original"][-1]
    if b[0] < a[0]:  # keep a forward body heading when backing home
        a, b = b, a
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    if abs(math.remainder(pose[2] - yaw, math.tau)) > .16:
        return False
    try:
        campus.rejoin(pose[:2], dict(path=[a, b], map_version=proposal["map_version"]), corridor=.08)
    except ValueError:
        return False
    return campus._clear(pose[:2], proposal["original"][-1])


class CorridorPatrol(Patrol):
    """Opt-in SIM only. Closures are latched map exclusions, not LiDAR clearance grants."""

    drawn_routes = False

    def __init__(self, db_path, campus, mode="SIM", *, plan_detour=bypass, alignment=None, **kwargs):
        require(mode == "SIM", "SIM_ONLY")
        require(callable(plan_detour) and (alignment is None or callable(alignment)), "INVALID_ROUTE_POLICY")
        self._plan_detour = plan_detour
        self._alignment = alignment
        super().__init__(db_path, campus, mode, **kwargs)
        self._prior = None
        if self.state["run_id"]:
            with self.transaction():
                # A pre-charge at the dock has no patrol leg to rejoin yet.
                # Requiring the patrol energy here would block the very
                # charge needed to make that energy available.
                s = self.state
                # A scan from an earlier process cannot certify a new session.
                s.pop("registration", None)
                retry = s["charge_id"] and not s["started"] and not s["interrupted"]
                self._invalidate("CHARGE_RETRY" if retry else "REJOIN")

    def aligned(self, proposal, pose):
        return self._alignment is None or self._alignment(self.map, proposal, pose)

    def check_alignment(self, proposal, pose):
        require(self.aligned(proposal, pose), "REJOIN_ALIGNMENT")

    def _invalidate(self, kind):
        s = self.state
        s.update(review_kind=kind, detour=None, return_review=None, review_seq=s.get("review_seq", 0)+1)
        self.changed()

    def require_rejoin(self):
        """Called on every manual grant, even ones released before a nonzero sample."""
        with self.transaction():
            s = self.state
            if s["run_id"]:
                require(s["phase"] == "HELD" and not s["charge_id"] and not s["early"], "WAIT_FOR_SAFE_STOP")
                self._invalidate("REJOIN")
                self.event("REJOIN_REQUIRED", index=s["idx"])

    def set_exclusions(self, obstacles, *, sensed=False):
        """Replace one source's closures without releasing the other source's disks."""
        require(isinstance(obstacles, (tuple, list)) and len(obstacles) <= 32, "EXCLUSIONS")
        for row in obstacles:
            require(isinstance(row, (list, tuple)) and len(row) == 3
                    and all(type(v) in (int, float) and math.isfinite(v) for v in row)
                    and 0 < row[2] <= 3., "EXCLUSIONS")
            self.map.world_to_pixel(row[:2])
        with self.transaction():
            s = self.state
            # Older persisted closures have no sensor provenance. Treat them
            # as explicit; fresh range data must never erase a manual closure.
            explicit = s.get("explicit_exclusions", s.get("exclusions", []))
            observed = s.get("scan_exclusions", [])
            items = sorted([list(o) for o in obstacles])
            if (observed if sensed else explicit) == items:
                return
            explicit, observed = (explicit, items) if sensed else (items, observed)
            s.update(explicit_exclusions=explicit, scan_exclusions=observed)
            items = sorted(map(list, set(map(tuple, explicit + observed))))
            if items == s.get("exclusions", []):
                self.changed()
                return
            s["exclusions"] = items
            self.event("EXCLUSIONS", obstacles=items)
            if s.get("station_review"):
                self._hold("INTERVENTION")
            elif s.get("review_kind"):
                self._invalidate("REJOIN")
            if s["goal"] and not clear(s["goal"]["path"], items):
                self._wait_for_route()

    def _hold(self, reason):
        # A pause, link loss or other interlock can supersede WAIT_CLEAR.
        # Never leave a stranded wait flag or let a new request skip review.
        s = self.state
        if s.pop("station_review", None):
            self._invalidate("REJOIN")
        if s.get("closure_wait"):
            s["closure_wait"] = False
            self._invalidate(s.get("review_kind") or "REJOIN")
        super()._hold(reason)

    def _finish(self, status, reason):
        closures = {k: self.state[k] for k in ("exclusions", "scan_exclusions", "explicit_exclusions")
                    if k in self.state}
        super()._finish(status, reason)
        self.state.update(closures)

    def step_allowed(self, a, b):
        """Last check at the motion receiver. A second corridor around a detour is not approved."""
        s = self.state
        if not clear([a, b], s.get("exclusions", [])):
            return False
        if s["goal"] and s["goal"]["kind"] == "PATROL" and s.get("amendment"):
            return covered(a, b, self._patrol_path(self._cached["segments"][s["idx"]]))
        return True

    def _wait_for_route(self):
        s = self.state
        if s["charge_id"] or s["early"]:
            return self._hold("INTERVENTION")
        if s["goal"]:
            self.event("REVOKE", goal_id=s["goal"]["id"], reason="OBSTACLE")
        now = self.clock()
        s.update(goal=None, reason="OBSTACLE", obstacle_since=now, closure_wait=True,
                 detour_after=now+WAIT_S)
        self._phase("WAIT_CLEAR")

    def _reviewable(self):
        o = self.obs
        return (o and not o.block and o.still and o.control not in ("TELEOP", "ERROR", "ESTOP")
                and not o.obstacle and 0 <= self.clock()-self._observed_at < STOP_FRESH_S
                and 0 <= time.monotonic()-self._observed_steady < STOP_FRESH_S)

    def _recoverable(self):
        s = self.state
        fix = s.get("registration")
        return (not s.get("lost") or (fix and near(fix["pose"], self.obs)
                and self._observed_at > fix["captured_at"]
                and 0 <= self.clock()-fix["captured_at"] < SCAN_TTL_NS/1e9))

    def relocalize(self, captured_at, ranges):
        """Require a new valid local scan after loss. Never overwrite an estimate with simulator truth."""
        with self.transaction():
            s = self.state
            require(s.get("lost") and self._prior and self._reviewable(), "LOCALIZATION_NOT_READY")
            require(type(captured_at) in (float, int) and s["lost_at"] < captured_at <= self.clock()
                    and self.clock()-captured_at < SCAN_TTL_NS/1e9
                    and captured_at > s.get("registration", {}).get("captured_at", -1.), "SCAN_STALE")
            require(CorridorGuard(ANGLES).observe(captured_at, ranges), "SCAN_INVALID")
            local = ScanLocalizer(self.map, self._prior)
            local.predict(.02, (0., 0., 0.))
            local.correct(.02, ranges)
            pose = local.pose.tolist()
            require(local.mode == "TRACKING" and local.matches >= 8 and near(pose, self.obs)
                    and self.map.free(*pose[:2]), "REGISTRATION_FAILED")
            if s.get("detour") and not self._recoverable():
                self._invalidate("RELOCALIZED")
            s["registration"] = dict(captured_at=captured_at, pose=pose, matches=local.matches)
            if not s.get("detour"):
                self.event("RELOCALIZED", **s["registration"])
            return pose

    def _candidate(self, original, remaining, obstacles):
        # A planner may modify its working copy. Only the mission owns the
        # approved leg, the closure set and the pose from which the leg resumes.
        result = self._plan_detour(self.map, [p[:] for p in original], [p[:] for p in remaining],
                                   [disk[:] for disk in obstacles])
        require(isinstance(result, (tuple, list)) and result, "INTERVENTION")
        path = [_xy(p) for p in result]
        require(path[0] == remaining[0], "INTERVENTION")
        return path

    def _check_remaining(self, path, route):
        s = self.state
        legs = route["segments"][s["idx"]:]
        obstacles = s.get("exclusions", [])
        require(path[-1] == legs[0]["path"][-1]
                and valid_path(self.map, path, self._patrol_path(legs[0]), obstacles), "INTERVENTION")
        rest = [pt["path"] for pt in legs[1:]] + [route["access"]]
        require(all(clear(p, obstacles) and all(self.map._clear(a, b) for a, b in zip(p, p[1:]))
                    for p in rest), "INTERVENTION")
        distance_m = length(path) + sum(map(length, rest))
        need = RESERVE + self.energy.cost(distance_m, sum(p["inspect"] for p in legs))
        require(self.obs.soc + 1e-12 >= need, "INSUFFICIENT_RESERVE")
        return distance_m

    def _check_station_path(self, path):
        s, o = self.state, self.obs
        require((not s["charge_id"] or o.station_available) and path[-1] == self.map.station
                and valid_path(self.map, path, s["return_path"], s.get("exclusions", [])), "INTERVENTION")
        distance_m = length(path)
        require(o.soc + 1e-12 >= RESERVE + self.energy.cost(distance_m), "INSUFFICIENT_RESERVE")
        return distance_m

    def _station_path(self):
        """Do not reproject to a different leg between approval and dispatch."""
        s, o = self.state, self.obs
        review = s.get("station_review")
        if not review:
            return super()._station_path()
        # A stationary charge retry never grants permission to approach the dock.
        require(review["kind"] != "CHARGE_RETRY", "INTERVENTION")
        if review["kind"] == "EARLY_RETURN":
            require(self._reviewable() and not any(o.command), "WAIT_FOR_SAFE_STOP")
            require(o.station_available, "INTERVENTION")
        require(token({k: v for k, v in review.items() if k != "token"}) == review["token"]
                and (review["goal_kind"], review["name"]) == self._station_target()
                and review["charge_id"] == s["charge_id"] and review["original"] == s["return_path"]
                and review["obstacles"] == s.get("exclusions", [])
                and near(review["pose"], o), "DETOUR_CHANGED")
        self.check_alignment(review, [*o.xy, o.yaw])
        path = join([o.xy], review["path"])
        self._check_station_path(path)
        return path

    def _begin_return(self):
        review = self.state.get("station_review")
        if not review:
            return super()._begin_return()
        # A small change in pose must never select a different edge of a loop.
        self.state.update(early=True, return_path=review["original"])
        self._return_estimate(self._station_path())

    def _proposal(self, route, kind, goal_kind, name, original, path, distance_m, **extra):
        s, o = self.state, self.obs
        proposal = dict(kind=kind, index=s["idx"], name=name, original=original,
                        goal_kind=goal_kind, charge_id=s["charge_id"],
                        path=path, pose=[*o.xy, o.yaw], map_version=self.map.version,
                        run_id=s["run_id"], attempt=s["attempt"], route_token=route["token"],
                        sequence=s["review_seq"], obstacles=s.get("exclusions", []),
                        remaining_m=distance_m, **extra)
        proposal["token"] = token(proposal)
        return proposal

    def _offer_return(self, route):
        """Only the approved prefix is needed to abandon the unfinished visits."""
        s, o = self.state, self.obs
        if (s.get("lost") or not s["started"] or s["charge_id"] or s["early"] or s.get("return_review")
                or not o.station_available or o.pack != s["pack"] or any(o.command)
                or o.docked is not False or o.charging is not False or math.dist(o.xy, self.map.station) <= .2):
            return
        try:
            # Rejoin performs the map sweep. _backtrack also checks the latched disks.
            path = self._backtrack()
        except ValueError:
            # A blocked retreat need not block a safe continuation.
            return
        distance_m = length(path)
        required_soc = RESERVE + self.energy.cost(distance_m)
        if path[-1] != self.map.station or o.soc + 1e-12 < required_soc:
            return
        s["return_review"] = self._proposal(route, "EARLY_RETURN", "RETURN", "EARLY_RETURN",
                                            path, path, distance_m, required_soc=required_soc)

    def _review(self):
        s, o = self.state, self.obs
        if not s.get("review_kind") or s["phase"] != "HELD" or not s["run_id"]:
            return
        if s["charge_id"] and (s["review_kind"] == "CHARGE_RETRY" or not s["started"]
                               or (self._reviewable() and math.dist(o.xy, self.map.station) <= .2)):
            if s["review_kind"] != "CHARGE_RETRY":
                self._invalidate("CHARGE_RETRY")
            return
        pending = s.get("detour")
        home = s.get("return_review")
        if not self._reviewable() or not self._recoverable():
            if pending or home:
                self._invalidate(s["review_kind"])
            return
        if any(p and not near(p["pose"], o) for p in (pending, home)):
            self._invalidate(s["review_kind"])
            pending = home = None
        if pending and (home or s["charge_id"] or s["early"] or s.get("lost")):
            return
        try:
            route = self._check_route()
            if self.clock() >= s.get("detour_after", 0.):
                self._offer_return(route)
            if pending:
                return
            if s["charge_id"] or s["early"]:
                goal_kind, name = self._station_target()
                original = s["return_path"]
                path = remaining = self._station_path()
                distance_m = self._check_station_path(path)
            else:
                leg = route["segments"][s["idx"]]
                goal_kind, name = "PATROL", leg["name"]
                original = self._patrol_path(leg)
                remaining = super()._next_path()
                if (self.clock() < s.get("detour_after", 0.) and
                        not clear(remaining, s.get("exclusions", []))):
                    return
                path = self._candidate(original, remaining, s.get("exclusions", []))
                distance_m = self._check_remaining(path, route)
        except ValueError:
            self._hold("INTERVENTION")
            return
        kind = "DETOUR" if path != remaining else s["review_kind"]
        proposal = self._proposal(route, kind, goal_kind, name, original, path, distance_m)
        s["detour"] = proposal
        self.event("PATH_PROPOSED", proposal=proposal)
        self._hold(kind + "_REVIEW")

    def _control(self, action, args):
        s = self.state
        if action in ("resume", "return"):
            require(not s.get("closure_wait"), "WAIT_FOR_CLEARANCE")
            require(not s.get("lost") or (self._reviewable() and self._recoverable()), "LOCALIZATION_LOST")
            returning = action == "return"
            require(("detour_token" if returning else "return_token") not in args, "DETOUR_CHANGED")
            if s.get("review_kind") == "CHARGE_RETRY":
                require(action == "resume" and s["charge_id"] and "detour_token" not in args and
                        self._reviewable() and self.obs.station_available and
                        math.dist(self.obs.xy, self.map.station) <= .2, "INTERVENTION")
                s["station_review"] = dict(kind="CHARGE_RETRY")
                s["review_kind"] = None
            elif s.get("review_kind"):
                review = s.get("return_review" if returning else "detour")
                require(review and args.get("return_token" if returning else "detour_token") == review["token"]
                        and token({k: v for k, v in review.items() if k != "token"}) == review["token"],
                        "RETURN_APPROVAL_REQUIRED" if returning else "DETOUR_APPROVAL_REQUIRED")
                require(self._reviewable() and near(review["pose"], self.obs), "WAIT_FOR_SAFE_STOP")
                route = self._check_route()
                require(review["map_version"] == self.map.version and review["route_token"] == route["token"]
                        and review["run_id"] == s["run_id"] and review["attempt"] == s["attempt"]
                        and review["index"] == s["idx"] and review["sequence"] == s["review_seq"]
                        and review["obstacles"] == s.get("exclusions", []), "DETOUR_CHANGED")
                if returning:
                    require(not (s.get("lost") or s["charge_id"] or s["early"]) and s["phase"] == "HELD"
                            and review["kind"] == "EARLY_RETURN", "DETOUR_CHANGED")
                    s["station_review"] = review
                    self.event("RETURN_REVIEWED", proposal=review)
                elif s["charge_id"] or s["early"]:
                    require(review["goal_kind"] != "PATROL", "DETOUR_CHANGED")
                    s["station_review"] = review
                    self._station_path()
                else:
                    require(review["goal_kind"] == "PATROL", "DETOUR_CHANGED")
                    self.check_alignment(review, [*self.obs.xy, self.obs.yaw])
                    s["amendment"] = review
                    self._check_remaining(self._next_path(), route)
                self.event("PATH_APPROVED", index=s["idx"], token=review["token"], kind_of_path=review["kind"])
                s.update(detour=None, return_review=None, review_kind=None, lost=False)
            else:
                require("detour_token" not in args and "return_token" not in args, "DETOUR_CHANGED")
        super()._control(action, args)

    def _next_path(self):
        s = self.state
        change = s.get("amendment")
        if not change or change["index"] != s["idx"] or change["kind"] != "DETOUR":
            return super()._next_path()
        self._check_route()
        return self.map.rejoin(self.obs.xy, change)

    def _backtrack(self):
        path = super()._backtrack()
        require(clear(path, self.state.get("exclusions", [])), "INTERVENTION")
        return path

    def _advance(self):
        s, o = self.state, self.obs
        if s.get("cancel_reason"):
            return super()._advance()
        if s["run_id"] and (o.nav_fault == "LOCALIZATION_LOST" or o.fault == "LOCALIZATION_LOST"):
            if not s.get("lost") or s.get("registration"):
                s.update(lost=True, lost_at=self.clock())
                s.pop("registration", None)
                self._invalidate("RELOCALIZED")
            return self._hold("LOCALIZATION_LOST")
        if not o.block and not s.get("lost"):
            self._prior = [*o.xy, o.yaw]
        if s["run_id"] and o.control == "TELEOP" and not s.get("review_kind"):
            self._invalidate("REJOIN")
        if s["queue_state"] == "HELD":
            self._review()
            return super()._advance()
        if s["queue_state"] == "ARMED" and s["item"] and not o.block:
            # Movement or a transient obstacle before the first goal consumes
            # the approval. A later stationary frame must not start the robot.
            if (s.get("station_review", {}).get("kind") == "EARLY_RETURN"
                    and (not self._reviewable() or any(o.command))):
                return self._hold("OBSTACLE" if o.obstacle else "WAIT_FOR_SAFE_STOP")
            if s.get("closure_wait"):
                if not o.still:
                    return
                if self.clock() < s["detour_after"] and not clear(super()._next_path(), s.get("exclusions", [])):
                    return
                s["closure_wait"] = False
                self._invalidate("REJOIN")
                self._hold("OBSTACLE")
                return self._review()
            if s.get("amendment") and s["amendment"]["index"] != s["idx"]:
                s.pop("amendment")
            if s["phase"] == "NAV" and not self.step_allowed(o.xy, o.xy):
                return self._hold("INTERVENTION")
        super()._advance()
        if s["phase"] in ("NAV", "DOCK"):
            s.pop("station_review", None)
        if s["goal"] and not clear(s["goal"]["path"], s.get("exclusions", [])):
            self._wait_for_route()

    def snapshot(self):
        with self.lock:
            state = super().snapshot()
            kind = self.state.get("review_kind")
            state.update(review_required=bool(kind and kind != "CHARGE_RETRY"),
                         detour=json.loads(encode(self.state.get("detour"))),
                         return_review=json.loads(encode(self.state.get("return_review"))),
                         exclusions=json.loads(encode(self.state.get("exclusions", []))))
            return state


def drawn_aligned(campus, proposal, pose):
    path = proposal["path"]
    if not valid_path(campus, [pose[:2], *path], proposal["original"], proposal["obstacles"]):
        return False
    target = next((p for p in path if math.dist(p, pose[:2]) > .20), None)
    if target is None:
        return False
    heading = math.atan2(target[1]-pose[1], target[0]-pose[0])
    return abs(math.remainder(heading-pose[2], math.pi)) <= .30


class DrawnPatrol(CorridorPatrol):
    """Operator-drawn legs must include a unique visit list and return to the station."""

    drawn_routes = True

    def __init__(self, db_path, campus, mode="SIM", *, plan_detour, **kwargs):
        super().__init__(db_path, campus, mode, plan_detour=plan_detour, alignment=drawn_aligned, **kwargs)

    def _route_segments(self, points, home):
        segments = super()._route_segments(points, home)
        require([segments[-1]["x"], segments[-1]["y"]] == list(self.map.station), "STATION_REQUIRED")
        require(len({s["name"] for s in segments}) == len(segments), "DUPLICATE_WAYPOINT")
        return segments
