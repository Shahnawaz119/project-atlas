"""
PROJECT ATLAS — Python Mission Controller (Level 1)

Strategy
--------
Sense dynamically (scan_environment / get_object_pose), then:
  1. Approach: home -> hover above source -> vertical descend to the
     measured object pose (top-down, object yaw) -> grasp with bounded
     retries (inspect_gripper; on slip / no-hold: open + re-read + retry).
  2. Lift vertically to a transit height computed from the obstacle
     bounding volumes (fly over box obstacles; cylinders are routed
     around, never flown over).
  3. Transit: deterministic waypoint-graph (Dijkstra) in Cartesian space.
     Candidate nodes are sampled around obstacle footprints (expanded by
     clearance) at two heights plus midpoint offsets. Every edge is
     validated before execution with solve_ik (seeded from the parent
     node's joints, trying all branches) + swept check_collision
     (which accounts for the held box, since planning happens after
     the grasp). No motion is ever executed unvalidated, so a failed
     check can never increment the collision/violation counters.
  4. Release: descend to the destination pose, open the gripper, retreat.

Determinism: no randomness, no wall-clock decisions, fixed candidate
order, deterministic Dijkstra tie-breaks. All coordinates are read
from the environment at run time — nothing is hardcoded.
"""

import heapq
import math
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402

HOME_JOINTS = [0.0, 0.0, 0.0, 0.0, math.pi / 2, 0.0]
# Speed: engine limit is [0.05, 1.0] (packages/robot-model/index.js
# timing.maxSpeedScale = 1.0). REC-02's "never exceed 0.80" is FALSE —
# it was an engineer's guess after a 1.2 probe failed; 1.0 is legal.
SPEED = 1.0
MAX_GRASP_ATTEMPTS = 3
MAX_IK_BRANCHES = 4
WORKSPACE_MARGIN = 0.03
# Transit-height geometry (all verified in packages/robot-model/index.js):
D_TOOL = 0.14          # wrist centre -> TCP tip
BOX_HALF_HEIGHT = 0.04  # carried EM-01 half-height (0.08 m tall)
H_FLOOR = 0.22         # lowest transit height with no obstacles to clear


class Fail(Exception):
    """Mission cannot proceed safely."""


def _dist(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def transit_height(obstacles):
    """Lowest safe transit height for the TCP, read from the obstacle
    list at run time (nothing hardcoded):
    - Floor-standing boxes (bottom near the table) are flown OVER:
      TCP >= top + carried-box half-height (0.04) + 0.05 margin.
    - Overhead/suspended boxes (bottom well above the table, e.g. the
      efficiency_corridor duct) are flown UNDER through the corridor:
      TCP <= bottom - dTool (0.14, wrist sits above the TCP) - 0.03.
    - Cylinders are excluded: they are routed around, never flown over.
    If the corridor is too tight for both (h_low > h_high), keep the
    fly-over height and let the waypoint graph route around the
    overhead obstacle in XY instead (every leg is collision-checked).
    """
    floor_top = 0.0
    overhead_bottom = None
    for ob in obstacles:
        if ob.get("type") == "cylinder":
            continue
        size = ob.get("size") or [0.0, 0.0, 0.0]
        bottom = ob["position"][2] - size[2] / 2.0
        top = ob["position"][2] + size[2] / 2.0
        if bottom <= 0.10:
            floor_top = max(floor_top, top)
        else:
            overhead_bottom = (
                bottom if overhead_bottom is None
                else min(overhead_bottom, bottom)
            )
    h_low = floor_top + BOX_HALF_HEIGHT + 0.05
    h = max(H_FLOOR, min(0.60, h_low))
    if overhead_bottom is not None:
        h_high = overhead_bottom - D_TOOL - 0.03
        if h_low <= h_high:
            h = min(h, h_high)
    return h


class Planner:
    def __init__(self, client):
        self.c = client
        self.yaw = 0.0
        self.calls = 0
        self._edge_cache = {}

    # -- low-level wrappers -------------------------------------------------
    def joints(self):
        return self.c.get_joint_positions()["data"]

    def top_down(self, pos, yaw=None):
        return self.c.create_top_down_pose(
            [float(pos[0]), float(pos[1]), float(pos[2])],
            self.yaw if yaw is None else yaw,
        )

    def ik_solutions(self, pose, seed):
        r = self.c.solve_ik(pose, {"seedJoints": [float(v) for v in seed]})
        self.calls += 1
        if not r.get("ok"):
            return []
        return [s["joints"] for s in r["data"].get("allSolutions", [])]

    def leg_free(self, q_from, q_to):
        r = self.c.check_collision(
            {"fromJoints": [float(v) for v in q_from],
             "toJoints": [float(v) for v in q_to]}
        )
        self.calls += 1
        return bool(r.get("ok")) and not r["data"].get("colliding", True)

    # -- validated motion ---------------------------------------------------
    def move_to_pose(self, pos, yaw=None):
        """Solve IK from current joints, validate the leg, execute.
        Returns the joint config reached."""
        q_cur = self.joints()
        pose = self.top_down(pos, yaw)
        sols = self.ik_solutions(pose, q_cur)
        for q in sols[:MAX_IK_BRANCHES]:
            if self.leg_free(q_cur, q):
                r = self.c.move_joints([float(v) for v in q], {"speedScale": SPEED})
                if not r.get("ok"):
                    raise Fail(f"move_joints failed: {r}")
                return q
        raise Fail(f"no collision-free IK branch for pose {pos}")

    def move_joints_validated(self, q_from, q_to):
        if not self.leg_free(q_from, q_to):
            raise Fail("transit leg no longer collision-free")
        r = self.c.move_joints([float(v) for v in q_to], {"speedScale": SPEED})
        if not r.get("ok"):
            raise Fail(f"move_joints failed: {r}")

    # -- transit graph ------------------------------------------------------
    def _obstacle_footprints(self, obstacles):
        """Return list of (cx, cy, footprint_radius, top_z)."""
        out = []
        for ob in obstacles:
            if ob.get("type") == "cylinder":
                cx, cy = ob["position"][0], ob["position"][1]
                fr = float(ob["radius"])
                top = ob["position"][2] + float(ob["height"]) / 2.0
            else:
                size = ob.get("size") or [0.0, 0.0, 0.0]
                cx, cy = ob["position"][0], ob["position"][1]
                fr = math.hypot(size[0] / 2.0, size[1] / 2.0)
                top = ob["position"][2] + size[2] / 2.0
            out.append((cx, cy, fr, top))
        return out

    def _gen_candidates(self, S, G, heights, obstacles, ws, extra=False):
        cands = []
        mx, my = (S[0] + G[0]) / 2.0, (S[1] + G[1]) / 2.0
        if extra:
            heights = [min(h + 0.08, 0.65) for h in heights]
        # midpoint raised point
        cands.append([mx, my, min(max(heights) + 0.04, 0.65)])
        # perpendicular offsets from the S->G segment midpoint
        dx, dy = G[0] - S[0], G[1] - S[1]
        seg = math.hypot(dx, dy) or 1.0
        px, py = -dy / seg, dx / seg
        for off in (0.15, -0.15, 0.25, -0.25):
            for z in heights:
                cands.append([mx + px * off, my + py * off, z])
        # rings around every obstacle footprint
        radii = [(0.13, 8), (0.22, 4)]
        if extra:
            radii = [(0.32, 8)]
        for (cx, cy, fr, _top) in self._obstacle_footprints(obstacles):
            for dr, n_ang in radii:
                R = fr + dr
                for k in range(n_ang):
                    a = 2.0 * math.pi * k / n_ang
                    for z in heights:
                        cands.append([cx + R * math.cos(a), cy + R * math.sin(a), z])
        # filter: workspace bounds, not inside an expanded obstacle volume,
        # not a duplicate of S/G, deduplicated in fixed order
        seen = set()
        out = []
        for p in cands:
            x, y, z = p
            if not (ws["xMin"] + WORKSPACE_MARGIN <= x <= ws["xMax"] - WORKSPACE_MARGIN):
                continue
            if not (ws["yMin"] + WORKSPACE_MARGIN <= y <= ws["yMax"] - WORKSPACE_MARGIN):
                continue
            if not (ws["zMin"] + 0.02 <= z <= ws["zMax"] - 0.02):
                continue
            if _dist(p, S) < 0.03 or _dist(p, G) < 0.03:
                continue
            bad = False
            for (cx, cy, fr, top) in self._obstacle_footprints(obstacles):
                if math.hypot(x - cx, y - cy) < fr + 0.05 and z < top + 0.05:
                    bad = True
                    break
            if bad:
                continue
            key = (round(x, 3), round(y, 3), round(z, 3))
            if key in seen:
                continue
            seen.add(key)
            out.append([x, y, z])
        return out

    def _neighbors(self, u, nodes):
        order = sorted(
            ((_dist(nodes[u], nodes[v]), v) for v in range(len(nodes)) if v != u)
        )
        out = []
        for d, v in order:
            if len(out) < 6 or d <= 0.35 or v == 1:
                out.append(v)
            if len(out) >= 12:
                break
        if 1 not in out and u != 1:
            out.append(1)
        return out

    def _edge(self, u, v, q_u, nodes):
        """Validate leg u->v from joints q_u. Returns joints at v or None."""
        key = (u, v, tuple(round(x, 6) for x in q_u))
        if key in self._edge_cache:
            return self._edge_cache[key]
        pose = self.top_down(nodes[v])
        sols = self.ik_solutions(pose, q_u)
        res = None
        for q_v in sols[:MAX_IK_BRANCHES]:
            if self.leg_free(q_u, q_v):
                res = q_v
                break
        self._edge_cache[key] = res
        return res

    def plan_path(self, S, G, heights, obstacles, ws):
        """Dijkstra over Cartesian waypoint nodes from S to G. The robot is
        currently at S (joints read live). Returns a list of joint configs
        from S to G (inclusive of G, exclusive of S), or None."""
        for extra in (False, True):
            cands = self._gen_candidates(S, G, heights, obstacles, ws, extra=extra)
            nodes = [list(S), list(G)] + cands
            dist = {0: 0.0}
            prev = {}
            joints_at = {0: self.joints()}
            heap = [(0.0, 0, 0)]
            counter = 1
            settled = set()
            while heap:
                cost, _, u = heapq.heappop(heap)
                if u in settled:
                    continue
                settled.add(u)
                if u == 1:
                    break
                for v in self._neighbors(u, nodes):
                    if v in settled:
                        continue
                    q_v = self._edge(u, v, joints_at[u], nodes)
                    if q_v is None:
                        continue
                    nc = cost + _dist(nodes[u], nodes[v]) + 0.02
                    if v not in dist or nc < dist[v] - 1e-12:
                        dist[v] = nc
                        prev[v] = u
                        joints_at[v] = q_v
                        heapq.heappush(heap, (nc, counter, v))
                        counter += 1
            if 1 in prev:
                path = []
                n = 1
                while n != 0:
                    path.append(joints_at[n])
                    n = prev[n]
                path.reverse()
                print(f"[controller] path: {len(path)} legs, "
                      f"{len(nodes)} nodes (extra={extra})")
                return path
            print(f"[controller] no path with extra={extra}; "
                  f"expanding candidates")
        return None

    def plan_transit(self, S, G, H, obstacles, ws):
        return self.plan_path(S, G, [H, min(H + 0.08, 0.65)], obstacles, ws)

    def execute_path(self, path):
        for q in path:
            r = self.c.move_joints([float(v) for v in q], {"speedScale": SPEED})
            if not r.get("ok"):
                raise Fail(f"path move failed: {r}")


def run_mission(client: AtlasClient) -> None:
    t0 = time.monotonic()
    p = Planner(client)

    env = client.scan_environment()["data"]
    dest = env["destination"]
    target_id = dest["targetObjectId"]
    obstacles = env.get("obstacles", []) or []
    ws = env["workspace"]
    print(f"[controller] scenario={env['scenarioId']} obstacles={len(obstacles)}")

    obj = client.get_object_pose(target_id)["data"]
    p.yaw = float(obj["yaw"])
    src = [float(v) for v in obj["position"]]
    dst = [float(v) for v in dest["position"]]
    H = transit_height(obstacles)
    print(f"[controller] src={src} dst={dst} yaw={p.yaw:.3f} transit_h={H:.2f}")

    # 1. Approach + grasp (with bounded retries on slip / no-hold).
    #    Direct leg first; if an unseen layout blocks it, route around
    #    with the same waypoint graph used for transit.
    hover_src = [src[0], src[1], H]
    try:
        p.move_to_pose(hover_src)
    except Fail as exc:
        print(f"[controller] direct approach blocked ({exc}); routing around")
        tcp = p.c.get_end_effector_pose()["data"]["position"]
        path = p.plan_path(
            [float(v) for v in tcp], hover_src,
            [H, min(H + 0.08, 0.65)], obstacles, ws
        )
        if path is None:
            raise Fail("no collision-free approach path found")
        p.execute_path(path)
    p.move_to_pose([src[0], src[1], src[2]])
    grasped = False
    for attempt in range(1, MAX_GRASP_ATTEMPTS + 1):
        r = client.close_gripper()
        insp = client.inspect_gripper()["data"]
        if r.get("ok") and insp.get("holdingObjectId") == target_id:
            grasped = True
            print(f"[controller] grasp ok on attempt {attempt} "
                  f"(quality={insp.get('graspQuality')})")
            break
        print(f"[controller] grasp attempt {attempt} failed: "
              f"{r.get('code')} holding={insp.get('holdingObjectId')}")
        client.open_gripper()
        obj = client.get_object_pose(target_id)["data"]
        new_src = [float(v) for v in obj["position"]]
        if (abs(new_src[0] - src[0]) > 0.001
                or abs(new_src[1] - src[1]) > 0.001
                or abs(new_src[2] - src[2]) > 0.001):
            src = new_src
            p.yaw = float(obj["yaw"])
            p.move_to_pose([src[0], src[1], src[2]])
    if not grasped:
        raise Fail("grasp failed after retries")

    # 2. Lift to transit height
    S = [src[0], src[1], H]
    p.move_to_pose(S)

    # 3. Transit (graph search; collision checks now include the held box)
    G = [dst[0], dst[1], H]
    path = p.plan_transit(S, G, H, obstacles, ws)
    if path is None:
        raise Fail("no collision-free transit path found")
    p.execute_path(path)

    # 4. Descend, release, retreat
    p.move_to_pose([dst[0], dst[1], dst[2]])
    r = client.open_gripper()
    if not r.get("ok"):
        raise Fail(f"open_gripper failed: {r}")
    insp = client.inspect_gripper()["data"]
    print(f"[controller] released, holding={insp.get('holdingObjectId')}")
    p.move_to_pose(G)

    st = client.get_mission_status()["data"]
    print(f"[controller] success={st['success']} reason={st['reason']}")
    print(f"[controller] criteria={st['criteria']} "
          f"placement={st.get('placementError')} "
          f"tool_calls={p.calls} wall={time.monotonic() - t0:.2f}s")
    if not st["success"]:
        raise Fail(f"mission incomplete: {st['reason']}")


if __name__ == "__main__":
    atlas = AtlasClient()
    try:
        run_mission(atlas)
    except Fail as exc:
        print(f"[controller] FAILED: {exc}")
        sys.exit(1)
