import heapq
import math
from config import ROUNDABOUT_OFFSETS


def road_weight(road_name, inputs, congestion, crashed_roads, ignore_crash_road=None):
    w = inputs[road_name]["length"]
    lane_factor = 1.0 if inputs[road_name]["num_lanes"] == 2 else 1.25
    w *= lane_factor
    w += congestion.get(road_name, 0) * (320.0 if inputs[road_name]["num_lanes"] == 2 else 460.0)
    if road_name in crashed_roads and road_name != ignore_crash_road:
        w += 6000.0
    return w


def find_best_path_from_inter(
    intersections, inputs, outputs, start_inter, target_roads,
    congestion, crashed_roads, ignore_crash_road=None, road_bias=None,
    allowed_first_roads=None
):
    road_bias = road_bias or {}
    pq = []
    best = {}

    first_candidates = allowed_first_roads if allowed_first_roads else intersections[start_inter]["inputs"]
    for n in first_candidates:
        cost = road_weight(n, inputs, congestion, crashed_roads, ignore_crash_road)
        best[n] = cost
        heapq.heappush(pq, (cost, n, [n]))

    best_goal = None
    best_goal_cost = float("inf")

    while pq:
        cost, curr, path = heapq.heappop(pq)
        if cost > best.get(curr, float("inf")):
            continue
        if curr in target_roads:
            total = cost + road_bias.get(curr, 0.0)
            if total < best_goal_cost:
                best_goal_cost = total
                best_goal = path
            continue
        nxt_inter = outputs[inputs[curr]["target"]]["next_intersection"]
        if nxt_inter != "exit":
            for nxt_n in intersections[nxt_inter]["inputs"]:
                new_cost = cost + road_weight(nxt_n, inputs, congestion, crashed_roads, ignore_crash_road)
                if new_cost < best.get(nxt_n, float("inf")):
                    best[nxt_n] = new_cost
                    heapq.heappush(pq, (new_cost, nxt_n, path + [nxt_n]))

    return best_goal_cost, best_goal


def pick_emptiest_lane(cars, road_name, inputs):
    num_lanes = inputs[road_name]["num_lanes"]
    if num_lanes <= 1:
        return 0
    counts = [0] * num_lanes
    for c in cars:
        if not c.being_towed and not c.exited and c.current_input == road_name and c.state == "road":
            lane_idx = min(c.lane, num_lanes - 1)
            counts[lane_idx] += 5 if c.crashed else 1
    return 0 if counts[0] <= counts[1] else 1


def build_turn_path(inter, p0, d0, p2, d2, lane):
    if inter["type"] == "roundabout":
        cx, cy = inter["x"], inter["y"]
        r_mid = inter["radius"] + ROUNDABOUT_OFFSETS[min(lane, len(ROUNDABOUT_OFFSETS) - 1)]
        d_start = math.hypot(p0[0] - cx, p0[1] - cy)
        d_end = math.hypot(p2[0] - cx, p2[1] - cy)

        a_start = math.atan2(p0[1] - cy, p0[0] - cx)
        a_end = math.atan2(p2[1] - cy, p2[0] - cx)

        delta = a_end - a_start
        while delta > 0:
            delta -= 2 * math.pi
        if abs(delta) < 0.2:
            delta -= 2 * math.pi

        steps = max(14, int(abs(delta) * 16))
        pts = [p0]
        for i in range(1, steps):
            u = i / steps
            ang = a_start + delta * u
            if u < 0.22:
                r = d_start + (r_mid - d_start) * (u / 0.22)
            elif u > 0.78:
                r = r_mid + (d_end - r_mid) * ((u - 0.78) / 0.22)
            else:
                r = r_mid
            pts.append((cx + math.cos(ang) * r, cy + math.sin(ang) * r))
        pts.append(p2)
        return pts

    cross = d0[0] * d2[1] - d0[1] * d2[0]
    if abs(cross) < 0.25:
        return [p0, p2]

    t = ((p2[0] - p0[0]) * d2[1] - (p2[1] - p0[1]) * d2[0]) / cross
    p1 = (p0[0] + t * d0[0], p0[1] + t * d0[1])
    if math.hypot(p1[0] - inter["x"], p1[1] - inter["y"]) > 160:
        p1 = (inter["x"], inter["y"])

    pts = []
    steps = 12
    for i in range(steps + 1):
        u = i / steps
        x = (1 - u) ** 2 * p0[0] + 2 * (1 - u) * u * p1[0] + u ** 2 * p2[0]
        y = (1 - u) ** 2 * p0[1] + 2 * (1 - u) * u * p1[1] + u ** 2 * p2[1]
        pts.append((x, y))
    return pts