import math
import random
from config import (
    CAR_COLORS,
    MAX_ACTIVE_ACCIDENTS,
    COLLISION_ACCIDENT_TIME,
    FALLBACK_DEPOT,
    QUEUE_STOP_GAP,
    HARD_STOP_GAP,
    FOLLOW_LOOKAHEAD,
    BRAKE_DECEL,
    ACCEL_RATE,
    project_on_road,
    cars_physically_collide,
)
from routing_algo import (
    road_weight,
    find_best_path_from_inter,
    pick_emptiest_lane,
    build_turn_path,
)


class Car:
    def __init__(
        self, intersections, inputs, outputs, exit_roads, spawn_road, lane,
        start_proj=None, custom_dest=None
    ):
        self.intersections = intersections
        self.inputs = inputs
        self.outputs = outputs
        self.exit_roads = exit_roads
        self.is_custom = custom_dest is not None

        if self.is_custom:
            self.target_roads = custom_dest["target_roads"]
            self.dest_type = custom_dest["type"]
            self.dest_inter = custom_dest.get("inter")
            self.dest_road = custom_dest.get("road")
            self.dest_proj = custom_dest.get("proj")
            self.dest_point = custom_dest["point"]
            self.exit_bias = {r: 0.0 for r in self.target_roads}
            self.is_speeder = False
            self.max_speed = 185.0
            self.body_type = "coupe"
            self.color = (0, 210, 245)
        else:
            self.target_roads = exit_roads
            self.dest_type = "exit"
            self.dest_inter = None
            self.dest_road = None
            self.dest_proj = None
            self.dest_point = None
            self.exit_bias = {r: random.uniform(0.0, 900.0) for r in exit_roads}
            self.is_speeder = random.random() < 0.28
            self.max_speed = random.uniform(205, 255) if self.is_speeder else random.uniform(135, 178)
            self.body_type = "coupe" if self.is_speeder else random.choice(["sedan", "suv", "coupe"])
            self.color = random.choice(CAR_COLORS)

        self.current_input = spawn_road
        self.lane = min(lane, self.inputs[spawn_road]["num_lanes"] - 1)
        r_data = self.inputs[spawn_road]
        start, end = r_data["lanes"][self.lane]
        ux, uy = r_data["dir"]

        if start_proj is not None:
            self.x = start[0] + ux * start_proj
            self.y = start[1] + uy * start_proj
        else:
            self.x, self.y = start
            start_proj = 0.0

        if (
            self.is_custom
            and self.dest_type == "road"
            and self.dest_road == spawn_road
            and self.dest_proj is not None
            and self.dest_proj > start_proj + 10.0
        ):
            target_pt = (start[0] + ux * self.dest_proj, start[1] + uy * self.dest_proj)
            self.path = [target_pt]
            self.planned_route = []
        else:
            self.path = [end]
            _, self.planned_route = self.plan_route({}, set())

        self.angle = -math.degrees(math.atan2(uy, ux))
        self.curr_speed = self.max_speed * 0.72
        self.is_braking = False
        self.state = "road"
        self.turning_inter = None
        self.turn_type = "straight"
        self.pending_end = None
        self.wait_time = 0.0
        self.collision_timer = 0.0
        self.congestion_persist_timer = 0.0
        self.reroute_cooldown = 0.0
        self.crashed = False
        self.being_towed = False
        self.exited = False
        self.hazard_timer = 0.0

    def arrive_at_destination(self):
        self.exited = True

    def mark_as_accident(self, stats):
        if self.crashed or self.being_towed or self.exited:
            return
        self.crashed = True
        self.curr_speed = 0.0
        self.hazard_timer = 0.0
        self.collision_timer = 0.0
        stats["accidents"] += 1

    def plan_route(self, congestion, crashed_roads):
        curr_n = self.inputs[self.current_input]
        next_inter = self.outputs[curr_n["target"]]["next_intersection"]
        if next_inter == "exit" or next_inter not in self.intersections:
            return float("inf"), []
        if self.dest_type == "intersection" and next_inter == self.dest_inter:
            return 0.0, []
        curr_dx, curr_dy = curr_n["dir"]
        inter = self.intersections[next_inter]
        allowed_first = [
            n for n in inter["inputs"]
            if (curr_dx * self.inputs[n]["dir"][0] + curr_dy * self.inputs[n]["dir"][1]) > -0.7
        ] or inter["inputs"]
        return find_best_path_from_inter(
            self.intersections, self.inputs, self.outputs,
            next_inter, self.target_roads,
            congestion, crashed_roads,
            road_bias=self.exit_bias,
            allowed_first_roads=allowed_first
        )

    def evaluate_route_cost(self, route, congestion, crashed_roads):
        if not route:
            return float("inf")
        total = sum(road_weight(r, self.inputs, congestion, crashed_roads) for r in route)
        total += self.exit_bias.get(route[-1], 0.0)
        return total

    def try_lane_change(self, cars):
        r_data = self.inputs[self.current_input]
        if r_data["num_lanes"] < 2:
            return False
        alt_lane = 1 - self.lane
        ux, uy = r_data["dir"]
        start, _ = r_data["lanes"][self.lane]
        my_proj = (self.x - start[0]) * ux + (self.y - start[1]) * uy

        if r_data["length"] - my_proj < 55.0:
            return False

        curr_ahead = 0
        alt_ahead = 0
        alt_start, _ = r_data["lanes"][alt_lane]

        for other in cars:
            if other is self or other.being_towed or other.exited:
                continue
            if other.current_input == self.current_input and other.state == "road":
                o_start, _ = r_data["lanes"][other.lane]
                o_proj = (other.x - o_start[0]) * ux + (other.y - o_start[1]) * uy
                if other.lane == alt_lane:
                    if abs(o_proj - my_proj) < 68.0:
                        return False
                    if o_proj > my_proj:
                        if other.crashed:
                            return False
                        alt_ahead += 1
                elif other.lane == self.lane and o_proj > my_proj:
                    curr_ahead += 1

        if alt_ahead < curr_ahead:
            self.lane = alt_lane
            self.x = alt_start[0] + ux * my_proj
            self.y = alt_start[1] + uy * my_proj
            if (
                self.is_custom
                and self.dest_type == "road"
                and self.dest_road == self.current_input
                and self.dest_proj is not None
                and self.dest_proj > my_proj
            ):
                self.path = [(alt_start[0] + ux * self.dest_proj, alt_start[1] + uy * self.dest_proj)]
            else:
                self.path = [r_data["lanes"][self.lane][1]]
            self.wait_time = 0.0
            return True
        return False

    def enter_intersection(self, cars, congestion, crashed_roads, stats):
        curr_n = self.inputs[self.current_input]
        curr_o = self.outputs[curr_n["target"]]
        next_inter_name = curr_o["next_intersection"]

        if next_inter_name == "exit":
            if self.is_custom:
                self.arrive_at_destination()
            else:
                self.exited = True
            return

        if self.is_custom and self.dest_type == "intersection" and next_inter_name == self.dest_inter:
            self.arrive_at_destination()
            return

        inter = self.intersections[next_inter_name]
        curr_dx, curr_dy = curr_n["dir"]

        choices = [
            n for n in inter["inputs"]
            if (curr_dx * self.inputs[n]["dir"][0] + curr_dy * self.inputs[n]["dir"][1]) > -0.7
        ] or inter["inputs"]

        non_blocked = [
            n for n in choices
            if not (
                self.inputs[n]["num_lanes"] == 1
                and any(c.crashed and not c.being_towed and not c.exited and c.current_input == n for c in cars)
            )
        ]
        if non_blocked:
            choices = non_blocked

        old_next = self.planned_route[0] if self.planned_route else None
        old_cost = self.evaluate_route_cost(self.planned_route, congestion, crashed_roads) if self.planned_route else float("inf")

        best_cost, best_route = find_best_path_from_inter(
            self.intersections, self.inputs, self.outputs,
            next_inter_name, self.target_roads,
            congestion, crashed_roads,
            road_bias=self.exit_bias,
            allowed_first_roads=choices
        )

        if best_route:
            if old_next and old_next in choices:
                if best_route[0] != old_next and best_cost + 140.0 < old_cost:
                    self.planned_route = best_route
                    self.reroute_cooldown = 4.0
                    stats["reroutes"] += 1
            else:
                self.planned_route = best_route

        if self.planned_route:
            next_input_name = self.planned_route.pop(0)
        else:
            next_input_name = random.choice(choices)

        next_n = self.inputs[next_input_name]
        next_num_lanes = next_n["num_lanes"]

        if next_num_lanes == 1:
            next_lane = 0
        elif curr_n["num_lanes"] == 1:
            next_lane = pick_emptiest_lane(cars, next_input_name, self.inputs)
        else:
            crashed_in_same = any(
                c.crashed and not c.being_towed and c.current_input == next_input_name and c.lane == self.lane
                for c in cars
            )
            next_lane = (1 - self.lane) if crashed_in_same else self.lane

        cross = curr_dx * next_n["dir"][1] - curr_dy * next_n["dir"][0]
        if cross < -0.35:
            self.turn_type = "left"
        elif cross > 0.35:
            self.turn_type = "right"
        else:
            self.turn_type = "straight"

        p0 = curr_n["lanes"][self.lane][1]
        p2, end2 = next_n["lanes"][next_lane]
        if (
            self.is_custom
            and self.dest_type == "road"
            and next_input_name == self.dest_road
            and self.dest_proj is not None
        ):
            nux, nuy = next_n["dir"]
            end2 = (p2[0] + nux * self.dest_proj, p2[1] + nuy * self.dest_proj)

        turn_pts = build_turn_path(inter, p0, curr_n["dir"], p2, next_n["dir"], next_lane)

        self.current_input = next_input_name
        self.lane = next_lane
        self.state = "turning"
        self.turning_inter = next_inter_name
        self.path = turn_pts[1:]
        self.pending_end = end2
        self.congestion_persist_timer = 0.0

    def compute_target_speed(self, cars, traffic_lights, tow_truck):
        limit = self.max_speed
        hard_stop = False

        rad = math.radians(-self.angle)
        hx, hy = math.cos(rad), math.sin(rad)

        is_stopping_at_midroad_dest = (
            self.is_custom
            and self.dest_type == "road"
            and self.current_input == self.dest_road
        )

        if self.state == "road" and self.path and not is_stopping_at_midroad_dest:
            curr_n = self.inputs[self.current_input]
            curr_o = self.outputs[curr_n["target"]]
            next_inter_name = curr_o["next_intersection"]
            dist_to_stop = math.hypot(self.path[0][0] - self.x, self.path[0][1] - self.y)

            if next_inter_name in traffic_lights:
                light_state = traffic_lights[next_inter_name].get_state(curr_o["axis"])
                stop_line_offset = 18.0
                dist_rem = dist_to_stop - stop_line_offset

                must_stop_light = (
                    (light_state == "RED" and dist_to_stop > 12.0) or
                    (light_state == "YELLOW" and dist_to_stop > 42.0)
                )
                if must_stop_light and dist_to_stop < 190.0:
                    if dist_rem <= 4.0:
                        return 0.0, True
                    v_stop = math.sqrt(max(0.0, 2.0 * (BRAKE_DECEL * 0.72) * dist_rem))
                    limit = min(limit, v_stop)

            elif next_inter_name != "exit" and self.intersections[next_inter_name]["type"] == "roundabout":
                if 6.0 < dist_to_stop < 90.0:
                    entry_x, entry_y = self.path[0]
                    entry_blocked = any(
                        other is not self and not other.being_towed and not other.exited
                        and other.turning_inter == next_inter_name
                        and math.hypot(other.x - entry_x, other.y - entry_y) < 105.0
                        for other in cars
                    )
                    if entry_blocked:
                        dist_rem = dist_to_stop - 18.0
                        if dist_rem <= 4.0:
                            return 0.0, True
                        v_stop = math.sqrt(max(0.0, 2.0 * (BRAKE_DECEL * 0.72) * dist_rem))
                        limit = min(limit, v_stop)

            if tow_truck.state != "idle" and next_inter_name != "exit" and 12.0 < dist_to_stop < 65.0:
                inter = self.intersections[next_inter_name]
                if math.hypot(tow_truck.x - inter["x"], tow_truck.y - inter["y"]) < 135.0:
                    if math.hypot(tow_truck.x - self.x, tow_truck.y - self.y) < 145.0:
                        if dist_to_stop < 28.0:
                            return 0.0, True
                        limit = min(limit, 25.0)

        if tow_truck.state != "idle":
            vx, vy = tow_truck.x - self.x, tow_truck.y - self.y
            dist = math.hypot(vx, vy)
            if dist < FOLLOW_LOOKAHEAD:
                forward = vx * hx + vy * hy
                side = abs(vx * (-hy) + vy * hx)
                if forward > 0:
                    trad = math.radians(-tow_truck.angle)
                    same_dir = (hx * math.cos(trad) + hy * math.sin(trad)) > 0.35
                    if same_dir and side < 20.0:
                        if forward <= HARD_STOP_GAP + 8.0:
                            return 0.0, True
                        if forward <= QUEUE_STOP_GAP + 10.0:
                            limit = 0.0
                        else:
                            gap_rem = forward - (QUEUE_STOP_GAP + 10.0)
                            v_follow = math.sqrt(max(0.0, tow_truck.curr_speed ** 2 + 2.0 * 520.0 * gap_rem))
                            limit = min(limit, v_follow)
                    elif not same_dir and forward < 82.0 and side < 14.0:
                        return 0.0, True

        in_roundabout = (
            self.state == "turning"
            and self.turning_inter in self.intersections
            and self.intersections[self.turning_inter]["type"] == "roundabout"
        )

        for other in cars:
            if other is self or other.being_towed or other.exited:
                continue

            vx, vy = other.x - self.x, other.y - self.y
            dist = math.hypot(vx, vy)
            if dist > FOLLOW_LOOKAHEAD:
                continue

            forward = vx * hx + vy * hy
            if forward <= 0.0:
                continue
            side = abs(vx * (-hy) + vy * hx)

            orad = math.radians(-other.angle)
            ox, oy = math.cos(orad), math.sin(orad)
            dot = hx * ox + hy * oy

            same_target_lane = (
                self.state == "turning"
                and other.current_input == self.current_input
                and other.lane == self.lane
            )
            same_rb_flow = (
                in_roundabout
                and other.state == "turning"
                and other.turning_inter == self.turning_inter
                and dot > -0.25
            )

            if in_roundabout and other.state == "road" and not other.crashed and not same_target_lane:
                continue

            if dot > 0.45 or other.crashed or same_target_lane or same_rb_flow:
                if self.state == "turning" and not other.crashed and not same_target_lane and not same_rb_flow:
                    if other.state == "road" and other.current_input != self.current_input:
                        continue
                    if other.state == "turning" and other.lane != self.lane and dist > 48.0:
                        continue

                side_lim = 24.0 if same_rb_flow else (20.0 if same_target_lane else (14.5 if self.state == "turning" else 17.0))
                if side < side_lim:
                    stop_gap = 64.0 if self.state == "turning" else QUEUE_STOP_GAP
                    hard_gap = 48.0 if self.state == "turning" else HARD_STOP_GAP

                    if forward <= hard_gap:
                        return 0.0, True
                    if forward <= stop_gap:
                        limit = 0.0
                    else:
                        gap_rem = forward - stop_gap
                        v_follow = math.sqrt(max(0.0, other.curr_speed ** 2 + 2.0 * 460.0 * gap_rem))
                        limit = min(limit, v_follow)

            elif (self.state == "turning" or other.state == "turning") and dist < 86.0 and not in_roundabout:
                if side < 25.0 and forward < 72.0:
                    if self.state == "road" and other.state == "turning":
                        if forward < 58.0:
                            return 0.0, True
                        limit = min(limit, 0.0)
                    elif self.state == "turning":
                        other_fwd = (-vx) * ox + (-vy) * oy
                        other_side = abs((-vx) * (-oy) + (-vy) * ox)
                        mutual = (other_fwd > 0.0 and other_fwd < 72.0 and other_side < 25.0)

                        if not mutual:
                            if forward < 56.0:
                                return 0.0, True
                            limit = 0.0
                        else:
                            i_yield = False
                            if self.turn_type == "left" and other.turn_type != "left":
                                i_yield = True
                            elif other.turn_type == "left" and self.turn_type != "left":
                                i_yield = False
                            elif len(self.path) != len(other.path):
                                i_yield = len(self.path) > len(other.path)
                            else:
                                i_yield = id(self) > id(other)

                            if i_yield:
                                if forward < 56.0:
                                    return 0.0, True
                                limit = 0.0

        return limit, hard_stop

    def update(self, dt, cars, traffic_lights, congestion, crashed_roads, tow_truck, stats):
        if self.exited or self.being_towed:
            self.is_braking = False
            return
        if self.crashed:
            self.hazard_timer += dt
            self.curr_speed = 0.0
            self.is_braking = True
            return

        self.reroute_cooldown = max(0.0, self.reroute_cooldown - dt)

        if self.state == "road":
            upcoming_congested = any(
                congestion.get(r, 0) >= (4 if self.inputs[r]["num_lanes"] == 2 else 3)
                or r in crashed_roads
                for r in self.planned_route[:2]
            )
            curr_thresh = 4 if self.inputs[self.current_input]["num_lanes"] == 2 else 3
            stuck_in_traffic = (self.wait_time > 1.5 and congestion.get(self.current_input, 0) >= curr_thresh)

            if upcoming_congested or stuck_in_traffic:
                self.congestion_persist_timer += dt
            else:
                self.congestion_persist_timer = max(0.0, self.congestion_persist_timer - dt * 0.5)

            if self.wait_time > 1.8:
                self.try_lane_change(cars)

            if self.congestion_persist_timer >= 1.8 and self.reroute_cooldown <= 0.0 and self.planned_route:
                old_next = self.planned_route[0]
                old_cost = self.evaluate_route_cost(self.planned_route, congestion, crashed_roads)
                new_cost, new_route = self.plan_route(congestion, crashed_roads)
                if new_route and new_route[0] != old_next and new_cost + 140.0 < old_cost:
                    self.planned_route = new_route
                    self.reroute_cooldown = 4.5
                    self.congestion_persist_timer = 0.0
                    stats["reroutes"] += 1
                else:
                    self.congestion_persist_timer = 0.8

        target_speed, hard_stop = self.compute_target_speed(cars, traffic_lights, tow_truck)

        if hard_stop:
            self.curr_speed = 0.0
            self.wait_time += dt
            self.is_braking = True
        elif target_speed < self.curr_speed:
            self.curr_speed = max(target_speed, self.curr_speed - BRAKE_DECEL * dt)
            self.is_braking = True
            if self.curr_speed < 12.0:
                self.wait_time += dt
            else:
                self.wait_time = 0.0
        else:
            self.curr_speed = min(target_speed, self.curr_speed + ACCEL_RATE * dt)
            self.is_braking = self.curr_speed < 10.0
            self.wait_time = 0.0

        colliding_partners = [
            other for other in cars
            if other is not self and not other.crashed and not other.being_towed and not other.exited
            and cars_physically_collide(self, other)
        ]

        if colliding_partners and self.curr_speed < 25.0:
            self.curr_speed = 0.0
            self.is_braking = True
            self.collision_timer += dt
            if self.collision_timer >= COLLISION_ACCIDENT_TIME:
                self.mark_as_accident(stats)
                for partner in colliding_partners:
                    partner.mark_as_accident= 0,0
                return
        else:
            self.collision_timer = 0.0

        remaining = self.curr_speed * dt
        while remaining > 0:
            if not self.path:
                if self.state == "road":
                    if self.is_custom and self.dest_type == "road" and self.current_input == self.dest_road:
                        self.arrive_at_destination()
                        return
                    self.enter_intersection(cars, congestion, crashed_roads, stats)
                    if self.exited:
                        return
                else:
                    self.state = "road"
                    self.turning_inter = None
                    self.turn_type = "straight"
                    self.path = [self.pending_end]
                if not self.path:
                    return

            tx, ty = self.path[0]
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist <= remaining:
                self.x, self.y = tx, ty
                remaining -= dist
                self.path.pop(0)
            else:
                self.x += (dx / dist) * remaining
                self.y += (dy / dist) * remaining
                self.angle = -math.degrees(math.atan2(dy, dx))
                remaining = 0


class TowTruck:
    def __init__(self, intersections, inputs, outputs, tow_spawn):
        self.intersections = intersections
        self.inputs = inputs
        self.outputs = outputs
        self.max_speed = 260.0
        self.curr_speed = 0.0
        self.state = "idle"
        self.target_car = None
        self.bypass_lane = 0
        self.path = []
        self.load_timer = 0.0
        self.siren_timer = 0.0
        self.wait_time = 0.0

        if tow_spawn and (tow_spawn["left_road"] in inputs or tow_spawn["right_road"] in inputs):
            self.use_station = True
            self.home_x = tow_spawn["x"]
            self.home_y = tow_spawn["y"]
            self.left_road = tow_spawn["left_road"] if tow_spawn["left_road"] in inputs else None
            self.right_road = tow_spawn["right_road"] if tow_spawn["right_road"] in inputs else None
            self.home_roads = [r for r in (self.left_road, self.right_road) if r]

            ref_r = self.left_road or self.right_road
            merge_pt, _ = project_on_road(self.home_x, self.home_y, inputs[ref_r], 1)
            self.idle_angle = -math.degrees(math.atan2(merge_pt[1] - self.home_y, merge_pt[0] - self.home_x))
        else:
            self.use_station = False
            depot = intersections[FALLBACK_DEPOT]
            self.home_x, self.home_y = depot["x"], depot["y"]
            self.left_road = None
            self.right_road = None
            self.home_roads = []
            self.idle_angle = -90.0

        self.x = self.home_x
        self.y = self.home_y
        self.angle = self.idle_angle

    def _find_opposite_road(self, r_name):
        r_data = self.inputs[r_name]
        ux, uy = r_data["dir"]

        if r_data["is_spawn"]:
            inter_name = self.outputs[r_data["target"]]["next_intersection"]
            if inter_name not in self.intersections:
                return None
            candidates = [
                cand for cand in self.intersections[inter_name]["inputs"]
                if self.outputs[self.inputs[cand]["target"]]["next_intersection"] == "exit"
                and (ux * self.inputs[cand]["dir"][0] + uy * self.inputs[cand]["dir"][1]) < -0.7
            ]
        elif self.outputs[r_data["target"]]["next_intersection"] == "exit":
            inter_name = r_data["intersection"]
            candidates = [
                cand for cand, c_data in self.inputs.items()
                if self.outputs[c_data["target"]]["next_intersection"] == inter_name
                and (ux * c_data["dir"][0] + uy * c_data["dir"][1]) < -0.7
            ]
        else:
            return None

        if not candidates:
            return None
        return min(
            candidates,
            key=lambda c: math.hypot(self.inputs[c]["x"] - r_data["x"], self.inputs[c]["y"] - r_data["y"])
        )

    def _build_road_waypoints(
        self, road_seq, cars,
        first_lane_override=None, start_pt_override=None,
        last_lane_override=None, end_pts_override=None
    ):
        pts = []
        chosen_lanes = []
        for idx, r_name in enumerate(road_seq):
            num_l = self.inputs[r_name]["num_lanes"]
            if idx == 0 and first_lane_override is not None:
                lane = min(first_lane_override, num_l - 1)
            elif idx == len(road_seq) - 1 and last_lane_override is not None:
                lane = min(last_lane_override, num_l - 1)
            else:
                lane = pick_emptiest_lane(cars, r_name, self.inputs)
            chosen_lanes.append(lane)

        for idx, r_name in enumerate(road_seq):
            r_data = self.inputs[r_name]
            lane = chosen_lanes[idx]
            start, end = r_data["lanes"][lane]
            is_first = idx == 0
            is_last = idx == len(road_seq) - 1

            if is_first:
                if start_pt_override is not None:
                    pts.append(start_pt_override)
                else:
                    pts.append((start[0], start[1], r_name))

            if not is_last:
                pts.append((end[0], end[1], r_name))
                nxt_r = road_seq[idx + 1]
                nxt_lane = chosen_lanes[idx + 1]
                inter_name = self.outputs[r_data["target"]]["next_intersection"]
                inter = self.intersections[inter_name]
                p2 = self.inputs[nxt_r]["lanes"][nxt_lane][0]
                turn_pts = build_turn_path(inter, end, r_data["dir"], p2, self.inputs[nxt_r]["dir"], lane)
                for tx, ty in turn_pts[1:]:
                    pts.append((tx, ty, None))
            else:
                if end_pts_override is not None:
                    pts.extend(end_pts_override)
                else:
                    pts.append((end[0], end[1], r_name))
        return pts

    def _build_approach_targets(self, car, entry_proj=14.0):
        r_data = self.inputs[car.current_input]
        ux, uy = r_data["dir"]
        rx, ry = r_data["right"]
        c_start, _ = r_data["lanes"][car.lane]
        car_proj = (car.x - c_start[0]) * ux + (car.y - c_start[1]) * uy
        stop_proj = min(r_data["length"] - 20.0, max(entry_proj + 8.0, car_proj + 10.0))

        if r_data["num_lanes"] >= 2:
            self.bypass_lane = 1 - car.lane
            b_start, _ = r_data["lanes"][self.bypass_lane]
            targets = []
            if stop_proj > entry_proj + 18.0:
                targets.append((b_start[0] + ux * entry_proj, b_start[1] + uy * entry_proj, car.current_input))
            targets.append((b_start[0] + ux * stop_proj, b_start[1] + uy * stop_proj, car.current_input))
            return targets

        self.bypass_lane = 0
        offset_dist = 22.0
        targets = []
        if stop_proj > entry_proj + 18.0:
            targets.append((
                c_start[0] + ux * entry_proj - rx * offset_dist,
                c_start[1] + uy * entry_proj - ry * offset_dist,
                car.current_input
            ))
        targets.append((
            c_start[0] + ux * stop_proj - rx * offset_dist,
            c_start[1] + uy * stop_proj - ry * offset_dist,
            car.current_input
        ))
        return targets

    def _build_spawn_uturn_targets(self, car, opp_exit):
        r_data = self.inputs[car.current_input]
        opp_data = self.inputs[opp_exit]
        ux, uy = r_data["dir"]
        c_start, _ = r_data["lanes"][car.lane]
        car_proj = (car.x - c_start[0]) * ux + (car.y - c_start[1]) * uy
        stop_proj = max(14.0, car_proj - 44.0)
        stop_pt = (c_start[0] + ux * stop_proj, c_start[1] + uy * stop_proj)

        opp_lane = opp_data["num_lanes"] - 1
        opp_pt, _ = project_on_road(stop_pt[0], stop_pt[1], opp_data, opp_lane)
        ox, oy = opp_data["dir"]
        mid_pt = ((opp_pt[0] + stop_pt[0]) / 2.0 + ox * 20.0, (opp_pt[1] + stop_pt[1]) / 2.0 + oy * 20.0)

        return [
            (opp_pt[0], opp_pt[1], opp_exit),
            (mid_pt[0], mid_pt[1], None),
            (stop_pt[0], stop_pt[1], car.current_input),
        ]

    def dispatch(self, car, cars, congestion, crashed_roads):
        self.target_car = car
        r_data = self.inputs[car.current_input]
        ux, uy = r_data["dir"]
        c_start, _ = r_data["lanes"][car.lane]
        car_proj = (car.x - c_start[0]) * ux + (car.y - c_start[1]) * uy

        is_spawn_crash = r_data["is_spawn"]
        opp_exit = self._find_opposite_road(car.current_input) if is_spawn_crash else None

        if is_spawn_crash and opp_exit:
            route_goal = opp_exit
            goal_lane = self.inputs[opp_exit]["num_lanes"] - 1
            end_targets = self._build_spawn_uturn_targets(car, opp_exit)
        else:
            route_goal = car.current_input
            end_targets = self._build_approach_targets(car, entry_proj=14.0)
            goal_lane = self.bypass_lane

        self.x, self.y = self.home_x, self.home_y
        self.curr_speed = 90.0
        self.wait_time = 0.0

        if self.use_station:
            best_cost = float("inf")
            best_plan = None

            for start_r in self.home_roads:
                sr_data = self.inputs[start_r]
                start_lane = goal_lane if start_r == route_goal else pick_emptiest_lane(cars, start_r, self.inputs)
                merge_pt, merge_proj = project_on_road(self.home_x, self.home_y, sr_data, start_lane)

                if start_r == route_goal and (is_spawn_crash or car_proj > merge_proj + 15.0):
                    cost = 10.0 if is_spawn_crash else (car_proj - merge_proj)
                    if cost < best_cost:
                        best_cost = cost
                        direct_targets = end_targets if is_spawn_crash else self._build_approach_targets(car, entry_proj=merge_proj + 10.0)
                        best_plan = ([start_r], start_lane, (merge_pt[0], merge_pt[1], start_r), direct_targets)
                else:
                    nxt_inter = self.outputs[sr_data["target"]]["next_intersection"]
                    if nxt_inter != "exit":
                        sub_cost, sub_seq = find_best_path_from_inter(
                            self.intersections, self.inputs, self.outputs,
                            nxt_inter, {route_goal},
                            congestion, crashed_roads, ignore_crash_road=car.current_input
                        )
                        if sub_seq:
                            rem = max(0.0, sr_data["length"] - merge_proj)
                            total_cost = rem + congestion.get(start_r, 0) * 180.0 + sub_cost
                            if total_cost < best_cost:
                                best_cost = total_cost
                                best_plan = ([start_r] + sub_seq, start_lane, (merge_pt[0], merge_pt[1], start_r), end_targets)

            if best_plan:
                road_seq, start_lane, start_override, chosen_targets = best_plan
                self.path = self._build_road_waypoints(
                    road_seq, cars,
                    first_lane_override=start_lane,
                    start_pt_override=start_override,
                    last_lane_override=goal_lane,
                    end_pts_override=chosen_targets
                )
            else:
                self.path = end_targets
        else:
            _, road_seq = find_best_path_from_inter(
                self.intersections, self.inputs, self.outputs,
                FALLBACK_DEPOT, {route_goal},
                congestion, crashed_roads, ignore_crash_road=car.current_input
            )
            if road_seq:
                self.path = self._build_road_waypoints(
                    road_seq, cars,
                    last_lane_override=goal_lane,
                    end_pts_override=end_targets
                )
            else:
                self.path = end_targets

        self.state = "dispatching"

    def start_return(self, cars, congestion, crashed_roads):
        car = self.target_car
        car.being_towed = True
        r_name = car.current_input
        r_data = self.inputs[r_name]

        if self.use_station:
            if r_name in self.home_roads:
                ux, uy = r_data["dir"]
                c_start, _ = r_data["lanes"][car.lane]
                curr_proj = (self.x - c_start[0]) * ux + (self.y - c_start[1]) * uy
                home_merge, home_proj = project_on_road(self.home_x, self.home_y, r_data, car.lane)
                if home_proj > curr_proj + 15.0:
                    self.path = [(home_merge[0], home_merge[1], r_name), (self.home_x, self.home_y, None)]
                    self.state = "returning"
                    self.wait_time = 0.0
                    return

            nxt_inter = self.outputs[r_data["target"]]["next_intersection"]
            pts = []
            turn_from_pt = None
            turn_from_dir = None

            if nxt_inter == "exit":
                origin_inter = r_data["intersection"]
                opp_in = self._find_opposite_road(r_name)
                ux, uy = r_data["dir"]
                rx, ry = r_data["right"]

                if opp_in:
                    opp_data = self.inputs[opp_in]
                    opp_lane = pick_emptiest_lane(cars, opp_in, self.inputs)
                    uturn_pt, _ = project_on_road(self.x, self.y, opp_data, opp_lane)
                    mid_pt = ((self.x + uturn_pt[0]) / 2.0 + ux * 22.0, (self.y + uturn_pt[1]) / 2.0 + uy * 22.0)
                    opp_end = opp_data["lanes"][opp_lane][1]

                    pts.append((mid_pt[0], mid_pt[1], None))
                    pts.append((uturn_pt[0], uturn_pt[1], opp_in))
                    pts.append((opp_end[0], opp_end[1], opp_in))
                    turn_from_pt = opp_end
                    turn_from_dir = opp_data["dir"]
                else:
                    rev_end = (r_data["x"] - rx * 14.0, r_data["y"] - ry * 14.0)
                    mid_pt = (self.x + ux * 20.0 - rx * 7.0, self.y + uy * 20.0 - ry * 7.0)
                    pts.append((mid_pt[0], mid_pt[1], None))
                    pts.append((rev_end[0], rev_end[1], r_name))
                    turn_from_pt = rev_end
                    turn_from_dir = (-ux, -uy)

                route_inter = origin_inter
            else:
                end = r_data["lanes"][car.lane][1]
                pts.append((end[0], end[1], r_name))
                turn_from_pt = end
                turn_from_dir = r_data["dir"]
                route_inter = nxt_inter

            if route_inter in self.intersections:
                bias = {}
                if self.left_road:
                    bias[self.left_road] = -160.0
                _, back_seq = find_best_path_from_inter(
                    self.intersections, self.inputs, self.outputs,
                    route_inter, set(self.home_roads),
                    congestion, crashed_roads, road_bias=bias
                )
                if back_seq:
                    first_r = back_seq[0]
                    first_lane = pick_emptiest_lane(cars, first_r, self.inputs)
                    turn_pts = build_turn_path(
                        self.intersections[route_inter],
                        turn_from_pt, turn_from_dir,
                        self.inputs[first_r]["lanes"][first_lane][0], self.inputs[first_r]["dir"],
                        first_lane
                    )
                    for tx, ty in turn_pts[1:]:
                        pts.append((tx, ty, None))

                    last_r = back_seq[-1]
                    last_lane = min(1 if last_r == self.left_road else 0, self.inputs[last_r]["num_lanes"] - 1)
                    home_merge, _ = project_on_road(self.home_x, self.home_y, self.inputs[last_r], last_lane)
                    sub_pts = self._build_road_waypoints(
                        back_seq, cars,
                        first_lane_override=first_lane,
                        last_lane_override=last_lane,
                        end_pts_override=[(home_merge[0], home_merge[1], last_r), (self.home_x, self.home_y, None)]
                    )
                    pts.extend(sub_pts[1:])
        else:
            end = r_data["lanes"][car.lane][1]
            pts = [(end[0], end[1], r_name), (self.home_x, self.home_y, None)]

        self.path = pts
        self.state = "returning"
        self.wait_time = 0.0

    def compute_speed_limit(self, cars, traffic_lights):
        if self.path and self.path[0][2]:
            r_name = self.path[0][2]
            o = self.outputs[self.inputs[r_name]["target"]]
            nxt = o["next_intersection"]
            if nxt in traffic_lights:
                if math.hypot(o["x"] - self.x, o["y"] - self.y) < 320:
                    traffic_lights[nxt].force_green(o["axis"])

        rad = math.radians(-self.angle)
        hx, hy = math.cos(rad), math.sin(rad)
        limit = self.max_speed
        hard_stop = False

        if self.wait_time > 1.5:
            return 85.0, False

        on_crash_road = (
            self.state == "dispatching"
            and self.target_car is not None
            and (
                (self.path and self.path[0][2] == self.target_car.current_input)
                or math.hypot(self.target_car.x - self.x, self.target_car.y - self.y) < 220.0
            )
        )

        if on_crash_road:
            limit = min(limit, 115.0)

        for other in cars:
            if other is self.target_car or other.being_towed or other.exited:
                continue
            vx, vy = other.x - self.x, other.y - self.y
            dist = math.hypot(vx, vy)
            if dist < FOLLOW_LOOKAHEAD:
                forward = vx * hx + vy * hy
                if forward <= 0.0:
                    continue
                side = abs(vx * (-hy) + vy * hx)
                orad = math.radians(-other.angle)
                same_dir = (hx * math.cos(orad) + hy * math.sin(orad)) > 0.35

                if on_crash_road:
                    if side < 16.0 and forward < 80.0:
                        limit = min(limit, 75.0)
                    continue

                if (same_dir or other.crashed) and side < 18.0:
                    if forward <= HARD_STOP_GAP + 6.0:
                        return 0.0, True
                    if forward <= QUEUE_STOP_GAP + 6.0:
                        limit = 0.0
                    else:
                        gap_rem = forward - (QUEUE_STOP_GAP + 6.0)
                        v_follow = math.sqrt(max(0.0, other.curr_speed ** 2 + 2.0 * 500.0 * gap_rem))
                        limit = min(limit, v_follow)
                elif not same_dir and forward < 66.0 and side < 12.0:
                    return 0.0, True

        return limit, hard_stop

    def update(self, dt, cars, traffic_lights, congestion, crashed_roads, stats):
        if self.state == "idle":
            return

        self.siren_timer += dt

        if self.state == "loading":
            self.curr_speed = 0.0
            self.load_timer -= dt
            if self.load_timer <= 0:
                self.start_return(cars, congestion, crashed_roads)
            return

        speed_cap, hard_stop = self.compute_speed_limit(cars, traffic_lights)
        if hard_stop:
            self.curr_speed = 0.0
            self.wait_time += dt
        else:
            if speed_cap > 25.0 and self.curr_speed > 20.0:
                self.wait_time = 0.0
            else:
                self.wait_time += dt
            if self.curr_speed > speed_cap:
                self.curr_speed = max(speed_cap, self.curr_speed - BRAKE_DECEL * dt)
            else:
                self.curr_speed = min(speed_cap, self.curr_speed + 320 * dt)

        remaining = self.curr_speed * dt
        while remaining > 0 and self.path:
            tx, ty, _ = self.path[0]
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist <= remaining:
                self.x, self.y = tx, ty
                remaining -= dist
                self.path.pop(0)
            else:
                self.x += (dx / dist) * remaining
                self.y += (dy / dist) * remaining
                self.angle = -math.degrees(math.atan2(dy, dx))
                remaining = 0

        if self.state == "returning" and self.target_car:
            rad = math.radians(-self.angle)
            self.target_car.x = self.x - math.cos(rad) * 46
            self.target_car.y = self.y - math.sin(rad) * 46
            self.target_car.angle = self.angle

        if not self.path:
            if self.state == "dispatching":
                self.state = "loading"
                self.load_timer = 1.2
                self.wait_time = 0.0
            elif self.state == "returning":
                if self.target_car:
                    self.target_car.exited = True
                self.target_car = None
                self.state = "idle"
                self.curr_speed = 0.0
                self.wait_time = 0.0
                self.x, self.y = self.home_x, self.home_y
                self.angle = self.idle_angle
                stats["cleared"] += 1


def spawn_car_from_edge(intersections, inputs, outputs, exit_roads, car_spawns, cars, preferred_spawn=None):
    pool = [preferred_spawn] if preferred_spawn else list(car_spawns)
    if not pool:
        pool = [k for k, v in inputs.items() if not v["is_spawn"]]
    random.shuffle(pool)

    for sp in pool:
        lanes = list(range(inputs[sp]["num_lanes"]))
        random.shuffle(lanes)
        for lane in lanes:
            sx, sy = inputs[sp]["lanes"][lane][0]
            if all(math.hypot(c.x - sx, c.y - sy) > 95 for c in cars if not c.exited):
                cars.append(Car(intersections, inputs, outputs, exit_roads, sp, lane))
                return True
    return False


def trigger_accident(cars, inputs, outputs, stats):
    active = sum(1 for c in cars if c.crashed and not c.exited)
    if active >= MAX_ACTIVE_ACCIDENTS:
        return False

    eligible = []
    for c in cars:
        if c.crashed or c.being_towed or c.exited or c.state != "road" or not c.path:
            continue
        r_data = inputs[c.current_input]
        if r_data["is_spawn"] or outputs[r_data["target"]]["next_intersection"] == "exit":
            continue
        start, end = r_data["lanes"][c.lane]
        if math.hypot(c.x - start[0], c.y - start[1]) > 65 and math.hypot(end[0] - c.x, end[1] - c.y) > 75:
            eligible.append(c)

    if not eligible:
        return False

    speeders = [c for c in eligible if c.is_speeder]
    victim = random.choice(speeders if (speeders and random.random() < 0.7) else eligible)
    victim.mark_as_accident(stats)
    return True