import math
import pygame
from config import (
    CONGESTION_THRESHOLD,
    LIGHT_COLORS,
    SPRITE_SCALE,
    shade,
    point_to_segment_dist,
)
from routing_algo import pick_emptiest_lane


class Camera:
    def __init__(self, raw_bg, win_w, win_h):
        self.raw_bg = raw_bg
        self.orig_w, self.orig_h = raw_bg.get_size()
        self.win_w = win_w
        self.win_h = win_h
        self.base_scale = min(win_w / self.orig_w, win_h / self.orig_h)
        self.zoom = 1.0
        self.min_zoom = 0.75
        self.max_zoom = 2.75
        self.cx = self.orig_w / 2.0
        self.cy = self.orig_h / 2.0
        self.scaled_bg = None
        self.rebuild_bg()

    @property
    def scale(self):
        return self.base_scale * self.zoom

    def rebuild_bg(self):
        w = max(1, int(self.orig_w * self.scale))
        h = max(1, int(self.orig_h * self.scale))
        self.scaled_bg = pygame.transform.smoothscale(self.raw_bg, (w, h)).convert()
        self.clamp()

    def change_zoom(self, delta):
        new_zoom = max(self.min_zoom, min(self.max_zoom, round(self.zoom + delta, 2)))
        if new_zoom != self.zoom:
            self.zoom = new_zoom
            self.rebuild_bg()

    def pan(self, dx_screen, dy_screen):
        self.cx -= dx_screen / self.scale
        self.cy -= dy_screen / self.scale
        self.clamp()

    def clamp(self):
        half_vw = (self.win_w / 2.0) / self.scale
        half_vh = (self.win_h / 2.0) / self.scale
        if half_vw * 2 >= self.orig_w:
            self.cx = self.orig_w / 2.0
        else:
            self.cx = max(half_vw, min(self.orig_w - half_vw, self.cx))

        if half_vh * 2 >= self.orig_h:
            self.cy = self.orig_h / 2.0
        else:
            self.cy = max(half_vh, min(self.orig_h - half_vh, self.cy))

    def to_screen(self, x, y):
        sx = (x - self.cx) * self.scale + self.win_w / 2.0
        sy = (y - self.cy) * self.scale + self.win_h / 2.0
        return int(sx), int(sy)

    def to_world(self, sx, sy):
        wx = (sx - self.win_w / 2.0) / self.scale + self.cx
        wy = (sy - self.win_h / 2.0) / self.scale + self.cy
        return wx, wy


def create_car_sprite(color, body_type="sedan", is_speeder=False, braking=False):
    W, H = 224, 112
    surf = pygame.Surface((W, H), pygame.SRCALPHA)

    L = 158 if body_type == "suv" else 152
    BW = 76 if body_type == "suv" else 70
    x0 = (W - L) // 2
    y0 = (H - BW) // 2
    x1 = x0 + L
    y1 = y0 + BW

    pygame.draw.polygon(
        surf, (215, 240, 255, 34),
        [(x1 - 8, y0 + 10), (W - 2, y0 - 2), (W - 2, y0 + 28), (x1 - 8, y0 + 22)]
    )
    pygame.draw.polygon(
        surf, (215, 240, 255, 34),
        [(x1 - 8, y1 - 22), (W - 2, y1 - 28), (W - 2, y1 + 2), (x1 - 8, y1 - 10)]
    )

    pygame.draw.rect(surf, (0, 0, 0, 38), (x0 - 2, y0 + 2, L + 10, BW + 10), border_radius=26)
    pygame.draw.rect(surf, (0, 0, 0, 82), (x0 + 3, y0 + 6, L, BW), border_radius=24)

    if body_type == "suv":
        cab_x0, cab_x1 = x0 + 16, x1 - 34
    elif body_type == "coupe":
        cab_x0, cab_x1 = x0 + 24, x1 - 44
    else:
        cab_x0, cab_x1 = x0 + 26, x1 - 36

    mirror_x = cab_x1 - 12
    mirror_col = (24, 28, 36) if is_speeder else shade(color, 0.85)
    pygame.draw.polygon(surf, mirror_col, [(mirror_x, y0 + 2), (mirror_x - 7, y0 - 6), (mirror_x + 4, y0 - 5), (mirror_x + 7, y0 + 2)])
    pygame.draw.polygon(surf, mirror_col, [(mirror_x, y1 - 2), (mirror_x - 7, y1 + 6), (mirror_x + 4, y1 + 5), (mirror_x + 7, y1 - 2)])

    pygame.draw.rect(surf, shade(color, 0.45), (x0, y0, L, BW), border_radius=23)
    pygame.draw.rect(surf, color, (x0 + 3, y0 + 3, L - 6, BW - 6), border_radius=21)

    crease_col = shade(color, 1.16) if sum(color) < 550 else shade(color, 0.88)
    pygame.draw.line(surf, crease_col, (cab_x1 + 2, y0 + 15), (x1 - 14, y0 + 21), 2)
    pygame.draw.line(surf, crease_col, (cab_x1 + 2, y1 - 15), (x1 - 14, y1 - 21), 2)
    pygame.draw.rect(surf, (255, 255, 255, 32), (x0 + 16, y0 + 6, L - 32, 7), border_radius=4)

    if is_speeder:
        stripe_col = (255, 255, 255, 200) if sum(color) < 480 else (28, 32, 42, 220)
        pygame.draw.rect(surf, stripe_col, (x0 + 6, H // 2 - 7, L - 12, 5))
        pygame.draw.rect(surf, stripe_col, (x0 + 6, H // 2 + 2, L - 12, 5))
        pygame.draw.rect(surf, (22, 26, 34), (x0 + 4, y0 + 8, 9, BW - 16), border_radius=3)

    cab_w = cab_x1 - cab_x0
    pygame.draw.rect(surf, (18, 25, 36), (cab_x0, y0 + 9, cab_w, BW - 18), border_radius=14)

    if body_type == "suv":
        roof_x0, roof_x1 = cab_x0 + 14, cab_x1 - 24
    elif body_type == "coupe":
        roof_x0, roof_x1 = cab_x0 + 20, cab_x1 - 26
    else:
        roof_x0, roof_x1 = cab_x0 + 20, cab_x1 - 24

    roof_col = (24, 30, 42) if (is_speeder or body_type == "coupe") else shade(color, 1.08)
    pygame.draw.rect(surf, roof_col, (roof_x0, y0 + 14, roof_x1 - roof_x0, BW - 28), border_radius=9)

    if body_type != "coupe" and not is_speeder:
        pygame.draw.rect(surf, (24, 34, 48), (roof_x0 + 6, y0 + 18, (roof_x1 - roof_x0) - 12, BW - 36), border_radius=6)

    if body_type == "suv":
        pygame.draw.line(surf, (215, 222, 232), (roof_x0 + 2, y0 + 14), (roof_x1 - 2, y0 + 14), 3)
        pygame.draw.line(surf, (215, 222, 232), (roof_x0 + 2, y1 - 14), (roof_x1 - 2, y1 - 14), 3)

    pillar_col = shade(color, 0.92)
    pygame.draw.line(surf, pillar_col, (roof_x1 - 2, y0 + 14), (cab_x1 - 4, y0 + 10), 3)
    pygame.draw.line(surf, pillar_col, (roof_x1 - 2, y1 - 14), (cab_x1 - 4, y1 - 10), 3)
    pygame.draw.line(surf, pillar_col, (roof_x0 + 2, y0 + 14), (cab_x0 + 4, y0 + 10), 3)
    pygame.draw.line(surf, pillar_col, (roof_x0 + 2, y1 - 14), (cab_x0 + 4, y1 - 10), 3)

    pygame.draw.polygon(
        surf, (255, 255, 255, 42),
        [(cab_x1 - 18, y0 + 14), (cab_x1 - 6, y0 + 14), (cab_x1 - 12, y0 + 34), (cab_x1 - 22, y0 + 34)]
    )

    pygame.draw.polygon(surf, (235, 250, 255), [(x1 - 14, y0 + 9), (x1 - 4, y0 + 13), (x1 - 5, y0 + 23), (x1 - 11, y0 + 19)])
    pygame.draw.polygon(surf, (235, 250, 255), [(x1 - 14, y1 - 9), (x1 - 4, y1 - 13), (x1 - 5, y1 - 23), (x1 - 11, y1 - 19)])

    if braking:
        pygame.draw.ellipse(surf, (255, 30, 30, 125), (x0 - 16, y0 + 4, 28, BW - 8))
        pygame.draw.rect(surf, (255, 75, 75), (x0 + 2, y0 + 11, 7, BW - 22), border_radius=3)
        pygame.draw.rect(surf, (255, 210, 210), (x0 + 3, y0 + 13, 3, 14), border_radius=2)
        pygame.draw.rect(surf, (255, 210, 210), (x0 + 3, y1 - 27, 3, 14), border_radius=2)
    else:
        pygame.draw.rect(surf, (195, 25, 35), (x0 + 3, y0 + 12, 5, BW - 24), border_radius=2)

    return pygame.transform.smoothscale(surf, (W // 2, H // 2))


def create_tow_sprite():
    W, H = 256, 120
    surf = pygame.Surface((W, H), pygame.SRCALPHA)

    L, BW = 184, 82
    x0 = (W - L) // 2
    y0 = (H - BW) // 2
    x1 = x0 + L
    y1 = y0 + BW

    pygame.draw.polygon(surf, (255, 248, 210, 38), [(x1 - 6, y0 + 10), (W - 2, y0 - 2), (W - 2, y0 + 30), (x1 - 6, y0 + 24)])
    pygame.draw.polygon(surf, (255, 248, 210, 38), [(x1 - 6, y1 - 24), (W - 2, y1 - 30), (W - 2, y1 + 2), (x1 - 6, y1 - 10)])

    pygame.draw.rect(surf, (0, 0, 0, 42), (x0 - 2, y0 + 2, L + 10, BW + 10), border_radius=18)
    pygame.draw.rect(surf, (0, 0, 0, 88), (x0 + 3, y0 + 6, L, BW), border_radius=16)

    bed_w = 112
    pygame.draw.rect(surf, (32, 38, 48), (x0, y0 + 2, bed_w, BW - 4), border_radius=10)
    pygame.draw.rect(surf, (62, 72, 86), (x0 + 4, y0 + 6, bed_w - 8, BW - 12), border_radius=7)

    for ry in (y0 + 16, y0 + 30, y1 - 30, y1 - 16):
        pygame.draw.line(surf, (44, 52, 64), (x0 + 14, ry), (x0 + bed_w - 10, ry), 3)

    for sy in range(y0 + 10, y1 - 14, 14):
        pygame.draw.rect(surf, (255, 195, 0), (x0 + 4, sy, 8, 7), border_radius=2)

    pygame.draw.rect(surf, (245, 175, 10), (x0 + bed_w - 22, H // 2 - 12, 16, 24), border_radius=4)
    pygame.draw.line(surf, (200, 210, 222), (x0 + 18, H // 2), (x0 + bed_w - 16, H // 2), 5)

    cab_x0 = x0 + bed_w + 4
    cab_w = x1 - cab_x0
    cab_col = (250, 182, 18)

    pygame.draw.rect(surf, (28, 32, 40), (cab_x0 + 32, y0 - 7, 10, 9), border_radius=3)
    pygame.draw.rect(surf, (28, 32, 40), (cab_x0 + 32, y1 - 2, 10, 9), border_radius=3)

    pygame.draw.rect(surf, shade(cab_col, 0.5), (cab_x0, y0, cab_w, BW), border_radius=18)
    pygame.draw.rect(surf, cab_col, (cab_x0 + 3, y0 + 3, cab_w - 6, BW - 6), border_radius=16)

    pygame.draw.rect(surf, (20, 28, 40), (cab_x0 + 30, y0 + 10, 24, BW - 20), border_radius=8)
    pygame.draw.polygon(
        surf, (255, 255, 255, 45),
        [(cab_x0 + 34, y0 + 14), (cab_x0 + 48, y0 + 14), (cab_x0 + 44, y0 + 36), (cab_x0 + 32, y0 + 36)]
    )

    pygame.draw.rect(surf, (30, 35, 45), (cab_x0 + 12, y0 + 16, 12, BW - 32), border_radius=4)
    pygame.draw.rect(surf, (240, 252, 255), (x1 - 8, y0 + 11, 6, 15), border_radius=3)
    pygame.draw.rect(surf, (240, 252, 255), (x1 - 8, y1 - 26, 6, 15), border_radius=3)
    pygame.draw.rect(surf, (235, 40, 40), (x0 + 1, y0 + 8, 4, 14), border_radius=2)
    pygame.draw.rect(surf, (235, 40, 40), (x0 + 1, y1 - 22, 4, 14), border_radius=2)

    return pygame.transform.smoothscale(surf, (W // 2, H // 2))


def find_hovered_traffic_light(mouse_pos, outputs, traffic_lights, cam):
    mx, my = mouse_pos
    best_hit = None
    best_dist = max(14.0, 18.0 * cam.scale)
    for o in outputs.values():
        nxt = o["next_intersection"]
        if nxt in traffic_lights:
            rx, ry = o["right"]
            sx, sy = cam.to_screen(o["x"] + rx * 38, o["y"] + ry * 38)
            d = math.hypot(mx - sx, my - sy)
            if d <= best_dist:
                best_dist = d
                best_hit = (nxt, o["axis"], (sx, sy))
    return best_hit


def resolve_start_pick(wx, wy, car_spawns, inputs, outputs, cars):
    best_sp = None
    best_d = 48.0
    for sp in car_spawns:
        d = math.hypot(wx - inputs[sp]["x"], wy - inputs[sp]["y"])
        if d < best_d:
            best_d = d
            best_sp = sp

    if best_sp:
        lane = pick_emptiest_lane(cars, best_sp, inputs)
        sx, sy = inputs[best_sp]["lanes"][lane][0]
        return {"road": best_sp, "lane": lane, "proj": 0.0, "point": (sx, sy)}

    best_road = None
    best_rd = 32.0
    best_proj = 0.0
    for r_name, r_data in inputs.items():
        if r_data["is_spawn"] or outputs[r_data["target"]]["next_intersection"] == "exit":
            continue
        o = outputs[r_data["target"]]
        d, _, proj = point_to_segment_dist(wx, wy, r_data["x"], r_data["y"], o["x"], o["y"])
        if d < best_rd:
            best_rd = d
            best_road = r_name
            best_proj = max(24.0, min(r_data["length"] - 32.0, proj))

    if best_road:
        r_data = inputs[best_road]
        lane = pick_emptiest_lane(cars, best_road, inputs)
        s_pt = r_data["lanes"][lane][0]
        ux, uy = r_data["dir"]
        pt = (s_pt[0] + ux * best_proj, s_pt[1] + uy * best_proj)
        return {"road": best_road, "lane": lane, "proj": best_proj, "point": pt}

    return None


def resolve_dest_pick(wx, wy, intersections, inputs, outputs, exit_roads):
    best_ex = None
    best_ed = 50.0
    for ex_r in exit_roads:
        o = outputs[inputs[ex_r]["target"]]
        d = math.hypot(wx - o["x"], wy - o["y"])
        if d < best_ed:
            best_ed = d
            best_ex = ex_r

    if best_ex:
        o = outputs[inputs[best_ex]["target"]]
        return {
            "type": "exit",
            "target_roads": {best_ex},
            "road": best_ex,
            "point": (o["x"], o["y"]),
        }

    best_inter = None
    best_id = 44.0
    for i_name, i_data in intersections.items():
        d = math.hypot(wx - i_data["x"], wy - i_data["y"])
        if d < best_id:
            best_id = d
            best_inter = i_name

    if best_inter:
        incoming = {
            r_name for r_name, r_data in inputs.items()
            if outputs[r_data["target"]]["next_intersection"] == best_inter
        }
        if incoming:
            return {
                "type": "intersection",
                "inter": best_inter,
                "target_roads": incoming,
                "point": (intersections[best_inter]["x"], intersections[best_inter]["y"]),
            }

    best_road = None
    best_rd = 32.0
    best_proj = 0.0
    for r_name, r_data in inputs.items():
        if r_data["is_spawn"]:
            continue
        o = outputs[r_data["target"]]
        d, _, proj = point_to_segment_dist(wx, wy, r_data["x"], r_data["y"], o["x"], o["y"])
        if d < best_rd:
            best_rd = d
            best_road = r_name
            best_proj = max(24.0, min(r_data["length"] - 24.0, proj))

    if best_road:
        if best_road in exit_roads:
            o = outputs[inputs[best_road]["target"]]
            return {
                "type": "exit",
                "target_roads": {best_road},
                "road": best_road,
                "point": (o["x"], o["y"]),
            }
        r_data = inputs[best_road]
        s_pt = r_data["lanes"][0][0]
        ux, uy = r_data["dir"]
        return {
            "type": "road",
            "target_roads": {best_road},
            "road": best_road,
            "proj": best_proj,
            "point": (s_pt[0] + ux * best_proj, s_pt[1] + uy * best_proj),
        }

    return None


class SimulationGUI:
    def __init__(self, screen, raw_bg, intersections, inputs, outputs, car_spawns, tow_spawn, exit_roads):
        self.screen = screen
        self.win_w, self.win_h = screen.get_size()
        self.cam = Camera(raw_bg, self.win_w, self.win_h)

        self.intersections = intersections
        self.inputs = inputs
        self.outputs = outputs
        self.car_spawns = car_spawns
        self.tow_spawn = tow_spawn
        self.exit_roads = exit_roads
        self.exit_roads_sorted = sorted(exit_roads)

        self.font_hud = pygame.font.SysFont("consolas", 14, bold=True)
        self.font_btn = pygame.font.SysFont("consolas", 15, bold=True)
        self.font_tag = pygame.font.SysFont("consolas", 11, bold=True)

        self.btn_lights = pygame.Rect(self.win_w - 180, self.win_h - 290, 160, 44)
        self.btn_custom_car = pygame.Rect(self.win_w - 180, self.win_h - 234, 160, 44)
        self.btn_accident = pygame.Rect(self.win_w - 180, self.win_h - 178, 160, 44)
        self.btn_zoom_in = pygame.Rect(self.win_w - 180, self.win_h - 122, 160, 44)
        self.btn_zoom_out = pygame.Rect(self.win_w - 180, self.win_h - 66, 160, 44)

        self.car_sprite_cache = {}
        self.tow_sprite = create_tow_sprite()

    def get_car_sprite(self, car):
        braking = car.is_braking or car.crashed
        key = (car.color, car.body_type, car.is_speeder, braking)
        if key not in self.car_sprite_cache:
            self.car_sprite_cache[key] = create_car_sprite(
                car.color, car.body_type, car.is_speeder, braking=braking
            )
        return self.car_sprite_cache[key]

    def _draw_button(self, rect, label, mouse_pos, base_col=(25, 35, 50), hover_col=(45, 95, 165)):
        hovered = rect.collidepoint(mouse_pos)
        bg_color = hover_col if hovered else base_col
        if base_col[0] > 100 and base_col[1] < 60:
            border_color = (255, 180, 180)
        elif base_col[1] > 110:
            border_color = (140, 240, 255)
        else:
            border_color = (120, 190, 255) if hovered else (90, 110, 140)
        pygame.draw.rect(self.screen, bg_color, rect, border_radius=8)
        pygame.draw.rect(self.screen, border_color, rect, 2, border_radius=8)
        txt = self.font_btn.render(label, True, (245, 248, 255))
        self.screen.blit(txt, txt.get_rect(center=rect.center))

    def _draw_custom_route(self, car):
        if not car.is_custom or car.exited or car.being_towed:
            return

        pts = [self.cam.to_screen(car.x, car.y)]
        for px, py in car.path:
            pts.append(self.cam.to_screen(px, py))
        if car.state == "turning" and car.pending_end:
            pts.append(self.cam.to_screen(*car.pending_end))
        for r_name in car.planned_route:
            r_data = self.inputs[r_name]
            lane_idx = min(car.lane, r_data["num_lanes"] - 1)
            s_pt, e_pt = r_data["lanes"][lane_idx]
            pts.append(self.cam.to_screen(*s_pt))
            if car.dest_type == "road" and r_name == car.dest_road and car.dest_proj is not None:
                ux, uy = r_data["dir"]
                pts.append(self.cam.to_screen(s_pt[0] + ux * car.dest_proj, s_pt[1] + uy * car.dest_proj))
                break
            pts.append(self.cam.to_screen(*e_pt))

        if car.dest_point:
            pts.append(self.cam.to_screen(*car.dest_point))

        if len(pts) >= 2:
            pygame.draw.lines(self.screen, (0, 225, 255), False, pts, max(2, int(3 * self.cam.scale)))

        if car.dest_point:
            dx, dy = self.cam.to_screen(*car.dest_point)
            r_pin = max(6, int(11 * self.cam.scale))
            pygame.draw.circle(self.screen, (255, 65, 65), (dx, dy), r_pin)
            pygame.draw.circle(self.screen, (255, 255, 255), (dx, dy), r_pin, 2)
            lbl = self.font_tag.render("DEST", True, (255, 255, 255))
            bg = lbl.get_rect(center=(dx, dy - r_pin - 10)).inflate(6, 2)
            pygame.draw.rect(self.screen, (200, 35, 35), bg, border_radius=4)
            self.screen.blit(lbl, lbl.get_rect(center=bg.center))

    def _draw_car(self, car):
        if car.exited:
            return
        cx, cy = self.cam.to_screen(car.x, car.y)
        if not (-80 <= cx <= self.win_w + 80 and -80 <= cy <= self.win_h + 80):
            return

        if car.is_custom and not car.crashed and not car.being_towed:
            halo_r = max(12, int(25 * self.cam.scale))
            pygame.draw.circle(self.screen, (0, 230, 255), (cx, cy), halo_r, 2)
            lbl = self.font_tag.render("MY CAR", True, (15, 25, 35))
            bg = lbl.get_rect(center=(cx, cy - halo_r - 9)).inflate(6, 2)
            pygame.draw.rect(self.screen, (0, 225, 255), bg, border_radius=4)
            self.screen.blit(lbl, lbl.get_rect(center=bg.center))

        if car.crashed and not car.being_towed:
            r_pulse = max(10, int((28 + 5 * math.sin(car.hazard_timer * 9)) * self.cam.scale))
            if int(car.hazard_timer * 6) % 2 == 0:
                pygame.draw.circle(self.screen, (255, 50, 30), (cx, cy), r_pulse, 3)
            else:
                pygame.draw.circle(self.screen, (255, 190, 0), (cx, cy), r_pulse, 2)

        sprite = self.get_car_sprite(car)
        rotated = pygame.transform.rotozoom(sprite, car.angle, self.cam.scale / SPRITE_SCALE)
        rect = rotated.get_rect(center=(cx, cy))
        self.screen.blit(rotated, rect)

        if car.crashed and not car.being_towed:
            s = max(5, int(9 * self.cam.scale))
            pygame.draw.line(self.screen, (255, 40, 40), (cx - s, cy - s), (cx + s, cy + s), 2)
            pygame.draw.line(self.screen, (255, 40, 40), (cx + s, cy - s), (cx - s, cy + s), 2)

    def _draw_tow_truck(self, tow_truck):
        if tow_truck.state != "idle" and tow_truck.path:
            path_col = (0, 230, 210) if tow_truck.state == "returning" else (255, 215, 0)
            pts = [self.cam.to_screen(tow_truck.x, tow_truck.y)] + [
                self.cam.to_screen(px, py) for px, py, _ in tow_truck.path
            ]
            pygame.draw.lines(self.screen, path_col, False, pts, max(2, int(3 * self.cam.scale)))

        cx, cy = self.cam.to_screen(tow_truck.x, tow_truck.y)
        rotated = pygame.transform.rotozoom(self.tow_sprite, tow_truck.angle, self.cam.scale / SPRITE_SCALE)
        rect = rotated.get_rect(center=(cx, cy))
        self.screen.blit(rotated, rect)

        if tow_truck.state != "idle":
            rad = math.radians(-tow_truck.angle)
            hx, hy = math.cos(rad), math.sin(rad)
            rx, ry = -hy, hx
            bar_x, bar_y = tow_truck.x + hx * 10, tow_truck.y + hy * 10
            left_p = self.cam.to_screen(bar_x - rx * 4, bar_y - ry * 4)
            right_p = self.cam.to_screen(bar_x + rx * 4, bar_y + ry * 4)
            flash = int(tow_truck.siren_timer * 12) % 2 == 0
            c1 = (255, 195, 0) if flash else (0, 185, 255)
            c2 = (0, 185, 255) if flash else (255, 195, 0)
            r_led = max(3, int(5 * self.cam.scale))
            pygame.draw.circle(self.screen, c1, left_p, r_led)
            pygame.draw.circle(self.screen, c2, right_p, r_led)

    def render(
        self, cars, tow_truck, traffic_lights, congestion,
        stats, target_cars, show_graph,
        custom_mode, pending_start, ui_pulse
    ):
        self.screen.fill((15, 18, 25))
        self.screen.blit(self.cam.scaled_bg, self.cam.to_screen(0, 0))

        for n_name, score in congestion.items():
            n = self.inputs[n_name]
            thresh = CONGESTION_THRESHOLD if n["num_lanes"] == 2 else 3
            if score >= thresh or show_graph:
                o = self.outputs[n["target"]]
                if score >= thresh + 2:
                    col, width = (255, 50, 50), max(2, int(6 * self.cam.scale))
                    pygame.draw.line(self.screen, col, self.cam.to_screen(n["x"], n["y"]), self.cam.to_screen(o["x"], o["y"]), width)
                elif score >= thresh:
                    col, width = (255, 165, 0), max(2, int(4 * self.cam.scale))
                    pygame.draw.line(self.screen, col, self.cam.to_screen(n["x"], n["y"]), self.cam.to_screen(o["x"], o["y"]), width)
                elif show_graph:
                    col = (190, 90, 255) if n["is_spawn"] else ((0, 230, 160) if n["num_lanes"] == 2 else (0, 180, 255))
                    for l_start, l_end in n["lanes"]:
                        pygame.draw.line(self.screen, col, self.cam.to_screen(*l_start), self.cam.to_screen(*l_end), 1)

        if show_graph:
            for sp in self.car_spawns:
                pygame.draw.circle(self.screen, (200, 95, 255), self.cam.to_screen(self.inputs[sp]["x"], self.inputs[sp]["y"]), max(5, int(10 * self.cam.scale)))
            if self.tow_spawn:
                pygame.draw.circle(self.screen, (255, 200, 0), self.cam.to_screen(self.tow_spawn["x"], self.tow_spawn["y"]), max(6, int(12 * self.cam.scale)), 2)

        for car in cars:
            if car.is_custom:
                self._draw_custom_route(car)

        mouse_pos = pygame.mouse.get_pos()
        m_wx, m_wy = self.cam.to_world(*mouse_pos)
        pulse_r = int(14 + 4 * math.sin(ui_pulse * 6))

        if custom_mode == "pick_start":
            for idx, sp in enumerate(self.car_spawns, 1):
                sx, sy = self.cam.to_screen(self.inputs[sp]["x"], self.inputs[sp]["y"])
                r_m = max(8, int(pulse_r * self.cam.scale))
                pygame.draw.circle(self.screen, (20, 235, 120), (sx, sy), r_m, 3)
                lbl = self.font_tag.render(f"IN-{idx}", True, (255, 255, 255))
                bg = lbl.get_rect(center=(sx, sy - r_m - 9)).inflate(6, 2)
                pygame.draw.rect(self.screen, (15, 130, 70), bg, border_radius=4)
                self.screen.blit(lbl, lbl.get_rect(center=bg.center))

            hovered_start = resolve_start_pick(m_wx, m_wy, self.car_spawns, self.inputs, self.outputs, cars)
            if hovered_start:
                hx, hy = self.cam.to_screen(*hovered_start["point"])
                pygame.draw.circle(self.screen, (0, 240, 255), (hx, hy), max(9, int(15 * self.cam.scale)), 3)

        elif custom_mode == "pick_dest" and pending_start:
            st_sx, st_sy = self.cam.to_screen(*pending_start["point"])
            pygame.draw.circle(self.screen, (0, 235, 255), (st_sx, st_sy), max(8, int(13 * self.cam.scale)))
            pygame.draw.line(self.screen, (0, 225, 255), (st_sx, st_sy), mouse_pos, 2)

            for idx, ex_r in enumerate(self.exit_roads_sorted, 1):
                o = self.outputs[self.inputs[ex_r]["target"]]
                ex_sx, ex_sy = self.cam.to_screen(o["x"], o["y"])
                r_m = max(8, int(pulse_r * self.cam.scale))
                pygame.draw.circle(self.screen, (255, 65, 65), (ex_sx, ex_sy), r_m, 3)
                lbl = self.font_tag.render(f"EXIT-{idx}", True, (255, 255, 255))
                bg = lbl.get_rect(center=(ex_sx, ex_sy - r_m - 9)).inflate(6, 2)
                pygame.draw.rect(self.screen, (185, 30, 30), bg, border_radius=4)
                self.screen.blit(lbl, lbl.get_rect(center=bg.center))

            for i_data in self.intersections.values():
                ix, iy = self.cam.to_screen(i_data["x"], i_data["y"])
                pygame.draw.circle(self.screen, (255, 200, 40), (ix, iy), max(6, int(11 * self.cam.scale)), 2)

            hovered_dest = resolve_dest_pick(m_wx, m_wy, self.intersections, self.inputs, self.outputs, self.exit_roads)
            if hovered_dest:
                dx, dy = self.cam.to_screen(*hovered_dest["point"])
                pygame.draw.circle(self.screen, (255, 220, 50), (dx, dy), max(10, int(16 * self.cam.scale)), 3)

        hovered_tl = find_hovered_traffic_light(mouse_pos, self.outputs, traffic_lights, self.cam) if custom_mode is None else None

        for o in self.outputs.values():
            nxt = o["next_intersection"]
            if nxt in traffic_lights:
                tl = traffic_lights[nxt]
                rx, ry = o["right"]
                pos = self.cam.to_screen(o["x"] + rx * 38, o["y"] + ry * 38)
                color = LIGHT_COLORS[tl.get_state(o["axis"])]
                outer_r = max(5, int(13 * self.cam.scale))
                inner_r = max(3, int(9 * self.cam.scale))

                is_hovered_pair = (hovered_tl is not None and hovered_tl[0] == nxt and hovered_tl[1] == o["axis"])
                if is_hovered_pair:
                    pygame.draw.circle(self.screen, (0, 235, 255), pos, outer_r + 4, 2)
                elif tl.manual:
                    pygame.draw.circle(self.screen, (255, 255, 255), pos, outer_r + 3, 2)

                pygame.draw.circle(self.screen, (20, 20, 20), pos, outer_r)
                pygame.draw.circle(self.screen, color, pos, inner_r)

        for car in cars:
            self._draw_car(car)
        self._draw_tow_truck(tow_truck)

        if hovered_tl is not None:
            h_inter, h_axis, (hx, hy) = hovered_tl
            h_tl = traffic_lights[h_inter]
            mode_str = "MANUAL" if h_tl.manual else "AUTO"
            tip_text = f"{h_inter} [{h_axis}] ({mode_str}) | L-Click: Toggle | R-Click: Auto"
            t_surf = self.font_tag.render(tip_text, True, (245, 250, 255))
            t_bg = t_surf.get_rect(center=(hx, hy - 22)).inflate(10, 6)
            t_bg.clamp_ip(pygame.Rect(8, 44, self.win_w - 16, self.win_h - 52))
            pygame.draw.rect(self.screen, (18, 28, 42), t_bg, border_radius=5)
            pygame.draw.rect(self.screen, (0, 225, 255), t_bg, 1, border_radius=5)
            self.screen.blit(t_surf, t_surf.get_rect(center=t_bg.center))

        manual_lights_cnt = sum(1 for tl in traffic_lights.values() if tl.manual)

        hud_bar = pygame.Surface((self.win_w, 38), pygame.SRCALPHA)
        hud_bar.fill((15, 20, 30, 220))
        self.screen.blit(hud_bar, (0, 0))
        hud_text = (
            f"Cars:{len(cars)}/{target_cars} | Reroutes:{stats['reroutes']} | "
            f"Accidents:{stats['accidents']} (Cleared:{stats['cleared']}) | Tow:{tow_truck.state.upper()} | "
            f"ManualLights:{manual_lights_cnt} || Click Light: Toggle | [L] Auto [C] Car [A] Crash [ESC] Exit"
        )
        self.screen.blit(self.font_hud.render(hud_text, True, (235, 240, 250)), (12, 10))

        if custom_mode is not None:
            banner_msg = (
                "STEP 1/2: Click a GREEN Entry Point (or any road) to spawn your car  |  [Right-Click / ESC] Cancel"
                if custom_mode == "pick_start" else
                "STEP 2/2: Click a RED Exit, YELLOW Intersection, or any Road as Destination  |  [Right-Click / ESC] Cancel"
            )
            b_txt = self.font_hud.render(banner_msg, True, (255, 255, 255))
            b_rect = b_txt.get_rect(center=(self.win_w // 2, 60)).inflate(22, 10)
            pygame.draw.rect(self.screen, (15, 115, 155) if custom_mode == "pick_start" else (180, 75, 20), b_rect, border_radius=8)
            pygame.draw.rect(self.screen, (220, 245, 255), b_rect, 2, border_radius=8)
            self.screen.blit(b_txt, b_txt.get_rect(center=b_rect.center))

        if manual_lights_cnt > 0:
            self._draw_button(self.btn_lights, f"Auto Lights ({manual_lights_cnt})", mouse_pos, (20, 125, 85), (30, 165, 110))
        else:
            self._draw_button(self.btn_lights, "Flip Lights (L)", mouse_pos)

        if custom_mode is None:
            self._draw_button(self.btn_custom_car, "Add Car (C)", mouse_pos, (18, 115, 150), (28, 155, 195))
        else:
            self._draw_button(self.btn_custom_car, "Cancel (C)", mouse_pos, (165, 95, 20), (205, 120, 30))
        self._draw_button(self.btn_accident, "Accident (A)", mouse_pos, (145, 28, 28), (195, 42, 42))
        self._draw_button(self.btn_zoom_in, "Zoom In (+)", mouse_pos)
        self._draw_button(self.btn_zoom_out, "Zoom Out (-)", mouse_pos)

        pygame.display.flip()