import math
import os
import random
import pygame

from config import BASE_DIR, DEFAULT_CARS, MAX_CARS
from map_loader import load_graph
from routing_algo import find_best_path_from_inter
from traffic_lights import TrafficLight
from vehicles import Car, TowTruck, spawn_car_from_edge, trigger_accident
from gui import (
    SimulationGUI,
    find_hovered_traffic_light,
    resolve_start_pick,
    resolve_dest_pick,
)


def main():
    pygame.init()
    screen = pygame.display.set_mode((0, 0), pygame.FULLSCREEN)
    pygame.display.set_caption("2D Smart Traffic Simulation")

    raw_bg = pygame.image.load(os.path.join(BASE_DIR, "City.jpg")).convert()
    intersections, inputs, outputs, car_spawns, tow_spawn = load_graph(
        os.path.join(BASE_DIR, "city_map.json")
    )

    exit_roads = {
        name for name, n in inputs.items()
        if not n["is_spawn"] and outputs[n["target"]]["next_intersection"] == "exit"
    }
    traffic_lights = {
        name: TrafficLight(name)
        for name, data in intersections.items()
        if data["type"] == "normal"
    }
    tow_truck = TowTruck(intersections, inputs, outputs, tow_spawn)
    gui = SimulationGUI(
        screen, raw_bg, intersections, inputs, outputs, car_spawns, tow_spawn, exit_roads
    )

    target_cars = DEFAULT_CARS
    cars = []
    shuffled_spawns = list(car_spawns)
    random.shuffle(shuffled_spawns)
    for sp in shuffled_spawns:
        if len(cars) < target_cars:
            spawn_car_from_edge(intersections, inputs, outputs, exit_roads, car_spawns, cars, preferred_spawn=sp)

    spawn_timer = 0.25
    stats = {"reroutes": 0, "accidents": 0, "cleared": 0}
    auto_accident_timer = 18.0

    custom_mode = None     
    pending_start = None
    ui_pulse = 0.0

    clock = pygame.time.Clock()
    show_graph = False
    dragging = False
    last_mouse = (0, 0)
    running = True

    while running:
        dt = min(clock.tick(60) / 1000.0, 0.05)
        ui_pulse += dt

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    if custom_mode is not None:
                        custom_mode = None
                        pending_start = None
                    else:
                        running = False
                elif event.key == pygame.K_l:
                    manual_tls = [tl for tl in traffic_lights.values() if tl.manual]
                    if manual_tls:
                        for tl in manual_tls:
                            tl.release_manual()
                    else:
                        for tl in traffic_lights.values():
                            tl.flip_axis()
                elif event.key == pygame.K_c:
                    if custom_mode is None:
                        custom_mode = "pick_start"
                        pending_start = None
                    else:
                        custom_mode = None
                        pending_start = None
                elif event.key == pygame.K_g:
                    show_graph = not show_graph
                elif event.key == pygame.K_a:
                    trigger_accident(cars, inputs, outputs, stats)
                elif event.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                    target_cars = min(MAX_CARS, target_cars + 5)
                elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                    target_cars = max(2, target_cars - 5)
                    while len(cars) > target_cars:
                        normal_cars = [c for c in cars if not c.crashed and not c.being_towed and not c.is_custom]
                        if not normal_cars:
                            break
                        cars.remove(normal_cars[-1])

            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 3:
                if custom_mode is not None:
                    custom_mode = None
                    pending_start = None
                else:
                    hit_tl = find_hovered_traffic_light(event.pos, outputs, traffic_lights, gui.cam)
                    if hit_tl:
                        inter_name, _, _ = hit_tl
                        traffic_lights[inter_name].release_manual()

            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                if gui.btn_lights.collidepoint(event.pos):
                    manual_tls = [tl for tl in traffic_lights.values() if tl.manual]
                    if manual_tls:
                        for tl in manual_tls:
                            tl.release_manual()
                    else:
                        for tl in traffic_lights.values():
                            tl.flip_axis()
                elif gui.btn_custom_car.collidepoint(event.pos):
                    if custom_mode is None:
                        custom_mode = "pick_start"
                        pending_start = None
                    else:
                        custom_mode = None
                        pending_start = None
                elif gui.btn_accident.collidepoint(event.pos):
                    trigger_accident(cars, inputs, outputs, stats)
                elif gui.btn_zoom_in.collidepoint(event.pos):
                    gui.cam.change_zoom(0.25)
                elif gui.btn_zoom_out.collidepoint(event.pos):
                    gui.cam.change_zoom(-0.25)
                elif custom_mode == "pick_start":
                    wx, wy = gui.cam.to_world(*event.pos)
                    picked = resolve_start_pick(wx, wy, car_spawns, inputs, outputs, cars)
                    if picked:
                        sx, sy = picked["point"]
                        if not any(math.hypot(c.x - sx, c.y - sy) < 55.0 for c in cars if not c.exited):
                            pending_start = picked
                            custom_mode = "pick_dest"
                elif custom_mode == "pick_dest" and pending_start:
                    wx, wy = gui.cam.to_world(*event.pos)
                    dest = resolve_dest_pick(wx, wy, intersections, inputs, outputs, exit_roads)
                    if dest:
                        start_road = pending_start["road"]
                        start_proj = pending_start["proj"]
                        same_road_ahead = (
                            dest["type"] == "road"
                            and dest["road"] == start_road
                            and dest["proj"] > start_proj + 15.0
                        )
                        nxt_inter = outputs[inputs[start_road]["target"]]["next_intersection"]
                        direct_inter = (dest["type"] == "intersection" and nxt_inter == dest["inter"])
                        _, test_route = find_best_path_from_inter(
                            intersections, inputs, outputs,
                            nxt_inter, dest["target_roads"],
                            {}, set()
                        )
                        if same_road_ahead or direct_inter or test_route:
                            new_car = Car(
                                intersections, inputs, outputs, exit_roads,
                                start_road, pending_start["lane"],
                                start_proj=start_proj,
                                custom_dest=dest
                            )
                            cars.append(new_car)
                            custom_mode = None
                            pending_start = None
                else:
                    hit_tl = find_hovered_traffic_light(event.pos, outputs, traffic_lights, gui.cam)
                    if hit_tl:
                        inter_name, axis, _ = hit_tl
                        traffic_lights[inter_name].set_manual_green(axis)
                    else:
                        dragging = True
                        last_mouse = event.pos

            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                dragging = False
            elif event.type == pygame.MOUSEMOTION and dragging:
                gui.cam.pan(event.pos[0] - last_mouse[0], event.pos[1] - last_mouse[1])
                last_mouse = event.pos
            elif event.type == pygame.MOUSEWHEEL:
                gui.cam.change_zoom(0.25 if event.y > 0 else -0.25)

        keys = pygame.key.get_pressed()
        pan_speed = 550 * dt
        if keys[pygame.K_LEFT]:
            gui.cam.pan(pan_speed, 0)
        if keys[pygame.K_RIGHT]:
            gui.cam.pan(-pan_speed, 0)
        if keys[pygame.K_UP]:
            gui.cam.pan(0, pan_speed)
        if keys[pygame.K_DOWN]:
            gui.cam.pan(0, -pan_speed)

        spawn_timer -= dt
        ai_count = sum(1 for c in cars if not c.is_custom)
        if ai_count < target_cars and spawn_timer <= 0:
            if spawn_car_from_edge(intersections, inputs, outputs, exit_roads, car_spawns, cars):
                spawn_timer = 0.25

        congestion = {name: 0 for name in inputs}
        crashed_roads = set()
        for car in cars:
            if car.being_towed or car.exited:
                continue
            if car.crashed:
                congestion[car.current_input] += 8
                crashed_roads.add(car.current_input)
            elif car.state == "road":
                congestion[car.current_input] += 2 if car.curr_speed < 45 else 1

        auto_accident_timer -= dt
        if auto_accident_timer <= 0:
            if sum(1 for c in cars if c.crashed) == 0:
                trigger_accident(cars, inputs, outputs, stats)
            auto_accident_timer = random.uniform(18.0, 24.0)

        if tow_truck.state == "idle":
            waiting_crashes = [c for c in cars if c.crashed and not c.being_towed and not c.exited]
            if waiting_crashes:
                tow_truck.dispatch(waiting_crashes[0], cars, congestion, crashed_roads)

        for tl in traffic_lights.values():
            tl.update(dt)
        for car in cars:
            car.update(dt, cars, traffic_lights, congestion, crashed_roads, tow_truck, stats)
        tow_truck.update(dt, cars, traffic_lights, congestion, crashed_roads, stats)
        cars = [c for c in cars if not c.exited]

        gui.render(
            cars, tow_truck, traffic_lights, congestion,
            stats, target_cars, show_graph,
            custom_mode, pending_start, ui_pulse
        )

    pygame.quit()


if __name__ == "__main__":
    main()