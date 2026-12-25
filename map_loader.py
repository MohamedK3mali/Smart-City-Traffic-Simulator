import json
import math
from config import TWO_LANE_OFFSETS, ONE_LANE_OFFSETS


def load_graph(json_path):
    with open(json_path, encoding="utf-8") as f:
        data = json.load(f)

    layers = {l["name"]: l["objects"] for l in data["layers"] if l["type"] == "objectgroup"}
    layers_lower = {k.lower(): v for k, v in layers.items()}

    def props_of(obj):
        res = {}
        for p in obj.get("properties", []):
            val = p["value"].strip() if isinstance(p["value"], str) else p["value"]
            res[p["name"].strip()] = val
        return res

    intersections = {}
    for obj in layers["Intersections"]:
        p = props_of(obj)
        intersections[obj["name"].strip()] = {
            "x": obj["x"], "y": obj["y"],
            "type": p.get("type", "normal"),
            "radius": float(p.get("radius", 0.0)),
            "inputs": []
        }

    by_y = sorted(intersections.keys(), key=lambda k: intersections[k]["y"])
    by_x = sorted(intersections.keys(), key=lambda k: intersections[k]["x"])
    middle_row_inters = set(by_y[3:6]) if len(by_y) >= 9 else {"I-4", "I-5", "I-6"}
    right_col_inters = set(by_x[6:9]) if len(by_x) >= 9 else {"I-3", "I-6", "I-9"}

    def get_lane_offsets(is_horizontal, inter_a, inter_b):
        if is_horizontal and (inter_a in middle_row_inters or inter_b in middle_row_inters):
            return TWO_LANE_OFFSETS
        if (not is_horizontal) and (inter_a in right_col_inters or inter_b in right_col_inters):
            return TWO_LANE_OFFSETS
        return ONE_LANE_OFFSETS

    inputs = {}
    for obj in layers["Inputs"]:
        p = props_of(obj)
        name = obj["name"].strip()
        inter = p["intersection"]
        inputs[name] = {
            "x": obj["x"], "y": obj["y"],
            "intersection": inter,
            "target": p["target"],
            "is_spawn": False
        }
        intersections[inter]["inputs"].append(name)

    outputs = {}
    for obj in layers["Outputs"]:
        p = props_of(obj)
        outputs[obj["name"].strip()] = {
            "x": obj["x"], "y": obj["y"],
            "next_intersection": p["next_intersection"]
        }

    for n_name, n in inputs.items():
        o = outputs[n["target"]]
        dx, dy = o["x"] - n["x"], o["y"] - n["y"]
        length = math.hypot(dx, dy) or 1.0
        ux, uy = dx / length, dy / length
        rx, ry = -uy, ux
        is_horiz = abs(ux) >= abs(uy)
        offsets = get_lane_offsets(is_horiz, n["intersection"], o["next_intersection"])

        n["dir"] = (ux, uy)
        n["right"] = (rx, ry)
        n["length"] = length
        n["num_lanes"] = len(offsets)
        n["lanes"] = [
            ((n["x"] + rx * off, n["y"] + ry * off), (o["x"] + rx * off, o["y"] + ry * off))
            for off in offsets
        ]

        o["dir"] = (ux, uy)
        o["right"] = (rx, ry)
        o["axis"] = "EW" if is_horiz else "NS"

    car_spawns = []
    tow_spawn = None
    spawn_objs = layers_lower.get("spawns", [])

    for obj in spawn_objs:
        p = props_of(obj)
        s_name = obj["name"].strip()
        s_type = str(p.get("type", "")).lower()

        if s_type == "car":
            nxt_inter = p.get("next_intersection", "")
            if nxt_inter not in intersections:
                print(f"[WARNING] Spawn '{s_name}' has invalid next_intersection: '{nxt_inter}'")
                continue

            exit_candidates = [
                in_name for in_name in intersections[nxt_inter]["inputs"]
                if outputs[inputs[in_name]["target"]]["next_intersection"] == "exit"
            ]
            if not exit_candidates:
                print(f"[WARNING] No exit road found at '{nxt_inter}' for spawn '{s_name}'")
                continue

            best_out_n = min(
                exit_candidates,
                key=lambda in_name: math.hypot(
                    outputs[inputs[in_name]["target"]]["x"] - obj["x"],
                    outputs[inputs[in_name]["target"]]["y"] - obj["y"]
                )
            )
            ref_n = inputs[best_out_n]
            ux, uy = -ref_n["dir"][0], -ref_n["dir"][1]
            rx, ry = -uy, ux
            is_horiz = abs(ux) >= abs(uy)
            offsets = get_lane_offsets(is_horiz, "SPAWN", nxt_inter)

            dist = (ref_n["x"] - obj["x"]) * ux + (ref_n["y"] - obj["y"]) * uy
            dist = max(45.0, dist)
            end_x = obj["x"] + ux * dist
            end_y = obj["y"] + uy * dist

            target_name = f"{s_name}-O"
            outputs[target_name] = {
                "x": end_x, "y": end_y,
                "next_intersection": nxt_inter,
                "dir": (ux, uy),
                "right": (rx, ry),
                "axis": "EW" if is_horiz else "NS"
            }
            inputs[s_name] = {
                "x": obj["x"], "y": obj["y"],
                "intersection": "SPAWN",
                "target": target_name,
                "is_spawn": True,
                "dir": (ux, uy),
                "right": (rx, ry),
                "length": dist,
                "num_lanes": len(offsets),
                "lanes": [
                    ((obj["x"] + rx * off, obj["y"] + ry * off), (end_x + rx * off, end_y + ry * off))
                    for off in offsets
                ]
            }
            car_spawns.append(s_name)

        elif s_type == "tow":
            left_r = p.get("left_road", "")
            right_r = p.get("right_road", "")
            if left_r not in inputs:
                print(f"[WARNING] Tow-Spawn left_road '{left_r}' not found in Inputs!")
            if right_r not in inputs:
                print(f"[WARNING] Tow-Spawn right_road '{right_r}' not found in Inputs!")
            tow_spawn = {
                "x": obj["x"], "y": obj["y"],
                "left_road": left_r,
                "right_road": right_r
            }

    two_lane_cnt = sum(1 for n in inputs.values() if not n["is_spawn"] and n["num_lanes"] == 2)
    one_lane_cnt = sum(1 for n in inputs.values() if not n["is_spawn"] and n["num_lanes"] == 1)
    print(
        f"[MAP LOADED] Intersections: {len(intersections)} | "
        f"2-Lane Roads: {two_lane_cnt} | 1-Lane Roads: {one_lane_cnt} | "
        f"Car Spawns: {len(car_spawns)} | Tow Spawn: {'OK' if tow_spawn else 'MISSING (Fallback I-5)'}"
    )

    return intersections, inputs, outputs, car_spawns, tow_spawn