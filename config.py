import math
import os

BASE_DIR = os.path.dirname(os.path.abspath(__file__))

TWO_LANE_OFFSETS = [-14.0, 14.0]  
ONE_LANE_OFFSETS = [6.0]          
ROUNDABOUT_OFFSETS = [32.0, 48.0]
CONGESTION_THRESHOLD = 4
MAX_ACTIVE_ACCIDENTS = 4
COLLISION_ACCIDENT_TIME = 15.0   
DEFAULT_CARS = 0
MAX_CARS = 20
FALLBACK_DEPOT = "I-5"
SPRITE_SCALE = 2.0

QUEUE_STOP_GAP = 74.0    
HARD_STOP_GAP = 56.0     
FOLLOW_LOOKAHEAD = 175.0  
BRAKE_DECEL = 780.0
ACCEL_RATE = 260.0

CAR_COLORS = [
    (242, 245, 248), 
    (46, 52, 64),     
    (176, 186, 198),  
    (28, 98, 168),   
    (205, 38, 54),   
    (26, 138, 122),   
    (218, 118, 52),  
    (96, 110, 132),   
]

LIGHT_COLORS = {
    "GREEN": (30, 230, 90),
    "YELLOW": (255, 210, 0),
    "RED": (240, 45, 45),
}


def shade(color, factor):
    return tuple(max(0, min(255, int(c * factor))) for c in color)


def point_to_segment_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0:
        return math.hypot(px - x1, py - y1), (x1, y1), 0.0
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return math.hypot(px - proj_x, py - proj_y), (proj_x, proj_y), t * math.sqrt(l2)


def project_on_road(px, py, r_data, lane):
    lane = min(lane, r_data["num_lanes"] - 1)
    start, _ = r_data["lanes"][lane]
    ux, uy = r_data["dir"]
    proj = (px - start[0]) * ux + (py - start[1]) * uy
    proj = max(22.0, min(r_data["length"] - 22.0, proj))
    return (start[0] + ux * proj, start[1] + uy * proj), proj


def cars_physically_collide(car_a, car_b):
    dx = car_b.x - car_a.x
    dy = car_b.y - car_a.y
    if dx * dx + dy * dy > 42.0 * 42.0:
        return False

    hl, hw = 18.5, 8.5
    ra = math.radians(-car_a.angle)
    ax, ay = math.cos(ra), math.sin(ra)
    arx, ary = -ay, ax

    rb = math.radians(-car_b.angle)
    bx, by = math.cos(rb), math.sin(rb)
    brx, bry = -by, bx

    for ux, uy in ((ax, ay), (arx, ary), (bx, by), (brx, bry)):
        dist_proj = abs(dx * ux + dy * uy)
        ra_proj = hl * abs(ax * ux + ay * uy) + hw * abs(arx * ux + ary * uy)
        rb_proj = hl * abs(bx * ux + by * uy) + hw * abs(brx * ux + bry * uy)
        if dist_proj >= (ra_proj + rb_proj):
            return False
    return True