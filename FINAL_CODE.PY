



"""
ASCENT - Rocket Design and Launch Simulator
"""

import asyncio
import json


import math
import os
import random

import sys
from dataclasses import dataclass

import pygame


# the browser build runs the same file, it just can't touch a real disk
ON_WEB = sys.platform in ("emscripten", "wasi")


SCREEN_W = 1280
SCREEN_H = 760
FPS = 60

PHYS_DT = 0.02          # fixed physics step (s)
MAX_SUBSTEPS = 60       # keeps time warp from stalling a frame

SAVE_FILE = "ascent_save.json"

#earth, near enough
G0 = 9.80665                    #  m/s^2
MU = 3.986004418e14             #grav param
R_EARTH = 6371000.0             # mean radius, m
OMEGA_EARTH = 7.2921159e-5      #  spin rate, rad/s
ATMO_TOP = 140000.0             #no more air above this
KARMAN_LINE = 100000.0
P_SEA_LEVEL = 101325.0
R_AIR = 287.053                 # dry air gas constant
GAMMA_AIR = 1.4

# cape-ish latitude so we only get some of earth's spin for free
LAUNCH_LAT_FACTOR = math.cos(math.radians(28.5))

#tuning knobs
BASE_TURN_RATE = 22.0           # deg/s with no aero
STRUCTURAL_Q_LIMIT = 92000.0    # Pa of q before it snaps
TELEMETRY_INTERVAL = 0.25       # seconds between samples
PAD_HEIGHT = 3.0                # pad holds us off the dirt


C_BG = (11, 15, 20)
C_PANEL = (18, 24, 33)
C_PANEL_LIGHT = (27, 35, 47)
C_BORDER = (48, 62, 80)
C_TEXT = (213, 222, 232)
C_DIM = (110, 126, 145)
C_ACCENT = (79, 214, 255)
C_AMBER = (255, 180, 84)
C_GREEN = (111, 211, 111)
C_RED = (255, 92, 92)
C_PURPLE = (177, 143, 255)
C_WHITE = (240, 245, 250)

STAGE_COLORS = [
    (198, 205, 214),
    (150, 168, 188),
    (120, 140, 165),
    (98, 116, 140),
    (80, 96, 118),
]


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def lerp(a, b, t):
    return a + (b - a) * t


def inv_lerp(a, b, value):
    if abs(b - a) < 1e-12:
        return 0.0
    return (value - a) / (b - a)


def wrap_angle(deg):
    """Fold an angle into -180..180."""
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


def safe_normalise(vec):
    if vec.length_squared() < 1e-12:
        return pygame.math.Vector2(0.0, 1.0)
    return vec.normalize()


def fmt_time(seconds):
    if seconds < 0:
        seconds = 0
    hours = int(seconds // 3600)
    minutes = int((seconds % 3600) // 60)
    secs = seconds % 60
    if hours:
        return "%d:%02d:%04.1f" % (hours, minutes, secs)
    return "%02d:%04.1f" % (minutes, secs)


def fmt_distance(metres):
    if abs(metres) >= 1e9:
        return "%.2f Gm" % (metres / 1e9)
    if abs(metres) >= 1000.0:
        return "%.1f km" % (metres / 1000.0)
    return "%.0f m" % metres


def fmt_mass(kg):
    if kg >= 1000.0:
        return "%.1f t" % (kg / 1000.0)
    return "%.0f kg" % kg


def fmt_force(newtons):
    if newtons >= 1e6:
        return "%.2f MN" % (newtons / 1e6)
    if newtons >= 1000.0:
        return "%.0f kN" % (newtons / 1000.0)
    return "%.0f N" % newtons


#alt m, temp K, pressure Pa, lapse K/m
ISA_LAYERS = [
    (0.0, 288.15, 101325.0, -0.0065),
    (11000.0, 216.65, 22632.06, 0.0),
    (20000.0, 216.65, 5474.889, 0.001),
    (32000.0, 228.65, 868.0187, 0.0028),
    (47000.0, 270.65, 110.9063, 0.0),
    (51000.0, 270.65, 66.93887, -0.0028),
    (71000.0, 214.65, 3.956420, -0.002),
    (84852.0, 186.946, 0.373384, 0.0),
]


def atmosphere(altitude):
    """Return (temperature K, pressure Pa, density kg/m^3) for a geopotential
    altitude in metres. Standard atmosphere up to 84.8 km, then an exponential
    tail that fades out at ATMO_TOP."""
    if altitude >= ATMO_TOP:
        return 2.7, 0.0, 0.0
    if altitude < 0.0:
        altitude = 0.0

    if altitude <= 84852.0:
        layer = ISA_LAYERS[0]
        for candidate in ISA_LAYERS:
            if altitude >= candidate[0]:
                layer = candidate
            else:
                break
        base_h, base_t, base_p, lapse = layer
        if abs(lapse) < 1e-9:
            temp = base_t
            press = base_p * math.exp(-G0 * (altitude - base_h) / (R_AIR * base_t))
        else:
            temp = base_t + lapse * (altitude - base_h)
            press = base_p * (temp / base_t) ** (-G0 / (lapse * R_AIR))
    else:
        temp = 186.946
        press = 0.373384 * math.exp(-G0 * (altitude - 84852.0) / (R_AIR * temp))
        #taper to zero so drag doesn't hang around forever
        taper = 1.0 - inv_lerp(84852.0, ATMO_TOP, altitude)
        press *= clamp(taper, 0.0, 1.0)

    density = press / (R_AIR * temp) if temp > 0 else 0.0
    return temp, press, density


def speed_of_sound(temperature):
    return math.sqrt(GAMMA_AIR * R_AIR * max(temperature, 1.0))


#cd vs mach, roughly a slender rocket: low, transonic hump, then calms down
MACH_CD_TABLE = [
    (0.0, 0.28),
    (0.6, 0.30),
    (0.85, 0.42),
    (1.0, 0.62),
    (1.2, 0.58),
    (1.6, 0.46),
    (2.5, 0.36),
    (4.0, 0.30),
    (6.0, 0.27),
    (12.0, 0.25),
]


def drag_coefficient(mach):
    if mach <= MACH_CD_TABLE[0][0]:
        return MACH_CD_TABLE[0][1]
    if mach >= MACH_CD_TABLE[-1][0]:
        return MACH_CD_TABLE[-1][1]
    for i in range(len(MACH_CD_TABLE) - 1):
        m0, c0 = MACH_CD_TABLE[i]
        m1, c1 = MACH_CD_TABLE[i + 1]
        if m0 <= mach <= m1:
            return lerp(c0, c1, inv_lerp(m0, m1, mach))
    return 0.3


@dataclass
class Part:
    key: str
    name: str
    category: str          # engine | tank | payload | utility
    mass: float            #  dry mass, kg
    fuel: float = 0.0      # propellant, kg
    thrust: float = 0.0    # vac thrust, N
    isp_vac: float = 0.0
    isp_sl: float = 0.0
    diameter: float = 3.7
    length: float = 4.0
    drag_mult: float = 1.0
    turn_bonus: float = 0.0
    desc: str = ""

    @property
    def wet_mass(self):
        return self.mass + self.fuel


PART_LIST = [
    Part("eng_vulcan", "VULCAN-1 Booster", "engine", 8400.0,
         thrust=7770000.0, isp_vac=304.0, isp_sl=263.0,
         diameter=5.6, length=5.6,
         desc="Kerolox gas generator monster. Huge thrust, thirsty."),
    Part("eng_meridian", "MERIDIAN-9", "engine", 490.0,
         thrust=934000.0, isp_vac=311.0, isp_sl=282.0,
         diameter=3.7, length=3.1,
         desc="Compact kerolox workhorse. Good all-rounder."),
    Part("eng_titan", "TITAN-X Sustainer", "engine", 3180.0,
         thrust=2280000.0, isp_vac=452.0, isp_sl=366.0,
         diameter=4.2, length=4.3,
         desc="Hydrolox staged combustion. Superb Isp, poor thrust to weight."),
    Part("eng_auriga", "AURIGA-3 Upper", "engine", 300.0,
         thrust=110000.0, isp_vac=451.0, isp_sl=190.0,
         diameter=2.4, length=4.1,
         desc="Vacuum-optimised upper stage engine. Useless in thick air."),
    Part("eng_pebble", "PEBBLE Kick Motor", "engine", 95.0,
         thrust=64000.0, isp_vac=326.0, isp_sl=248.0,
         diameter=1.6, length=1.4,
         desc="Small kick stage for trimming an orbit."),
    Part("eng_castor", "CASTOR-S Solid", "engine", 4100.0, fuel=42000.0,
         thrust=1400000.0, isp_vac=274.0, isp_sl=237.0,
         diameter=3.0, length=17.0,
         desc="Strap-on solid. Fuel is built in and cannot be throttled."),

    Part("tank_small", "TK-100 Tank", "tank", 400.0, fuel=4000.0,
         diameter=2.4, length=3.4, desc="Small kerolox tank."),
    Part("tank_med", "TK-400 Tank", "tank", 1250.0, fuel=18000.0,
         diameter=3.7, length=7.2, desc="Medium kerolox tank."),
    Part("tank_large", "TK-900 Tank", "tank", 3600.0, fuel=62000.0,
         diameter=3.7, length=21.0, desc="Large kerolox tank."),
    Part("tank_core", "TK-2000 Core", "tank", 9200.0, fuel=168000.0,
         diameter=5.6, length=34.0, desc="First stage core tank."),
    Part("tank_hydro", "HY-300 Hydrogen", "tank", 3100.0, fuel=38000.0,
         diameter=4.2, length=18.0,
         desc="Cryogenic hydrolox tank. Light propellant, bulky structure."),

    Part("pay_cubesat", "Cubesat Rack", "payload", 140.0,
         diameter=1.4, length=1.2, desc="Twelve smallsats on a dispenser."),
    Part("pay_probe", "Science Probe", "payload", 720.0,
         diameter=2.0, length=2.6, desc="Deep space probe bus."),
    Part("pay_comsat", "Comsat", "payload", 1450.0,
         diameter=2.8, length=3.4, desc="Geostationary communications bird."),
    Part("pay_crew", "Crew Capsule", "payload", 4300.0,
         diameter=3.9, length=5.2, desc="Four seats. Do try to bring it back."),

    Part("util_fairing", "Nose Fairing", "utility", 320.0,
         diameter=3.9, length=6.0, drag_mult=0.82,
         desc="Aerodynamic nose cone. Cuts drag by about 18 percent."),
    Part("util_fins", "Grid Fins", "utility", 190.0,
         diameter=3.9, length=1.0, turn_bonus=8.0,
         desc="Improves control authority in the lower atmosphere."),
    Part("util_rcs", "RCS Pack", "utility", 160.0,
         diameter=2.2, length=1.0, turn_bonus=6.0,
         desc="Cold gas thrusters. Works where fins do not."),
    Part("util_avionics", "Avionics Ring", "utility", 210.0,
         diameter=3.7, length=0.8, turn_bonus=3.0,
         desc="Flight computer. Slightly steadier steering everywhere."),
]

CATALOGUE = {}
for _part in PART_LIST:
    CATALOGUE[_part.key] = _part

CATEGORIES = ["engine", "tank", "payload", "utility"]
CATEGORY_LABELS = {
    "engine": "ENGINES",
    "tank": "TANKS",
    "payload": "PAYLOAD",
    "utility": "UTILITY",
}


class Design:
    """A rocket on the drawing board. stages[0] is the bottom stage and the
    first one to fire; the last entry in the list sits at the top."""

    def __init__(self, name="Untitled Vehicle"):
        self.name = name
        self.stages = [[]]


    def stage_parts(self, index):
        return [CATALOGUE[k] for k in self.stages[index] if k in CATALOGUE]

    def all_parts(self):
        out = []
        for stage in self.stages:
            for key in stage:
                if key in CATALOGUE:
                    out.append(CATALOGUE[key])
        return out

    def stage_dry_mass(self, index):
        return sum(p.mass for p in self.stage_parts(index))

    def stage_fuel_mass(self, index):
        return sum(p.fuel for p in self.stage_parts(index))

    def stage_wet_mass(self, index):
        return self.stage_dry_mass(index) + self.stage_fuel_mass(index)

    def total_mass(self):
        return sum(self.stage_wet_mass(i) for i in range(len(self.stages)))

    def mass_above(self, index):
        """Everything the given stage has to push, not counting itself."""
        total = 0.0
        for i in range(index + 1, len(self.stages)):
            total += self.stage_wet_mass(i)
        return total

    def stage_engines(self, index):
        return [p for p in self.stage_parts(index) if p.category == "engine"]

    def stage_thrust_vac(self, index):
        return sum(p.thrust for p in self.stage_engines(index))

    def stage_thrust_sl(self, index):
        # sea level thrust just scales by the isp ratio
        total = 0.0
        for eng in self.stage_engines(index):
            if eng.isp_vac > 0:
                total += eng.thrust * (eng.isp_sl / eng.isp_vac)
        return total

    def stage_isp_vac(self, index):
        engines = self.stage_engines(index)
        thrust = sum(e.thrust for e in engines)
        if thrust <= 0:
            return 0.0
        return sum(e.thrust * e.isp_vac for e in engines) / thrust

    def stage_isp_sl(self, index):
        engines = self.stage_engines(index)
        thrust = sum(e.thrust for e in engines)
        if thrust <= 0:
            return 0.0
        return sum(e.thrust * e.isp_sl for e in engines) / thrust

    def stage_delta_v(self, index):
        """Tsiolkovsky, using vacuum Isp. Optimistic for a first stage but it
        is the number everyone quotes."""
        fuel = self.stage_fuel_mass(index)
        isp = self.stage_isp_vac(index)
        if fuel <= 0 or isp <= 0:
            return 0.0
        upper = self.mass_above(index)
        m0 = upper + self.stage_wet_mass(index)
        m1 = upper + self.stage_dry_mass(index)
        if m1 <= 0 or m0 <= m1:
            return 0.0
        return isp * G0 * math.log(m0 / m1)

    def total_delta_v(self):
        return sum(self.stage_delta_v(i) for i in range(len(self.stages)))

    def liftoff_twr(self):
        mass = self.total_mass()
        if mass <= 0:
            return 0.0
        return self.stage_thrust_sl(0) / (mass * G0)

    def stage_twr_vac(self, index):
        mass = self.mass_above(index) + self.stage_wet_mass(index)
        if mass <= 0:
            return 0.0
        return self.stage_thrust_vac(index) / (mass * G0)

    def max_diameter(self):
        parts = self.all_parts()
        if not parts:
            return 3.7
        return max(p.diameter for p in parts)

    def frontal_area(self):
        radius = self.max_diameter() * 0.5
        return math.pi * radius * radius

    def drag_multiplier(self):
        mult = 1.0
        for part in self.all_parts():
            mult *= part.drag_mult
        return mult

    def turn_bonus(self):
        return sum(p.turn_bonus for p in self.all_parts())

    def total_length(self):
        length = 0.0
        for stage in self.stages:
            for key in stage:
                if key in CATALOGUE:
                    length += CATALOGUE[key].length
        return max(length, 1.0)

    def payload_mass(self):
        return sum(p.mass for p in self.all_parts() if p.category == "payload")


    def problems(self):
        """Return a list of human readable reasons this thing will not fly."""
        issues = []
        if not self.all_parts():
            issues.append("The vehicle is empty.")
            return issues
        if self.stage_thrust_sl(0) <= 0:
            issues.append("First stage has no engine.")
        if self.liftoff_twr() < 1.0:
            issues.append("Liftoff TWR below 1.0 - it will sit on the pad.")
        for i in range(len(self.stages)):
            if not self.stages[i]:
                issues.append("Stage %d is empty." % (i + 1))
                continue
            if self.stage_engines(i) and self.stage_fuel_mass(i) <= 0:
                issues.append("Stage %d has engines but no propellant." % (i + 1))
            if not self.stage_engines(i) and self.stage_fuel_mass(i) > 0:
                issues.append("Stage %d carries fuel it cannot burn." % (i + 1))
        return issues

    def is_flyable(self):
        return not self.problems()


    def add_part(self, stage_index, key):
        if key in CATALOGUE and 0 <= stage_index < len(self.stages):
            self.stages[stage_index].append(key)

    def remove_last(self, stage_index):
        if 0 <= stage_index < len(self.stages) and self.stages[stage_index]:
            self.stages[stage_index].pop()

    def add_stage(self):
        self.stages.append([])

    def remove_stage(self, index):
        if len(self.stages) > 1 and 0 <= index < len(self.stages):
            self.stages.pop(index)

    def clear(self):
        self.stages = [[]]


    def to_dict(self):
        return {"name": self.name, "stages": [list(s) for s in self.stages]}

    @staticmethod
    def from_dict(data):
        design = Design(data.get("name", "Unnamed"))
        stages = data.get("stages") or [[]]
        design.stages = [list(s) for s in stages]
        if not design.stages:
            design.stages = [[]]
        return design

    def copy(self):
        return Design.from_dict(self.to_dict())


# a couple of rockets so there's something to fly right away
def build_presets():
    presets = []

    sparrow = Design("Sparrow LV")
    sparrow.stages = [
        ["eng_meridian", "tank_large", "util_fins"],
        ["eng_pebble", "tank_small", "pay_cubesat", "util_fairing"],
    ]
    presets.append(sparrow)

    harrier = Design("Harrier II")
    harrier.stages = [
        ["eng_meridian", "eng_meridian", "eng_meridian", "tank_core", "util_fins"],
        ["eng_auriga", "eng_auriga", "tank_med", "util_avionics"],
        ["pay_comsat", "util_fairing"],
    ]
    presets.append(harrier)

    bastion = Design("Bastion Heavy")
    bastion.stages = [
        ["eng_vulcan", "tank_core", "tank_core", "util_fins"],
        ["eng_titan", "tank_hydro", "util_avionics"],
        ["eng_auriga", "tank_small", "pay_crew", "util_fairing", "util_rcs"],
    ]
    presets.append(bastion)

    return presets


def gravity_accel(pos):
    r_sq = pos.length_squared()
    if r_sq < 1.0:
        return pygame.math.Vector2(0.0, 0.0)
    r = math.sqrt(r_sq)
    return pos * (-MU / (r_sq * r))


def east_unit(pos):
    """Unit vector pointing 'east' along the surface below the given point.
    The planet spins in this direction, so it is also the free launch boost."""
    east = pygame.math.Vector2(pos.y, -pos.x)
    return safe_normalise(east)


def atmosphere_velocity(pos):
    """Velocity of the air at a point, because the atmosphere rotates with the
    planet. Forgetting this makes drag wrong by about 400 m/s at the pad."""
    r = pos.length()
    return east_unit(pos) * (OMEGA_EARTH * r * LAUNCH_LAT_FACTOR)


def orbital_state(pos, vel):
    """Classic two body elements from a position and velocity vector."""
    r = pos.length()
    v = vel.length()
    if r < 1.0:
        r = 1.0
    energy = 0.5 * v * v - MU / r
    ang_mom = pos.x * vel.y - pos.y * vel.x

    ecc_vec = (pos * (v * v - MU / r) - vel * pos.dot(vel)) / MU
    ecc = ecc_vec.length()

    result = {
        "energy": energy,
        "h": ang_mom,
        "e": ecc,
        "ecc_vec": ecc_vec,
        "r": r,
        "v": v,
    }

    if energy < -1e-6:
        sma = -MU / (2.0 * energy)
        result["a"] = sma
        result["apoapsis"] = sma * (1.0 + ecc) - R_EARTH
        result["periapsis"] = sma * (1.0 - ecc) - R_EARTH
        result["period"] = 2.0 * math.pi * math.sqrt(abs(sma) ** 3 / MU)
        result["closed"] = True
    else:
        sma = -MU / (2.0 * energy) if abs(energy) > 1e-9 else -1e12
        result["a"] = sma
        result["apoapsis"] = float("inf")
        result["periapsis"] = sma * (1.0 - ecc) - R_EARTH
        result["period"] = float("inf")
        result["closed"] = False

    return result


def time_to_apoapsis(pos, vel):
    """Seconds until we next reach apoapsis, or None if the orbit is open."""
    state = orbital_state(pos, vel)
    if not state["closed"]:
        return None
    ecc = state["e"]
    sma = state["a"]
    if ecc < 1e-6 or sma <= 0:
        return None

    r = state["r"]
    cos_nu = clamp(state["ecc_vec"].dot(pos) / (ecc * r), -1.0, 1.0)
    true_anom = math.acos(cos_nu)
    if pos.dot(vel) < 0:
        true_anom = 2.0 * math.pi - true_anom

    ecc_anom = 2.0 * math.atan2(
        math.sqrt(max(1.0 - ecc, 0.0)) * math.sin(true_anom * 0.5),
        math.sqrt(max(1.0 + ecc, 0.0)) * math.cos(true_anom * 0.5),
    )
    mean_anom = ecc_anom - ecc * math.sin(ecc_anom)
    mean_anom = mean_anom % (2.0 * math.pi)

    mean_motion = math.sqrt(MU / (sma ** 3))
    remaining = (math.pi - mean_anom) / mean_motion
    if remaining < 0:
        remaining += 2.0 * math.pi / mean_motion
    return remaining


def circularisation_dv(pos, vel):
    """Delta-v needed at apoapsis to raise periapsis to match it."""
    state = orbital_state(pos, vel)
    if not state["closed"]:
        return 0.0
    r_apo = state["a"] * (1.0 + state["e"])
    if r_apo <= 0:
        return 0.0
    v_apo = math.sqrt(max(MU * (2.0 / r_apo - 1.0 / state["a"]), 0.0))
    v_circ = math.sqrt(MU / r_apo)
    return max(v_circ - v_apo, 0.0)


def terrain_height(angle):
    """Deterministic hills so the ground is not a perfectly smooth arc.
    Flattened near the launch site because we did pour concrete there."""
    hills = (
        420.0 * math.sin(angle * 137.0)
        + 260.0 * math.sin(angle * 311.0 + 1.7)
        + 130.0 * math.sin(angle * 907.0 + 0.4)
    )
    hills = max(hills, -300.0)
    #pad is dead flat, terrain fades back in over the next third of a degree
    delta = abs(wrap_angle(math.degrees(angle - math.pi * 0.5)))
    if delta < 0.05:
        return 0.0
    if delta < 0.35:
        hills *= inv_lerp(0.05, 0.35, delta)
    return hills


class LiveStage:
    """A stage as it exists during flight, with fuel that drains."""

    def __init__(self, parts):
        self.parts = list(parts)
        self.dry_mass = sum(p.mass for p in parts)
        self.fuel_max = sum(p.fuel for p in parts)
        self.fuel = self.fuel_max

        engines = [p for p in parts if p.category == "engine"]
        self.engine_count = len(engines)
        self.thrust_vac = sum(e.thrust for e in engines)
        if self.thrust_vac > 0:
            self.isp_vac = sum(e.thrust * e.isp_vac for e in engines) / self.thrust_vac
            self.isp_sl = sum(e.thrust * e.isp_sl for e in engines) / self.thrust_vac
        else:
            self.isp_vac = 0.0
            self.isp_sl = 0.0

        if self.isp_vac > 0:
            self.mdot_max = self.thrust_vac / (self.isp_vac * G0)
        else:
            self.mdot_max = 0.0

        # solids can't be throttled or shut off once lit
        self.solid = any(e.key == "eng_castor" for e in engines)
        self.ignited = False

    @property
    def mass(self):
        return self.dry_mass + self.fuel

    @property
    def has_engine(self):
        return self.thrust_vac > 0.0

    def fuel_fraction(self):
        if self.fuel_max <= 0:
            return 0.0
        return self.fuel / self.fuel_max


class Vehicle:
    """Everything that is currently flying."""

    def __init__(self, design):
        self.design = design
        self.stages = [LiveStage(design.stage_parts(i))
                       for i in range(len(design.stages))]
        self.current = 0

        self.area = design.frontal_area()
        self.drag_mult = design.drag_multiplier()
        self.turn_bonus = design.turn_bonus()
        self.length = design.total_length()

        # start at the top of the planet so screen-up is actually up
        launch_angle = math.pi * 0.5
        surface_r = R_EARTH + terrain_height(launch_angle) + PAD_HEIGHT
        self.pos = pygame.math.Vector2(
            math.cos(launch_angle) * surface_r,
            math.sin(launch_angle) * surface_r,
        )
        self.vel = atmosphere_velocity(self.pos)

        self.heading = 90.0        # world deg, 90 = straight up
        self.throttle = 1.0
        self.time = 0.0
        self.on_pad = True
        self.destroyed = False
        self.destroy_reason = ""

        # stuff we keep for the report
        self.max_q = 0.0
        self.max_q_time = 0.0
        self.max_accel = 0.0
        self.max_altitude = 0.0
        self.max_speed = 0.0

        #live readouts, redone every step
        self.altitude = 0.0
        self.speed = 0.0
        self.vertical_speed = 0.0
        self.dynamic_pressure = 0.0
        self.mach = 0.0
        self.current_thrust = 0.0
        self.accel = 0.0
        self.air_density = 0.0


    def active_stage(self):
        if 0 <= self.current < len(self.stages):
            return self.stages[self.current]
        return None

    def total_mass(self):
        return sum(s.mass for s in self.stages[self.current:])

    def stages_left(self):
        return len(self.stages) - self.current

    def remaining_delta_v(self):
        """Recompute the delta-v map with the fuel we actually have left."""
        total = 0.0
        for i in range(self.current, len(self.stages)):
            stage = self.stages[i]
            if stage.fuel <= 0 or stage.isp_vac <= 0:
                continue
            upper = sum(s.mass for s in self.stages[i + 1:])
            m0 = upper + stage.mass
            m1 = upper + stage.dry_mass
            if m1 > 0 and m0 > m1:
                total += stage.isp_vac * G0 * math.log(m0 / m1)
        return total

    def stage_delta_v_left(self):
        stage = self.active_stage()
        if stage is None or stage.fuel <= 0 or stage.isp_vac <= 0:
            return 0.0
        upper = sum(s.mass for s in self.stages[self.current + 1:])
        m0 = upper + stage.mass
        m1 = upper + stage.dry_mass
        if m1 <= 0 or m0 <= m1:
            return 0.0
        return stage.isp_vac * G0 * math.log(m0 / m1)

    def up_vector(self):
        return safe_normalise(self.pos)

    def heading_vector(self):
        rad = math.radians(self.heading)
        return pygame.math.Vector2(math.cos(rad), math.sin(rad))

    def pitch_above_horizon(self):
        """0 = flat along the horizon, 90 = straight up."""
        up = self.up_vector()
        head = self.heading_vector()
        return math.degrees(math.asin(clamp(up.dot(head), -1.0, 1.0)))

    def prograde_angle(self):
        if self.vel.length_squared() < 1e-6:
            return self.heading
        return math.degrees(math.atan2(self.vel.y, self.vel.x))

    def surface_velocity(self):
        return self.vel - atmosphere_velocity(self.pos)


    def engine_output(self, pressure):
        """Return (thrust in N, mass flow in kg/s) at the given ambient
        pressure, honouring throttle and remaining propellant."""
        stage = self.active_stage()
        if stage is None or not stage.has_engine or stage.fuel <= 0:
            return 0.0, 0.0

        throttle = 1.0 if stage.solid and stage.ignited else self.throttle
        if throttle <= 0.0:
            return 0.0, 0.0

        ratio = clamp(pressure / P_SEA_LEVEL, 0.0, 1.0)
        isp = lerp(stage.isp_vac, stage.isp_sl, ratio)
        mdot = stage.mdot_max * throttle
        thrust = mdot * isp * G0
        return thrust, mdot

    def do_staging(self):
        if self.current >= len(self.stages) - 1:
            return False
        self.current += 1
        stage = self.active_stage()
        if stage is not None and stage.solid:
            stage.ignited = True
        return True


    def _derivative(self, pos, vel, thrust_vec, mass):
        """Returns (dPos/dt, dVel/dt) for the RK4 integrator. Thrust and mass
        are held constant across the step, which is fine at 50 Hz."""
        acc = gravity_accel(pos)

        altitude = pos.length() - R_EARTH
        temp, press, rho = atmosphere(altitude)
        if rho > 0.0:
            air_rel = vel - atmosphere_velocity(pos)
            speed = air_rel.length()
            if speed > 0.05:
                mach = speed / speed_of_sound(temp)
                c_d = drag_coefficient(mach) * self.drag_mult
                drag = 0.5 * rho * speed * speed * c_d * self.area
                acc -= air_rel * (drag / (speed * mass))

        acc += thrust_vec / mass
        return vel, acc

    def step(self, dt, log):
        if self.destroyed:
            return

        altitude = self.pos.length() - R_EARTH
        temp, press, rho = atmosphere(altitude)
        thrust, mdot = self.engine_output(press)

        stage = self.active_stage()
        if mdot > 0.0 and stage is not None:
            burn = mdot * dt
            if burn >= stage.fuel:
                #ran dry mid-step, scale thrust by what we actually burned
                if burn > 0:
                    thrust *= stage.fuel / burn
                burn = stage.fuel
                stage.fuel = 0.0
                log("STAGE %d PROPELLANT DEPLETED" % (self.current + 1))
            else:
                stage.fuel -= burn

        mass = max(self.total_mass(), 1.0)
        thrust_vec = self.heading_vector() * thrust
        self.current_thrust = thrust

        #sit on the pad until thrust beats weight
        if self.on_pad:
            weight = mass * MU / (self.pos.length_squared())
            if thrust > weight:
                self.on_pad = False
                log("LIFTOFF")
            else:
                self.vel = atmosphere_velocity(self.pos)
                self._refresh_readouts(dt, 0.0)
                self.time += dt
                return

        pos, vel = self.pos, self.vel
        k1p, k1v = self._derivative(pos, vel, thrust_vec, mass)
        k2p, k2v = self._derivative(pos + k1p * (dt * 0.5),
                                    vel + k1v * (dt * 0.5), thrust_vec, mass)
        k3p, k3v = self._derivative(pos + k2p * (dt * 0.5),
                                    vel + k2v * (dt * 0.5), thrust_vec, mass)
        k4p, k4v = self._derivative(pos + k3p * dt,
                                    vel + k3v * dt, thrust_vec, mass)

        self.pos = pos + (k1p + k2p * 2.0 + k3p * 2.0 + k4p) * (dt / 6.0)
        self.vel = vel + (k1v + k2v * 2.0 + k3v * 2.0 + k4v) * (dt / 6.0)

        self.time += dt
        self._refresh_readouts(dt, thrust / mass)
        self._check_ground(log)
        self._check_structure(log)

    def _refresh_readouts(self, dt, thrust_accel):
        self.altitude = self.pos.length() - R_EARTH
        temp, press, rho = atmosphere(self.altitude)
        self.air_density = rho

        air_rel = self.surface_velocity()
        air_speed = air_rel.length()
        self.speed = self.vel.length()
        self.vertical_speed = self.vel.dot(self.up_vector())
        self.dynamic_pressure = 0.5 * rho * air_speed * air_speed
        self.mach = air_speed / speed_of_sound(temp) if rho > 0 else 0.0
        self.accel = thrust_accel

        if self.dynamic_pressure > self.max_q:
            self.max_q = self.dynamic_pressure
            self.max_q_time = self.time
        self.max_accel = max(self.max_accel, thrust_accel)
        self.max_altitude = max(self.max_altitude, self.altitude)
        self.max_speed = max(self.max_speed, self.speed)

    def _check_ground(self, log):
        if self.vertical_speed > 0.0:
            return
        angle = math.atan2(self.pos.y, self.pos.x)
        ground_r = R_EARTH + terrain_height(angle) + PAD_HEIGHT
        if self.pos.length() >= ground_r - 0.25:
            return

        impact_speed = self.surface_velocity().length()
        if impact_speed > 14.0:
            self.destroyed = True
            self.destroy_reason = "Impacted the surface at %.0f m/s" % impact_speed
            log("VEHICLE LOST - SURFACE IMPACT")
        else:
            self.pos = safe_normalise(self.pos) * ground_r
            self.vel = atmosphere_velocity(self.pos)
            if not self.on_pad:
                log("TOUCHDOWN")
            self.on_pad = True

    def _check_structure(self, log):
        if self.dynamic_pressure > STRUCTURAL_Q_LIMIT:
            self.destroyed = True
            self.destroy_reason = ("Broke up at %.0f kPa dynamic pressure"
                                  % (self.dynamic_pressure / 1000.0))
            log("VEHICLE LOST - STRUCTURAL FAILURE")
            return

        # too much aoa in thick air and it rips apart
        if self.dynamic_pressure > 30000.0:
            air = self.surface_velocity()
            air_angle = math.degrees(math.atan2(air.y, air.x))
            drift = abs(wrap_angle(air_angle - self.heading))
            if drift > 55.0:
                self.destroyed = True
                self.destroy_reason = "Lost control at %.0f degrees angle of attack" % drift
                log("VEHICLE LOST - AERODYNAMIC BREAKUP")


    def control_authority(self):
        base = BASE_TURN_RATE + self.turn_bonus
        return base / (1.0 + self.dynamic_pressure / 25000.0)

    def apply_steering(self, control, dt):
        if self.destroyed:
            return
        if control != 0.0:
            self.heading += control * self.control_authority() * dt

        #  the air pushes us prograde - that's the gravity turn, basically
        #has to be airspeed not orbital speed, or it wobbles on the pad
        air = self.surface_velocity()
        air_speed = air.length()
        if self.dynamic_pressure > 200.0 and air_speed > 40.0:
            target = math.degrees(math.atan2(air.y, air.x))
            diff = wrap_angle(target - self.heading)
            strength = clamp(self.dynamic_pressure / 20000.0, 0.0, 1.0) * 12.0
            self.heading += clamp(diff, -strength * dt, strength * dt)

        self.heading %= 360.0

    def steer_towards(self, target_angle, dt, gain=2.5):
        diff = wrap_angle(target_angle - self.heading)
        rate = self.control_authority()
        step = clamp(diff * gain, -rate, rate) * dt
        if abs(step) > abs(diff):
            step = diff
        self.heading += step
        self.heading %= 360.0


class Telemetry:
    def __init__(self):
        self.rows = []
        self.events = []
        self._next_sample = 0.0

    def event(self, time_s, text):
        self.events.append((time_s, text))

    def maybe_sample(self, vehicle):
        if vehicle.time < self._next_sample:
            return
        self._next_sample = vehicle.time + TELEMETRY_INTERVAL
        self.rows.append({
            "t": vehicle.time,
            "alt": vehicle.altitude,
            "speed": vehicle.speed,
            "vspeed": vehicle.vertical_speed,
            "mass": vehicle.total_mass(),
            "q": vehicle.dynamic_pressure,
            "accel": vehicle.accel,
            "thrust": vehicle.current_thrust,
            "mach": vehicle.mach,
            "pitch": vehicle.pitch_above_horizon(),
        })

    def series(self, key):
        return [row[key] for row in self.rows]

    def export_csv(self, path):
        if not self.rows:
            return False
        keys = ["t", "alt", "speed", "vspeed", "mass", "q", "accel",
                "thrust", "mach", "pitch"]
        try:
            with open(path, "w") as handle:
                handle.write(",".join(keys) + "\n")
                for row in self.rows:
                    handle.write(",".join("%.3f" % row[k] for k in keys) + "\n")
            return True
        except OSError:
            return False


class Autopilot:
    """A basic ascent guidance programme. It flies a gravity turn, throttles
    back through max-Q, coasts to apoapsis and then circularises."""

    OFF = "OFF"
    ASCENT = "ASCENT"
    PROGRADE = "PROGRADE"
    CIRCULARISE = "CIRCULARISE"

    def __init__(self):
        self.mode = self.OFF
        self.target_apoapsis = 200000.0
        self.turn_start = 700.0
        self.turn_end = 58000.0
        self.autostage = True
        self.g_limit = 3.8
        self.status = "disengaged"

    def cycle_mode(self):
        order = [self.OFF, self.ASCENT, self.PROGRADE, self.CIRCULARISE]
        index = order.index(self.mode)
        self.mode = order[(index + 1) % len(order)]

    def adjust_target(self, delta):
        self.target_apoapsis = clamp(self.target_apoapsis + delta,
                                     90000.0, 2000000.0)

    def update(self, vehicle, dt, log):
        if self.mode == self.OFF or vehicle.destroyed:
            self.status = "disengaged"
            return

        if self.autostage:
            stage = vehicle.active_stage()
            if (stage is not None and stage.has_engine and stage.fuel <= 0.0
                    and vehicle.stages_left() > 1 and not vehicle.on_pad):
                if vehicle.do_staging():
                    log("AUTO STAGE %d" % (vehicle.current + 1))

        state = orbital_state(vehicle.pos, vehicle.vel)

        if self.mode == self.ASCENT:
            self._fly_ascent(vehicle, dt, state, log)
        elif self.mode == self.PROGRADE:
            self.status = "holding prograde"
            vehicle.steer_towards(vehicle.prograde_angle(), dt)
        elif self.mode == self.CIRCULARISE:
            self._circularise(vehicle, dt, state, log)

    def _fly_ascent(self, vehicle, dt, state, log):
        """Three phases: straight up off the pad, a gravity turn tied to how
        far along the apoapsis is, then an insertion burn that sits just below
        apoapsis until the periapsis climbs up to meet it."""
        altitude = vehicle.altitude
        apoapsis = state["apoapsis"]

        if state["closed"] and state["periapsis"] >= self.target_apoapsis * 0.92:
            vehicle.throttle = 0.0
            self.mode = self.OFF
            self.status = "orbit achieved"
            log("ORBIT INSERTION COMPLETE")
            return

        holding = False
        if altitude < self.turn_start:
            pitch = 90.0
            self.status = "vertical climb"
        elif apoapsis < self.target_apoapsis:
            progress = clamp(apoapsis / self.target_apoapsis, 0.0, 1.0)
            pitch = 90.0 * (1.0 - math.sqrt(progress))
            self.status = "gravity turn, pitch %.0f" % pitch
        else:
            #  aim ~40s short of apoapsis, pitch up if we're gaining on it, down if not
            holding = True
            remaining = time_to_apoapsis(vehicle.pos, vehicle.vel)
            if remaining is None:
                pitch = 0.0
            else:
                pitch = clamp((40.0 - remaining) * 1.1, -12.0, 25.0)
            self.status = "insertion burn, %.0f km periapsis" % (
                state["periapsis"] / 1000.0)

        #  keep some climb angle while there's still air, levelling off early just
        #wastes speed where drag can reach it
        if altitude < 45000.0:
            pitch = max(pitch, 5.0 + 30.0 * (1.0 - altitude / 45000.0))
        elif vehicle.dynamic_pressure > 4000.0:
            pitch = max(pitch, 0.0)

        up_angle = math.degrees(math.atan2(vehicle.pos.y, vehicle.pos.x))
        target_angle = up_angle - (90.0 - pitch)

        # stay near the airflow so we don't snap it chasing the pitch program
        air = vehicle.surface_velocity()
        if vehicle.dynamic_pressure > 6000.0 and air.length() > 100.0:
            air_angle = math.degrees(math.atan2(air.y, air.x))
            offset = clamp(wrap_angle(target_angle - air_angle), -12.0, 12.0)
            target_angle = air_angle + offset

        vehicle.steer_towards(target_angle, dt)

        # throttle down through max-q, smooth not a hard cut
        q = vehicle.dynamic_pressure
        if q > 24000.0:
            vehicle.throttle = clamp(1.0 - (q - 24000.0) / 26000.0, 0.30, 1.0)
            self.status = "throttling through max-Q"
        else:
            vehicle.throttle = 1.0

        #ease off if apoapsis runs away, pitch alone can't hold it
        if holding and apoapsis > self.target_apoapsis * 1.05:
            excess = (apoapsis - self.target_apoapsis * 1.05) / (
                self.target_apoapsis * 0.18)
            vehicle.throttle = clamp(vehicle.throttle * (1.0 - excess),
                                     0.06, 1.0)

        # don't pull silly g near burnout, the payload won't like it
        if vehicle.accel > self.g_limit * G0:
            trim = (self.g_limit * G0) / vehicle.accel
            vehicle.throttle = clamp(vehicle.throttle * trim, 0.25, 1.0)
            self.status = "acceleration limited"

    def _circularise(self, vehicle, dt, state, log):
        vehicle.steer_towards(vehicle.prograde_angle(), dt)

        if not state["closed"]:
            vehicle.throttle = 0.0
            self.status = "escape trajectory - nothing to circularise"
            return

        if state["periapsis"] >= ATMO_TOP:
            vehicle.throttle = 0.0
            self.mode = self.OFF
            self.status = "orbit achieved"
            log("ORBIT INSERTION COMPLETE")
            return

        needed = circularisation_dv(vehicle.pos, vehicle.vel)
        mass = vehicle.total_mass()
        thrust = vehicle.active_stage().thrust_vac if vehicle.active_stage() else 0.0
        if thrust <= 0:
            vehicle.throttle = 0.0
            self.status = "no engine available"
            return

        burn_time = needed * mass / thrust
        remaining = time_to_apoapsis(vehicle.pos, vehicle.vel)

        #  already dropping back in, no point waiting, just burn
        decaying = vehicle.altitude < ATMO_TOP * 1.2 and vehicle.vertical_speed < 0.0

        if remaining is None or remaining <= burn_time * 0.5 or decaying:
            vehicle.throttle = 1.0
            self.status = "circularisation burn, %.0f m/s to go" % needed
            return

        vehicle.throttle = 0.0
        self.status = "coasting, burn in %.0f s" % (remaining - burn_time * 0.5)


OBJECTIVES = [
    ("first_flight", "First Flight", "Get a vehicle off the pad."),
    ("karman", "Karman Line", "Reach 100 km altitude."),
    ("orbit", "Orbital Insertion", "Periapsis above 140 km."),
    ("high_orbit", "High Orbit", "Apoapsis above 1000 km."),
    ("crewed", "Crew Aboard", "Put a crew capsule into a stable orbit."),
    ("escape", "Escape Velocity", "Leave a closed orbit entirely."),
    ("clean", "Flown Clean", "Reach orbit with over 800 m/s still in the tanks."),
    ("gentle", "Gentle Ride", "Reach orbit without ever exceeding 4 g."),
]

OBJECTIVE_LOOKUP = {}
for _key, _title, _desc in OBJECTIVES:
    OBJECTIVE_LOOKUP[_key] = (_title, _desc)


class GameData:
    """Saved designs, records and completed objectives."""

    def __init__(self):
        self.designs = []
        self.completed = set()
        self.records = {
            "max_altitude": 0.0,
            "max_speed": 0.0,
            "flights": 0,
            "orbits": 0,
        }

    def load(self):
        if not os.path.exists(SAVE_FILE):
            return
        try:
            with open(SAVE_FILE, "r") as handle:
                data = json.load(handle)
        except (OSError, ValueError):
            print("Could not read %s, starting fresh." % SAVE_FILE)
            return

        self.designs = [Design.from_dict(d) for d in data.get("designs", [])]
        self.completed = set(data.get("completed", []))
        stored = data.get("records", {})
        for key in self.records:
            if key in stored:
                self.records[key] = stored[key]

    def save(self):
        data = {
            "designs": [d.to_dict() for d in self.designs],
            "completed": sorted(self.completed),
            "records": self.records,
        }
        try:
            with open(SAVE_FILE, "w") as handle:
                json.dump(data, handle, indent=2)
        except OSError as err:
            print("Could not write save file: %s" % err)

    def store_design(self, design):
        for i, existing in enumerate(self.designs):
            if existing.name == design.name:
                self.designs[i] = design.copy()
                self.save()
                return
        self.designs.append(design.copy())
        self.save()

    def note_flight(self, vehicle, achieved):
        self.records["flights"] += 1
        self.records["max_altitude"] = max(self.records["max_altitude"],
                                           vehicle.max_altitude)
        self.records["max_speed"] = max(self.records["max_speed"],
                                        vehicle.max_speed)
        if "orbit" in achieved:
            self.records["orbits"] += 1
        self.completed |= set(achieved)
        self.save()


def evaluate_objectives(vehicle):
    """Work out which objectives this flight satisfied."""
    done = set()
    if not vehicle.on_pad or vehicle.max_altitude > 50.0:
        done.add("first_flight")
    if vehicle.max_altitude >= KARMAN_LINE:
        done.add("karman")

    state = orbital_state(vehicle.pos, vehicle.vel)
    in_orbit = state["closed"] and state["periapsis"] >= ATMO_TOP and not vehicle.destroyed

    if in_orbit:
        done.add("orbit")
        if state["apoapsis"] >= 1000000.0:
            done.add("high_orbit")
        if any(p.key == "pay_crew" for p in vehicle.design.all_parts()):
            done.add("crewed")
        if vehicle.remaining_delta_v() > 800.0:
            done.add("clean")
        if vehicle.max_accel < 4.0 * G0:
            done.add("gentle")
    if not state["closed"] and vehicle.altitude > ATMO_TOP and not vehicle.destroyed:
        done.add("escape")
    return done


FONTS = {}


def init_fonts():
    """Try for a monospaced system font, fall back to the bundled default."""
    candidates = "consolas,dejavusansmono,liberationmono,couriernew,monospace"
    try:
        FONTS["tiny"] = pygame.font.SysFont(candidates, 12)
        FONTS["small"] = pygame.font.SysFont(candidates, 14)
        FONTS["body"] = pygame.font.SysFont(candidates, 16)
        FONTS["big"] = pygame.font.SysFont(candidates, 22, bold=True)
        FONTS["huge"] = pygame.font.SysFont(candidates, 40, bold=True)
    except Exception:
        FONTS["tiny"] = pygame.font.Font(None, 14)
        FONTS["small"] = pygame.font.Font(None, 16)
        FONTS["body"] = pygame.font.Font(None, 18)
        FONTS["big"] = pygame.font.Font(None, 26)
        FONTS["huge"] = pygame.font.Font(None, 46)


def draw_text(surface, text, pos, font="body", color=C_TEXT, align="left"):
    image = FONTS[font].render(str(text), True, color)
    rect = image.get_rect()
    if align == "left":
        rect.topleft = pos
    elif align == "right":
        rect.topright = pos
    elif align == "center":
        rect.midtop = pos
    surface.blit(image, rect)
    return rect


def draw_panel(surface, rect, title=None, fill=C_PANEL):
    pygame.draw.rect(surface, fill, rect, border_radius=4)
    pygame.draw.rect(surface, C_BORDER, rect, 1, border_radius=4)
    if title:
        draw_text(surface, title, (rect.x + 10, rect.y + 7), "small", C_DIM)


def draw_bar(surface, rect, fraction, color, background=(30, 38, 50)):
    pygame.draw.rect(surface, background, rect)
    width = int(rect.width * clamp(fraction, 0.0, 1.0))
    if width > 0:
        pygame.draw.rect(surface, color, (rect.x, rect.y, width, rect.height))
    pygame.draw.rect(surface, C_BORDER, rect, 1)


def draw_readout(surface, x, y, label, value, color=C_TEXT, width=230):
    draw_text(surface, label, (x, y), "small", C_DIM)
    draw_text(surface, value, (x + width, y), "small", color, align="right")


class Button:
    def __init__(self, rect, label, action, hotkey=None, tone=C_ACCENT):
        self.rect = pygame.Rect(rect)
        self.label = label
        self.action = action
        self.hotkey = hotkey
        self.tone = tone
        self.enabled = True
        self.hovered = False

    def handle(self, event):
        if not self.enabled:
            return False
        if event.type == pygame.MOUSEMOTION:
            self.hovered = self.rect.collidepoint(event.pos)
        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self.rect.collidepoint(event.pos):
                self.action()
                return True
        elif event.type == pygame.KEYDOWN and self.hotkey is not None:
            if event.key == self.hotkey:
                self.action()
                return True
        return False

    def draw(self, surface):
        if not self.enabled:
            body, edge, text_col = (20, 26, 34), (40, 50, 62), (80, 92, 108)
        elif self.hovered:
            body, edge, text_col = (34, 46, 62), self.tone, C_WHITE
        else:
            body, edge, text_col = C_PANEL_LIGHT, C_BORDER, C_TEXT
        pygame.draw.rect(surface, body, self.rect, border_radius=3)
        pygame.draw.rect(surface, edge, self.rect, 1, border_radius=3)
        image = FONTS["small"].render(self.label, True, text_col)
        surface.blit(image, image.get_rect(center=self.rect.center))


class StarField:
    """A fixed backdrop of stars with a hint of parallax."""

    def __init__(self, count=260):
        rng = random.Random(20240117)
        self.stars = []
        for _ in range(count):
            self.stars.append((
                rng.uniform(0, SCREEN_W),
                rng.uniform(0, SCREEN_H),
                rng.choice([1, 1, 1, 2]),
                rng.randint(90, 255),
            ))

    def draw(self, surface, alpha, offset=(0.0, 0.0)):
        if alpha <= 0.01:
            return
        for x, y, size, brightness in self.stars:
            sx = (x + offset[0]) % SCREEN_W
            sy = (y + offset[1]) % SCREEN_H
            level = int(brightness * alpha)
            colour = (level, level, min(255, int(level * 1.05)))
            if size == 1:
                surface.set_at((int(sx), int(sy)), colour)
            else:
                pygame.draw.circle(surface, colour, (int(sx), int(sy)), size)


def sky_colour(altitude):
    """Blend from daylight blue to black as the air thins out."""
    t = clamp(altitude / 85000.0, 0.0, 1.0)
    t = t ** 0.55
    low = (96, 152, 205)
    high = C_BG
    return (int(lerp(low[0], high[0], t)),
            int(lerp(low[1], high[1], t)),
            int(lerp(low[2], high[2], t)))


class Scene:
    def __init__(self, app):
        self.app = app
        self.buttons = []

    def handle(self, event):
        for button in self.buttons:
            if button.handle(event):
                return

    def update(self, dt):
        pass

    def draw(self, surface):
        pass


class App:
    def __init__(self):
        pygame.init()
        pygame.display.set_caption("ASCENT - Rocket Design and Launch Simulator")
        self.screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
        self.clock = pygame.time.Clock()
        init_fonts()

        self.data = GameData()
        self.data.load()
        self.presets = build_presets()
        self.design = self.presets[1].copy()
        self.stars = StarField()
        self.running = True
        self.scene = MenuScene(self)

    def set_scene(self, scene):
        self.scene = scene

    async def run(self):
        while self.running:
            dt = self.clock.tick(FPS) / 1000.0
            dt = min(dt, 0.1)
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.running = False
                else:
                    self.scene.handle(event)
            self.scene.update(dt)
            self.scene.draw(self.screen)
            pygame.display.flip()
            # hands the frame back to the browser, no-op on desktop
            await asyncio.sleep(0)
        self.data.save()
        pygame.quit()


class MenuScene(Scene):
    def __init__(self, app):
        Scene.__init__(self, app)
        self.time = 0.0
        left = 90
        top = 300
        self.buttons = [
            Button((left, top, 260, 40), "ASSEMBLY BAY",
                   lambda: app.set_scene(VABScene(app)), pygame.K_b),
            Button((left, top + 50, 260, 40), "QUICK LAUNCH",
                   self.quick_launch, pygame.K_l),
            Button((left, top + 100, 260, 40), "QUIT", self.quit_game,
                   pygame.K_ESCAPE, tone=C_RED),
        ]

    def quick_launch(self):
        design = self.app.design
        if design.is_flyable():
            self.app.set_scene(FlightScene(self.app, design))
        else:
            self.app.set_scene(VABScene(self.app))

    def quit_game(self):
        self.app.running = False

    def update(self, dt):
        self.time += dt

    def draw(self, surface):
        surface.fill(C_BG)
        self.app.stars.draw(surface, 1.0)

        #slow spinning planet in the corner, just decoration
        centre = (SCREEN_W - 210, SCREEN_H + 190)
        pygame.draw.circle(surface, (24, 46, 70), centre, 470)
        pygame.draw.circle(surface, (34, 66, 98), centre, 470, 2)
        for i in range(7):
            angle = self.time * 0.06 + i * 0.9
            x = centre[0] + math.cos(angle) * 380
            y = centre[1] - abs(math.sin(angle)) * 300
            pygame.draw.circle(surface, (40, 78, 112), (int(x), int(y)), 40 + i * 5)

        draw_text(surface, "ASCENT", (88, 120), "huge", C_ACCENT)
        draw_text(surface, "rocket design and launch simulator",
                  (92, 172), "body", C_DIM)
        draw_text(surface, "Current vehicle: %s" % self.app.design.name,
                  (92, 220), "body", C_TEXT)
        draw_text(surface, "%s  |  %.0f m/s dv  |  TWR %.2f" % (
            fmt_mass(self.app.design.total_mass()),
            self.app.design.total_delta_v(),
            self.app.design.liftoff_twr()), (92, 244), "small", C_AMBER)

        for button in self.buttons:
            button.draw(surface)

        # objectives
        panel = pygame.Rect(430, 120, 400, 500)
        draw_panel(surface, panel, "FLIGHT OBJECTIVES")
        y = panel.y + 34
        for key, title, desc in OBJECTIVES:
            done = key in self.app.data.completed
            colour = C_GREEN if done else C_DIM
            marker = "[x]" if done else "[ ]"
            draw_text(surface, "%s %s" % (marker, title),
                      (panel.x + 14, y), "small", colour)
            draw_text(surface, desc, (panel.x + 24, y + 17), "tiny", (86, 100, 118))
            y += 42

        records = self.app.data.records
        rec_panel = pygame.Rect(430, 636, 400, 96)
        draw_panel(surface, rec_panel, "RECORDS")
        draw_readout(surface, rec_panel.x + 14, rec_panel.y + 32, "Flights flown",
                     str(records["flights"]), C_TEXT, 360)
        draw_readout(surface, rec_panel.x + 14, rec_panel.y + 52, "Highest altitude",
                     fmt_distance(records["max_altitude"]), C_TEXT, 360)
        draw_readout(surface, rec_panel.x + 14, rec_panel.y + 72, "Orbits achieved",
                     str(records["orbits"]), C_TEXT, 360)


class VABScene(Scene):
    LIST_RECT = pygame.Rect(12, 108, 330, SCREEN_H - 172)
    VIEW_RECT = pygame.Rect(354, 64, 576, SCREEN_H - 128)
    INFO_RECT = pygame.Rect(942, 64, 326, SCREEN_H - 128)

    def __init__(self, app):
        Scene.__init__(self, app)
        self.category = "engine"
        self.scroll = 0
        self.selected_stage = 0
        self.hover_part = None
        self.message = ""
        self.message_timer = 0.0
        self.modal = None
        self.rename_buffer = ""

        self.tab_buttons = []
        for i, cat in enumerate(CATEGORIES):
            rect = (12 + i * 83, 70, 79, 30)
            self.tab_buttons.append(
                Button(rect, CATEGORY_LABELS[cat][:7],
                       lambda c=cat: self.set_category(c)))

        self.buttons = [
            Button((SCREEN_W - 132, 12, 120, 30), "LAUNCH >",
                   self.launch, pygame.K_RETURN, tone=C_GREEN),
            Button((SCREEN_W - 262, 12, 120, 30), "SAVE", self.save_design,
                   pygame.K_s),
            Button((SCREEN_W - 392, 12, 120, 30), "LOAD", self.open_load,
                   pygame.K_o),
            Button((SCREEN_W - 522, 12, 120, 30), "RENAME", self.open_rename,
                   pygame.K_n),
            Button((SCREEN_W - 652, 12, 120, 30), "MENU",
                   lambda: app.set_scene(MenuScene(app)), pygame.K_ESCAPE),
        ]
        self.buttons.extend(self.tab_buttons)

        info = self.INFO_RECT
        bottom = info.bottom - 132
        self.buttons.extend([
            Button((info.x + 10, bottom, 100, 28), "+ STAGE", self.add_stage),
            Button((info.x + 118, bottom, 100, 28), "- STAGE", self.drop_stage),
            Button((info.x + 226, bottom, 90, 28), "CLEAR", self.clear_design,
                   tone=C_RED),
            Button((info.x + 10, bottom + 34, 150, 28), "REMOVE PART",
                   self.remove_part, pygame.K_BACKSPACE),
            Button((info.x + 168, bottom + 34, 148, 28), "PRESETS",
                   self.open_presets),
        ])


    def notify(self, text):
        self.message = text
        self.message_timer = 3.0

    def set_category(self, cat):
        self.category = cat
        self.scroll = 0

    def design(self):
        return self.app.design

    def add_stage(self):
        self.design().add_stage()
        self.selected_stage = len(self.design().stages) - 1

    def drop_stage(self):
        self.design().remove_stage(self.selected_stage)
        self.selected_stage = min(self.selected_stage,
                                  len(self.design().stages) - 1)

    def clear_design(self):
        self.design().clear()
        self.selected_stage = 0
        self.notify("Vehicle cleared")

    def remove_part(self):
        self.design().remove_last(self.selected_stage)

    def save_design(self):
        self.app.data.store_design(self.design())
        self.notify("Saved '%s'" % self.design().name)

    def open_load(self):
        self.modal = "load"

    def open_presets(self):
        self.modal = "presets"

    def open_rename(self):
        self.modal = "rename"
        self.rename_buffer = self.design().name

    def launch(self):
        problems = self.design().problems()
        if problems:
            self.notify(problems[0])
            return
        self.app.set_scene(FlightScene(self.app, self.design()))


    def handle(self, event):
        if self.modal:
            self.handle_modal(event)
            return

        if event.type == pygame.MOUSEWHEEL:
            if self.LIST_RECT.collidepoint(pygame.mouse.get_pos()):
                self.scroll = max(0, self.scroll - event.y * 30)
            return

        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if self.LIST_RECT.collidepoint(event.pos):
                part = self.part_at(event.pos)
                if part:
                    self.design().add_part(self.selected_stage, part.key)
                    return
            stage = self.stage_row_at(event.pos)
            if stage is not None:
                self.selected_stage = stage
                return

        if event.type == pygame.MOUSEMOTION:
            self.hover_part = self.part_at(event.pos)

        if event.type == pygame.KEYDOWN:
            if pygame.K_1 <= event.key <= pygame.K_9:
                index = event.key - pygame.K_1
                if index < len(self.design().stages):
                    self.selected_stage = index
                return

        Scene.handle(self, event)

    def handle_modal(self, event):
        if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
            self.modal = None
            return

        if self.modal == "rename":
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_RETURN:
                    if self.rename_buffer.strip():
                        self.design().name = self.rename_buffer.strip()
                    self.modal = None
                elif event.key == pygame.K_BACKSPACE:
                    self.rename_buffer = self.rename_buffer[:-1]
                elif event.unicode and 32 <= ord(event.unicode[0]) < 127:
                    if len(self.rename_buffer) < 28:
                        self.rename_buffer += event.unicode
            return

        if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            for rect, design in self.modal_options():
                if rect.collidepoint(event.pos):
                    self.app.design = design.copy()
                    self.selected_stage = 0
                    self.modal = None
                    self.notify("Loaded '%s'" % design.name)
                    return

    def modal_options(self):
        source = self.app.presets if self.modal == "presets" else self.app.data.designs
        options = []
        for index, design in enumerate(source):
            rect = pygame.Rect(SCREEN_W // 2 - 220, 220 + index * 46, 440, 40)
            options.append((rect, design))
        return options


    def visible_parts(self):
        return [p for p in PART_LIST if p.category == self.category]

    def part_at(self, pos):
        if not self.LIST_RECT.collidepoint(pos):
            return None
        rel_y = pos[1] - self.LIST_RECT.y - 8 + self.scroll
        index = int(rel_y // 58)
        parts = self.visible_parts()
        if 0 <= index < len(parts) and rel_y >= 0:
            return parts[index]
        return None

    def stage_row_at(self, pos):
        for index in range(len(self.design().stages)):
            rect = self.stage_row_rect(index)
            if rect.collidepoint(pos):
                return index
        return None

    def stage_row_rect(self, index):
        return pygame.Rect(self.INFO_RECT.x + 10,
                           self.INFO_RECT.y + 250 + index * 34, 306, 30)

    def update(self, dt):
        if self.message_timer > 0:
            self.message_timer -= dt
            if self.message_timer <= 0:
                self.message = ""


    def draw(self, surface):
        surface.fill(C_BG)
        design = self.design()

        header = pygame.Rect(0, 0, SCREEN_W, 54)
        pygame.draw.rect(surface, C_PANEL, header)
        pygame.draw.line(surface, C_BORDER, (0, 54), (SCREEN_W, 54))
        draw_text(surface, "ASSEMBLY BAY", (14, 8), "big", C_ACCENT)
        draw_text(surface, design.name, (14, 32), "small", C_DIM)

        self.draw_part_list(surface)
        self.draw_rocket_preview(surface)
        self.draw_info_panel(surface)

        for button in self.buttons:
            button.draw(surface)

        if self.message:
            draw_text(surface, self.message, (SCREEN_W // 2, SCREEN_H - 30),
                      "small", C_AMBER, align="center")

        if self.modal:
            self.draw_modal(surface)

    def draw_part_list(self, surface):
        rect = self.LIST_RECT
        draw_panel(surface, rect)
        for i, cat in enumerate(CATEGORIES):
            if cat == self.category:
                highlight = pygame.Rect(12 + i * 83, 70, 79, 30)
                pygame.draw.rect(surface, (34, 52, 70), highlight, border_radius=3)
                pygame.draw.rect(surface, C_ACCENT, highlight, 1, border_radius=3)

        clip = surface.get_clip()
        surface.set_clip(rect)
        y = rect.y + 8 - self.scroll
        for part in self.visible_parts():
            row = pygame.Rect(rect.x + 6, y, rect.width - 12, 52)
            if row.bottom > rect.y and row.y < rect.bottom:
                hovered = row.collidepoint(pygame.mouse.get_pos())
                pygame.draw.rect(surface, (30, 40, 54) if hovered else C_PANEL_LIGHT,
                                 row, border_radius=3)
                pygame.draw.rect(surface, C_ACCENT if hovered else C_BORDER,
                                 row, 1, border_radius=3)
                draw_text(surface, part.name, (row.x + 8, row.y + 5), "small", C_TEXT)
                if part.category == "engine":
                    detail = "%s  Isp %.0f/%.0f s" % (fmt_force(part.thrust),
                                                      part.isp_sl, part.isp_vac)
                elif part.fuel > 0:
                    detail = "%s dry + %s fuel" % (fmt_mass(part.mass),
                                                   fmt_mass(part.fuel))
                else:
                    detail = "%s" % fmt_mass(part.mass)
                draw_text(surface, detail, (row.x + 8, row.y + 24), "tiny", C_DIM)
                if part.fuel > 0 and part.category == "engine":
                    draw_text(surface, "SOLID", (row.right - 8, row.y + 5),
                              "tiny", C_AMBER, align="right")
            y += 58
        surface.set_clip(clip)

        if self.hover_part:
            tip = pygame.Rect(12, SCREEN_H - 58, 330, 46)
            draw_panel(surface, tip, fill=C_PANEL_LIGHT)
            draw_text(surface, self.hover_part.desc, (tip.x + 8, tip.y + 8),
                      "tiny", C_TEXT)
            draw_text(surface, "click to add to selected stage",
                      (tip.x + 8, tip.y + 26), "tiny", C_DIM)

    def draw_rocket_preview(self, surface):
        view = self.VIEW_RECT
        draw_panel(surface, view, "VEHICLE")
        design = self.design()
        parts_present = design.all_parts()
        if not parts_present:
            draw_text(surface, "no parts fitted", (view.centerx, view.centery),
                      "body", C_DIM, align="center")
            return

        total_length = design.total_length()
        scale = min((view.height - 80) / total_length, 9.0)
        h_scale = min(scale * 1.7, (view.width * 0.34) / design.max_diameter())
        centre_x = view.centerx + 20
        y = view.bottom - 34

        for stage_index, stage in enumerate(design.stages):
            colour = STAGE_COLORS[stage_index % len(STAGE_COLORS)]
            stage_bottom = y
            for key in stage:
                part = CATALOGUE.get(key)
                if part is None:
                    continue
                height = max(part.length * scale, 4)
                width = max(part.diameter * h_scale, 8)
                rect = pygame.Rect(int(centre_x - width / 2), int(y - height),
                                   int(width), int(height))
                self.draw_part_shape(surface, rect, part, colour)
                y -= height

            if stage:
                bracket_x = centre_x - (design.max_diameter() * h_scale) / 2 - 26
                selected = stage_index == self.selected_stage
                line_col = C_ACCENT if selected else C_BORDER
                pygame.draw.line(surface, line_col, (bracket_x, y + 2),
                                 (bracket_x, stage_bottom - 2), 2)
                pygame.draw.line(surface, line_col, (bracket_x, y + 2),
                                 (bracket_x + 8, y + 2), 2)
                pygame.draw.line(surface, line_col, (bracket_x, stage_bottom - 2),
                                 (bracket_x + 8, stage_bottom - 2), 2)
                label_y = (y + stage_bottom) / 2 - 8
                draw_text(surface, "S%d" % (stage_index + 1),
                          (bracket_x - 8, label_y), "small",
                          C_ACCENT if selected else C_DIM, align="right")

        draw_text(surface, "height %.1f m" % total_length,
                  (view.x + 12, view.bottom - 26), "tiny", C_DIM)
        draw_text(surface, "selected: stage %d" % (self.selected_stage + 1),
                  (view.right - 12, view.bottom - 26), "tiny", C_ACCENT,
                  align="right")

    def draw_part_shape(self, surface, rect, part, colour):
        if part.category == "engine":
            top_w = rect.width * 0.55
            points = [
                (rect.centerx - top_w / 2, rect.top),
                (rect.centerx + top_w / 2, rect.top),
                (rect.right, rect.bottom),
                (rect.left, rect.bottom),
            ]
            pygame.draw.polygon(surface, (78, 84, 96), points)
            pygame.draw.polygon(surface, (140, 148, 162), points, 1)
        elif part.category == "payload":
            pygame.draw.rect(surface, (108, 132, 168), rect)
            pygame.draw.rect(surface, C_ACCENT, rect, 1)
        elif part.category == "utility" and part.key == "util_fairing":
            points = [(rect.centerx, rect.top),
                      (rect.right, rect.bottom),
                      (rect.left, rect.bottom)]
            pygame.draw.polygon(surface, (196, 202, 212), points)
            pygame.draw.polygon(surface, (120, 130, 145), points, 1)
        elif part.category == "utility":
            pygame.draw.rect(surface, (86, 96, 112), rect)
            pygame.draw.rect(surface, (130, 142, 158), rect, 1)
        else:
            pygame.draw.rect(surface, colour, rect)
            pygame.draw.rect(surface, (60, 70, 84), rect, 1)
            bands = max(int(rect.height / 26), 1)
            for i in range(1, bands):
                band_y = rect.top + (rect.height / bands) * i
                pygame.draw.line(surface, (80, 90, 104),
                                 (rect.left, band_y), (rect.right, band_y))

    def draw_info_panel(self, surface):
        rect = self.INFO_RECT
        draw_panel(surface, rect, "VEHICLE SUMMARY")
        design = self.design()
        x = rect.x + 12
        y = rect.y + 34

        twr = design.liftoff_twr()
        twr_col = C_GREEN if twr >= 1.2 else (C_AMBER if twr >= 1.0 else C_RED)

        draw_readout(surface, x, y, "Total mass", fmt_mass(design.total_mass()),
                     C_TEXT, 296)
        draw_readout(surface, x, y + 20, "Payload",
                     fmt_mass(design.payload_mass()), C_TEXT, 296)
        draw_readout(surface, x, y + 40, "Height",
                     "%.1f m" % design.total_length(), C_TEXT, 296)
        draw_readout(surface, x, y + 60, "Max diameter",
                     "%.1f m" % design.max_diameter(), C_TEXT, 296)
        draw_readout(surface, x, y + 80, "Liftoff TWR", "%.2f" % twr, twr_col, 296)
        draw_readout(surface, x, y + 100, "Total delta-v",
                     "%.0f m/s" % design.total_delta_v(), C_ACCENT, 296)
        draw_readout(surface, x, y + 120, "Needed for orbit", "~9400 m/s",
                     C_DIM, 296)

        bar = pygame.Rect(x, y + 146, 296, 10)
        draw_bar(surface, bar, design.total_delta_v() / 9400.0, C_ACCENT)

        draw_text(surface, "STAGES", (x, y + 168), "small", C_DIM)
        for index in range(len(design.stages)):
            row = self.stage_row_rect(index)
            selected = index == self.selected_stage
            pygame.draw.rect(surface, (32, 44, 60) if selected else C_PANEL_LIGHT,
                             row, border_radius=3)
            pygame.draw.rect(surface, C_ACCENT if selected else C_BORDER,
                             row, 1, border_radius=3)
            draw_text(surface, "S%d" % (index + 1), (row.x + 8, row.y + 7),
                      "small", C_ACCENT if selected else C_TEXT)
            draw_text(surface, "%.0f m/s" % design.stage_delta_v(index),
                      (row.x + 44, row.y + 7), "small", C_TEXT)
            draw_text(surface, "TWR %.2f" % design.stage_twr_vac(index),
                      (row.x + 130, row.y + 7), "small", C_DIM)
            draw_text(surface, "%d parts" % len(design.stages[index]),
                      (row.right - 8, row.y + 7), "small", C_DIM, align="right")

        problems = design.problems()
        py = rect.bottom - 58
        if problems:
            draw_text(surface, problems[0], (x, py), "tiny", C_RED)
            if len(problems) > 1:
                draw_text(surface, "+%d more issue(s)" % (len(problems) - 1),
                          (x, py + 16), "tiny", C_RED)
        else:
            draw_text(surface, "Vehicle cleared for launch.", (x, py),
                      "tiny", C_GREEN)

    def draw_modal(self, surface):
        overlay = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
        overlay.fill((6, 9, 13, 210))
        surface.blit(overlay, (0, 0))

        if self.modal == "rename":
            box = pygame.Rect(SCREEN_W // 2 - 220, 300, 440, 120)
            draw_panel(surface, box, "RENAME VEHICLE")
            field = pygame.Rect(box.x + 20, box.y + 46, 400, 34)
            pygame.draw.rect(surface, (12, 17, 24), field)
            pygame.draw.rect(surface, C_ACCENT, field, 1)
            caret = "_" if int(pygame.time.get_ticks() / 400) % 2 == 0 else " "
            draw_text(surface, self.rename_buffer + caret,
                      (field.x + 8, field.y + 8), "body", C_TEXT)
            draw_text(surface, "enter to confirm, escape to cancel",
                      (box.centerx, box.bottom - 24), "tiny", C_DIM,
                      align="center")
            return

        title = "PRESET VEHICLES" if self.modal == "presets" else "SAVED VEHICLES"
        draw_text(surface, title, (SCREEN_W // 2, 170), "big", C_ACCENT,
                  align="center")
        options = self.modal_options()
        if not options:
            draw_text(surface, "nothing saved yet", (SCREEN_W // 2, 230),
                      "body", C_DIM, align="center")
        for rect, design in options:
            hovered = rect.collidepoint(pygame.mouse.get_pos())
            pygame.draw.rect(surface, (30, 42, 58) if hovered else C_PANEL,
                             rect, border_radius=3)
            pygame.draw.rect(surface, C_ACCENT if hovered else C_BORDER,
                             rect, 1, border_radius=3)
            draw_text(surface, design.name, (rect.x + 12, rect.y + 11),
                      "small", C_TEXT)
            draw_text(surface, "%s  %.0f m/s" % (fmt_mass(design.total_mass()),
                                                 design.total_delta_v()),
                      (rect.right - 12, rect.y + 11), "small", C_DIM,
                      align="right")
        draw_text(surface, "escape to close", (SCREEN_W // 2, SCREEN_H - 80),
                  "tiny", C_DIM, align="center")


V2 = pygame.math.Vector2

WARP_LEVELS = [1, 2, 5, 10, 25, 50]
SAFE_COORD = 60000.0


def clamp_point(point):
    """pygame will happily try to draw at coordinates in the billions and then
    fall over, so everything gets pinned to a sane box first."""
    return (clamp(point[0], -SAFE_COORD, SAFE_COORD),
            clamp(point[1], -SAFE_COORD, SAFE_COORD))


class Particle:
    __slots__ = ("pos", "vel", "life", "max_life", "size")

    def __init__(self, pos, vel, life, size):
        self.pos = V2(pos)
        self.vel = V2(vel)
        self.life = life
        self.max_life = life
        self.size = size


class FlightScene(Scene):
    def __init__(self, app, design):
        Scene.__init__(self, app)
        self.design = design
        self.vehicle = Vehicle(design)
        self.telemetry = Telemetry()
        self.autopilot = Autopilot()

        self.accumulator = 0.0
        self.warp_index = 0
        self.paused = False
        self.map_view = False
        self.show_help = False
        self.particles = []
        self.trail = []
        self.trail_timer = 0.0
        self.recent_events = []
        self.scale = 2.6
        self.end_timer = None

        self.log("FLIGHT READY - %s" % design.name)


    def log(self, text):
        self.telemetry.event(self.vehicle.time, text)
        self.recent_events.append((self.vehicle.time, text))
        if len(self.recent_events) > 6:
            self.recent_events.pop(0)

    def warp(self):
        return WARP_LEVELS[self.warp_index]

    def finish_flight(self):
        achieved = evaluate_objectives(self.vehicle)
        new_ones = achieved - self.app.data.completed
        self.app.data.note_flight(self.vehicle, achieved)
        self.app.set_scene(ReportScene(self.app, self.vehicle, self.telemetry,
                                       achieved, new_ones))


    def handle(self, event):
        if event.type != pygame.KEYDOWN:
            return

        key = event.key
        vehicle = self.vehicle

        if key == pygame.K_ESCAPE:
            self.finish_flight()
        elif key == pygame.K_F1:
            self.show_help = not self.show_help
        elif key == pygame.K_p:
            self.paused = not self.paused
        elif key == pygame.K_SPACE:
            if vehicle.do_staging():
                self.log("STAGE %d SEPARATION" % vehicle.current)
                self.spawn_separation_debris()
            else:
                self.log("NO STAGES REMAINING")
        elif key == pygame.K_m:
            self.map_view = not self.map_view
        elif key == pygame.K_t:
            self.autopilot.cycle_mode()
            self.log("AUTOPILOT: %s" % self.autopilot.mode)
        elif key == pygame.K_z:
            vehicle.throttle = 1.0
        elif key == pygame.K_x:
            vehicle.throttle = 0.0
        elif key == pygame.K_LEFTBRACKET:
            self.autopilot.adjust_target(-25000.0)
        elif key == pygame.K_RIGHTBRACKET:
            self.autopilot.adjust_target(25000.0)
        elif key == pygame.K_COMMA:
            self.warp_index = max(0, self.warp_index - 1)
        elif key == pygame.K_PERIOD:
            self.warp_index = min(len(WARP_LEVELS) - 1, self.warp_index + 1)

    def read_manual_input(self):
        keys = pygame.key.get_pressed()
        control = 0.0
        if keys[pygame.K_a]:
            control += 1.0
        if keys[pygame.K_d]:
            control -= 1.0
        throttle_delta = 0.0
        if keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]:
            throttle_delta += 1.0
        if keys[pygame.K_LCTRL] or keys[pygame.K_RCTRL]:
            throttle_delta -= 1.0
        return control, throttle_delta


    def update(self, dt):
        vehicle = self.vehicle

        if self.end_timer is not None:
            self.end_timer -= dt
            if self.end_timer <= 0:
                self.finish_flight()
            return

        control, throttle_delta = self.read_manual_input()
        if throttle_delta != 0.0 and self.autopilot.mode == Autopilot.OFF:
            vehicle.throttle = clamp(vehicle.throttle + throttle_delta * dt * 0.8,
                                     0.0, 1.0)

        if not self.paused:
            self.accumulator += dt * self.warp()
            steps = 0
            while self.accumulator >= PHYS_DT and steps < MAX_SUBSTEPS:
                self.autopilot.update(vehicle, PHYS_DT, self.log)
                if self.autopilot.mode == Autopilot.OFF:
                    vehicle.apply_steering(control, PHYS_DT)
                else:
                    vehicle.apply_steering(0.0, PHYS_DT)
                vehicle.step(PHYS_DT, self.log)
                self.telemetry.maybe_sample(vehicle)
                self.accumulator -= PHYS_DT
                steps += 1
                if vehicle.destroyed:
                    break
            if steps >= MAX_SUBSTEPS:
                #can't keep up, dump the backlog instead of spiralling
                self.accumulator = 0.0

        self.update_camera(dt)
        self.update_particles(dt)

        self.trail_timer += dt
        if self.trail_timer > 0.4 and not vehicle.on_pad:
            self.trail_timer = 0.0
            self.trail.append(V2(vehicle.pos))
            if len(self.trail) > 600:
                self.trail.pop(0)

        if vehicle.destroyed and self.end_timer is None:
            self.end_timer = 2.5
            self.spawn_explosion()

    def update_camera(self, dt):
        altitude = max(self.vehicle.altitude, 0.0)
        desired = 2.6 * (260.0 / (260.0 + altitude)) ** 0.86
        desired = clamp(desired, 2.0e-6, 3.2)
        # ease toward the target so the zoom doesn't snap
        blend = clamp(dt * 2.2, 0.0, 1.0)
        self.scale = math.exp(lerp(math.log(self.scale), math.log(desired), blend))

    def update_particles(self, dt):
        vehicle = self.vehicle
        alive = []
        for particle in self.particles:
            particle.life -= dt
            if particle.life > 0:
                particle.pos += particle.vel * dt
                particle.vel *= 0.985
                alive.append(particle)
        self.particles = alive

        if self.warp() > 2 or vehicle.destroyed:
            return
        thrust = vehicle.current_thrust
        if thrust <= 0 or self.scale < 0.02:
            return

        heading = vehicle.heading_vector()
        base = vehicle.pos - heading * (vehicle.length * 0.5)
        #  plumes fan out in near vacuum
        spread = lerp(60.0, 320.0, 1.0 - clamp(vehicle.air_density / 1.225, 0.0, 1.0))
        for _ in range(3):
            side = V2(-heading.y, heading.x) * random.uniform(-1.0, 1.0) * spread
            speed = random.uniform(180.0, 420.0)
            vel = -heading * speed + side + vehicle.vel * 0.15
            self.particles.append(Particle(base, vel, random.uniform(0.35, 0.9),
                                           random.uniform(1.2, 3.4)))

    def spawn_separation_debris(self):
        heading = self.vehicle.heading_vector()
        base = self.vehicle.pos - heading * (self.vehicle.length * 0.4)
        for _ in range(24):
            angle = random.uniform(0, math.tau)
            vel = V2(math.cos(angle), math.sin(angle)) * random.uniform(20, 90)
            self.particles.append(Particle(base, vel + self.vehicle.vel * 0.02,
                                           random.uniform(0.6, 1.6),
                                           random.uniform(1.0, 2.2)))

    def spawn_explosion(self):
        for _ in range(90):
            angle = random.uniform(0, math.tau)
            speed = random.uniform(30, 420)
            vel = V2(math.cos(angle), math.sin(angle)) * speed
            self.particles.append(Particle(self.vehicle.pos, vel,
                                           random.uniform(0.6, 2.0),
                                           random.uniform(2.0, 6.0)))


    def map_scale(self):
        state = orbital_state(self.vehicle.pos, self.vehicle.vel)
        far = self.vehicle.pos.length()
        if state["closed"]:
            far = max(far, state["a"] * (1.0 + state["e"]))
        far = max(far, R_EARTH * 1.15)
        return (SCREEN_H * 0.44) / far

    def camera(self):
        if self.map_view:
            return V2(0.0, 0.0), self.map_scale()
        return V2(self.vehicle.pos), self.scale

    def to_screen(self, point, cam, scale):
        dx = (point[0] - cam.x) * scale
        dy = (point[1] - cam.y) * scale
        return clamp_point((SCREEN_W * 0.5 + dx, SCREEN_H * 0.5 - dy))


    def draw(self, surface):
        cam, scale = self.camera()

        if self.map_view:
            surface.fill(C_BG)
            self.app.stars.draw(surface, 1.0)
            self.draw_map(surface, cam, scale)
        else:
            surface.fill(sky_colour(self.vehicle.altitude))
            star_alpha = clamp(inv_lerp(18000.0, 70000.0, self.vehicle.altitude),
                               0.0, 1.0)
            offset = (-self.vehicle.pos.x * 0.00004,
                      self.vehicle.pos.y * 0.00004)
            self.app.stars.draw(surface, star_alpha, offset)
            self.draw_ground(surface, cam, scale)
            self.draw_particles(surface, cam, scale)
            self.draw_vehicle(surface, cam, scale)

        self.draw_hud(surface)
        if self.show_help:
            self.draw_help(surface)
        if self.paused:
            draw_text(surface, "PAUSED", (SCREEN_W // 2, 120), "huge", C_AMBER,
                      align="center")
        if self.vehicle.destroyed:
            draw_text(surface, "VEHICLE LOST", (SCREEN_W // 2, 200), "huge",
                      C_RED, align="center")
            draw_text(surface, self.vehicle.destroy_reason,
                      (SCREEN_W // 2, 248), "body", C_TEXT, align="center")

    def draw_ground(self, surface, cam, scale):
        vehicle = self.vehicle
        centre_angle = math.atan2(vehicle.pos.y, vehicle.pos.x)
        span = clamp((SCREEN_W * 1.6 / scale) / R_EARTH, 1e-7, 1.6)

        samples = 150
        points = []
        for i in range(samples + 1):
            angle = centre_angle - span * 0.5 + span * (i / samples)
            radius = R_EARTH + terrain_height(angle)
            points.append(self.to_screen((math.cos(angle) * radius,
                                          math.sin(angle) * radius), cam, scale))

        #close the polygon through the planet centre so it fills at any zoom
        polygon = points + [self.to_screen((0.0, 0.0), cam, scale)]
        if len(polygon) > 2:
            pygame.draw.polygon(surface, (44, 54, 42), polygon)
            pygame.draw.lines(surface, (92, 112, 84), False, points, 2)

        #only bother drawing the pad when we're zoomed in
        if scale > 0.04:
            pad_angle = math.pi * 0.5
            pad_r = R_EARTH + terrain_height(pad_angle)
            base = self.to_screen((math.cos(pad_angle) * pad_r,
                                   math.sin(pad_angle) * pad_r), cam, scale)
            height = 60.0 * scale
            width = 26.0 * scale
            pad_rect = pygame.Rect(base[0] - width, base[1] - 6, width * 2, 8)
            pygame.draw.rect(surface, (78, 82, 90), pad_rect)
            pygame.draw.line(surface, (110, 116, 126),
                             (base[0] - width, base[1]),
                             (base[0] - width, base[1] - height), 3)
            pygame.draw.line(surface, (110, 116, 126),
                             (base[0] + width, base[1]),
                             (base[0] + width, base[1] - height), 3)

    def draw_particles(self, surface, cam, scale):
        for particle in self.particles:
            fade = clamp(particle.life / particle.max_life, 0.0, 1.0)
            radius = max(int(particle.size * max(scale, 0.02) * 2.2), 1)
            if radius > 40:
                radius = 40
            colour = (int(lerp(90, 255, fade)),
                      int(lerp(40, 200, fade)),
                      int(lerp(30, 90, fade)))
            pos = self.to_screen(particle.pos, cam, scale)
            if -40 < pos[0] < SCREEN_W + 40 and -40 < pos[1] < SCREEN_H + 40:
                pygame.draw.circle(surface, colour, (int(pos[0]), int(pos[1])),
                                   radius)

    def draw_vehicle(self, surface, cam, scale):
        vehicle = self.vehicle
        if vehicle.destroyed:
            return

        heading = vehicle.heading_vector()
        side = V2(-heading.y, heading.x)
        remaining_length = 0.0
        for stage in vehicle.stages[vehicle.current:]:
            for part in stage.parts:
                remaining_length += part.length
        remaining_length = max(remaining_length, 1.0)

        pixel_length = remaining_length * scale
        if pixel_length < 9.0:
            #too small to draw, just stick a marker
            pos = self.to_screen(vehicle.pos, cam, scale)
            tip = (pos[0] + heading.x * 9, pos[1] - heading.y * 9)
            left = (pos[0] - heading.x * 5 - side.x * 4,
                    pos[1] + heading.y * 5 + side.y * 4)
            right = (pos[0] - heading.x * 5 + side.x * 4,
                     pos[1] + heading.y * 5 - side.y * 4)
            pygame.draw.polygon(surface, C_WHITE, [tip, left, right])
            return

        bottom = vehicle.pos - heading * (remaining_length * 0.5)
        offset = 0.0
        for index in range(vehicle.current, len(vehicle.stages)):
            stage = vehicle.stages[index]
            colour = STAGE_COLORS[index % len(STAGE_COLORS)]
            for part in stage.parts:
                length = part.length
                half_w = part.diameter * 0.5
                start = bottom + heading * offset
                end = start + heading * length
                corners = [
                    start + side * half_w,
                    start - side * half_w,
                    end - side * half_w,
                    end + side * half_w,
                ]
                screen_pts = [self.to_screen(c, cam, scale) for c in corners]
                if part.category == "engine":
                    fill = (74, 80, 92)
                elif part.category == "payload":
                    fill = (108, 132, 168)
                else:
                    fill = colour
                pygame.draw.polygon(surface, fill, screen_pts)
                pygame.draw.polygon(surface, (40, 48, 60), screen_pts, 1)
                offset += length

        # exhaust
        if vehicle.current_thrust > 0 and scale > 0.01:
            plume_len = remaining_length * (0.5 + vehicle.throttle * 1.4)
            plume_len *= lerp(1.0, 2.2, 1.0 - clamp(vehicle.air_density / 1.225,
                                                    0.0, 1.0))
            tip = bottom - heading * plume_len
            width = remaining_length * 0.09 + 1.0
            pts = [self.to_screen(bottom + side * width, cam, scale),
                   self.to_screen(bottom - side * width, cam, scale),
                   self.to_screen(tip, cam, scale)]
            pygame.draw.polygon(surface, (255, 190, 90), pts)

    def draw_map(self, surface, cam, scale):
        vehicle = self.vehicle
        centre = self.to_screen((0.0, 0.0), cam, scale)

        planet_r = int(R_EARTH * scale)
        pygame.draw.circle(surface, (30, 54, 78), centre, planet_r)
        pygame.draw.circle(surface, (58, 98, 138), centre, planet_r, 2)
        atmo_r = int((R_EARTH + ATMO_TOP) * scale)
        if atmo_r > planet_r + 1:
            pygame.draw.circle(surface, (48, 78, 112), centre, atmo_r, 1)

        #ground track
        if len(self.trail) > 2:
            pts = [self.to_screen(p, cam, scale) for p in self.trail]
            pygame.draw.lines(surface, (70, 90, 110), False, pts, 1)

        state = orbital_state(vehicle.pos, vehicle.vel)
        path = self.orbit_points(state)
        if len(path) > 2:
            pts = [self.to_screen(p, cam, scale) for p in path]
            colour = C_ACCENT if state["closed"] else C_PURPLE
            pygame.draw.lines(surface, colour, state["closed"], pts, 1)

        if state["closed"] and state["e"] > 1e-6:
            omega = math.atan2(state["ecc_vec"].y, state["ecc_vec"].x)
            r_apo = state["a"] * (1.0 + state["e"])
            r_peri = state["a"] * (1.0 - state["e"])
            apo_pt = self.to_screen((math.cos(omega + math.pi) * r_apo,
                                     math.sin(omega + math.pi) * r_apo),
                                    cam, scale)
            peri_pt = self.to_screen((math.cos(omega) * r_peri,
                                      math.sin(omega) * r_peri), cam, scale)
            pygame.draw.circle(surface, C_AMBER, (int(apo_pt[0]), int(apo_pt[1])), 4, 1)
            draw_text(surface, "Ap", (apo_pt[0] + 8, apo_pt[1] - 8), "tiny", C_AMBER)
            if r_peri > R_EARTH * 0.2:
                pygame.draw.circle(surface, C_GREEN,
                                   (int(peri_pt[0]), int(peri_pt[1])), 4, 1)
                draw_text(surface, "Pe", (peri_pt[0] + 8, peri_pt[1] - 8),
                          "tiny", C_GREEN)

        pos = self.to_screen(vehicle.pos, cam, scale)
        pygame.draw.circle(surface, C_WHITE, (int(pos[0]), int(pos[1])), 4)
        if vehicle.vel.length() > 1:
            direction = safe_normalise(vehicle.vel)
            end = (pos[0] + direction.x * 26, pos[1] - direction.y * 26)
            pygame.draw.line(surface, C_GREEN, pos, end, 1)

    def orbit_points(self, state, samples=220):
        ecc = state["e"]
        sma = state["a"]
        if sma == 0:
            return []
        semi_latus = sma * (1.0 - ecc * ecc)
        if semi_latus <= 0:
            return []
        if ecc > 1e-6:
            omega = math.atan2(state["ecc_vec"].y, state["ecc_vec"].x)
        else:
            omega = 0.0

        points = []
        limit = math.pi
        if ecc >= 1.0:
            #only draw the bit of the hyperbola in front of us
            limit = math.acos(clamp(-1.0 / ecc, -1.0, 1.0)) * 0.92
        for i in range(samples + 1):
            nu = -limit + (2.0 * limit) * (i / samples)
            denom = 1.0 + ecc * math.cos(nu)
            if abs(denom) < 1e-6:
                continue
            radius = semi_latus / denom
            if radius <= 0 or radius > R_EARTH * 60:
                continue
            angle = nu + omega
            points.append((math.cos(angle) * radius, math.sin(angle) * radius))
        return points

    def draw_hud(self, surface):
        vehicle = self.vehicle
        state = orbital_state(vehicle.pos, vehicle.vel)

        # top strip
        strip = pygame.Rect(0, 0, SCREEN_W, 44)
        pygame.draw.rect(surface, (10, 14, 19), strip)
        pygame.draw.line(surface, C_BORDER, (0, 44), (SCREEN_W, 44))
        draw_text(surface, "MET %s" % fmt_time(vehicle.time), (14, 12), "big",
                  C_TEXT)
        draw_text(surface, self.design.name, (SCREEN_W // 2, 6), "small",
                  C_DIM, align="center")
        draw_text(surface, "STAGE %d/%d" % (vehicle.current + 1,
                                            len(vehicle.stages)),
                  (SCREEN_W // 2, 24), "small", C_ACCENT, align="center")
        warp_col = C_AMBER if self.warp() > 1 else C_DIM
        draw_text(surface, "WARP x%d" % self.warp(), (SCREEN_W - 14, 6),
                  "small", warp_col, align="right")
        draw_text(surface, "MAP" if self.map_view else "SURFACE",
                  (SCREEN_W - 14, 24), "small", C_DIM, align="right")

        #  left panel
        left = pygame.Rect(12, 56, 262, 262)
        draw_panel(surface, left, "FLIGHT DATA")
        x = left.x + 12
        y = left.y + 30
        g_load = vehicle.accel / G0
        q_col = C_RED if vehicle.dynamic_pressure > 45000 else C_TEXT

        draw_readout(surface, x, y, "Altitude", fmt_distance(vehicle.altitude),
                     C_ACCENT, 238)
        draw_readout(surface, x, y + 19, "Surface speed",
                     "%.0f m/s" % vehicle.surface_velocity().length(), C_TEXT, 238)
        draw_readout(surface, x, y + 38, "Orbital speed",
                     "%.0f m/s" % vehicle.speed, C_TEXT, 238)
        draw_readout(surface, x, y + 57, "Vertical speed",
                     "%+.0f m/s" % vehicle.vertical_speed, C_TEXT, 238)
        draw_readout(surface, x, y + 76, "Mach", "%.2f" % vehicle.mach, C_TEXT, 238)
        draw_readout(surface, x, y + 95, "Dynamic pressure",
                     "%.1f kPa" % (vehicle.dynamic_pressure / 1000.0), q_col, 238)
        draw_readout(surface, x, y + 114, "Acceleration", "%.2f g" % g_load,
                     C_TEXT, 238)
        draw_readout(surface, x, y + 133, "Mass", fmt_mass(vehicle.total_mass()),
                     C_TEXT, 238)

        draw_text(surface, "THROTTLE", (x, y + 158), "tiny", C_DIM)
        draw_bar(surface, pygame.Rect(x + 76, y + 158, 162, 10),
                 vehicle.throttle, C_AMBER)
        stage = vehicle.active_stage()
        draw_text(surface, "FUEL", (x, y + 176), "tiny", C_DIM)
        draw_bar(surface, pygame.Rect(x + 76, y + 176, 162, 10),
                 stage.fuel_fraction() if stage else 0.0, C_GREEN)
        draw_text(surface, "MAX-Q", (x, y + 194), "tiny", C_DIM)
        draw_bar(surface, pygame.Rect(x + 76, y + 194, 162, 10),
                 vehicle.dynamic_pressure / STRUCTURAL_Q_LIMIT, C_RED)

        # right panel
        right = pygame.Rect(SCREEN_W - 274, 56, 262, 218)
        draw_panel(surface, right, "TRAJECTORY")
        rx = right.x + 12
        ry = right.y + 30

        apo = state["apoapsis"]
        apo_text = "escape" if apo == float("inf") else fmt_distance(apo)
        peri_col = C_GREEN if state["periapsis"] > ATMO_TOP else C_TEXT
        draw_readout(surface, rx, ry, "Apoapsis", apo_text, C_AMBER, 238)
        draw_readout(surface, rx, ry + 19, "Periapsis",
                     fmt_distance(state["periapsis"]), peri_col, 238)
        t_apo = time_to_apoapsis(vehicle.pos, vehicle.vel)
        draw_readout(surface, rx, ry + 38, "Time to apoapsis",
                     fmt_time(t_apo) if t_apo else "--", C_TEXT, 238)
        period = state["period"]
        draw_readout(surface, rx, ry + 57, "Period",
                     fmt_time(period) if period != float("inf") else "--",
                     C_TEXT, 238)
        draw_readout(surface, rx, ry + 76, "Eccentricity", "%.4f" % state["e"],
                     C_TEXT, 238)
        draw_readout(surface, rx, ry + 95, "dv to circularise",
                     "%.0f m/s" % circularisation_dv(vehicle.pos, vehicle.vel),
                     C_TEXT, 238)
        draw_readout(surface, rx, ry + 114, "Stage dv",
                     "%.0f m/s" % vehicle.stage_delta_v_left(), C_ACCENT, 238)
        draw_readout(surface, rx, ry + 133, "Total dv left",
                     "%.0f m/s" % vehicle.remaining_delta_v(), C_ACCENT, 238)

        ap_col = C_GREEN if self.autopilot.mode != Autopilot.OFF else C_DIM
        draw_readout(surface, rx, ry + 155, "Autopilot", self.autopilot.mode,
                     ap_col, 238)
        draw_text(surface, self.autopilot.status, (rx, ry + 174), "tiny", C_DIM)
        if self.autopilot.mode != Autopilot.OFF:
            draw_text(surface, "target Ap %s" % fmt_distance(
                self.autopilot.target_apoapsis), (rx, ry + 189), "tiny", C_AMBER)

        # event log
        log_rect = pygame.Rect(12, SCREEN_H - 132, 380, 120)
        draw_panel(surface, log_rect, "FLIGHT LOG")
        ly = log_rect.y + 28
        for time_s, text in self.recent_events[-5:]:
            draw_text(surface, "T+%s  %s" % (fmt_time(time_s), text),
                      (log_rect.x + 10, ly), "tiny", C_TEXT)
            ly += 16

        self.draw_attitude(surface)
        draw_text(surface, "F1 help", (SCREEN_W - 14, SCREEN_H - 24), "tiny",
                  C_DIM, align="right")

    def draw_attitude(self, surface):
        vehicle = self.vehicle
        centre = (SCREEN_W - 110, SCREEN_H - 110)
        radius = 62
        pygame.draw.circle(surface, (16, 22, 30), centre, radius)
        pygame.draw.circle(surface, C_BORDER, centre, radius, 1)

        up_angle = math.degrees(math.atan2(vehicle.pos.y, vehicle.pos.x))

        def direction_for(world_angle):
            rel = math.radians(wrap_angle(world_angle - up_angle))
            return (-math.sin(rel), -math.cos(rel))

        # horizon line, perpendicular to up
        hx, hy = direction_for(up_angle - 90.0)
        pygame.draw.line(surface, (70, 92, 116),
                         (centre[0] - hx * radius, centre[1] - hy * radius),
                         (centre[0] + hx * radius, centre[1] + hy * radius), 1)

        if vehicle.vel.length() > 5:
            px, py = direction_for(vehicle.prograde_angle())
            marker = (centre[0] + px * radius * 0.78,
                      centre[1] + py * radius * 0.78)
            pygame.draw.circle(surface, C_GREEN,
                               (int(marker[0]), int(marker[1])), 5, 1)

        dx, dy = direction_for(vehicle.heading)
        pygame.draw.line(surface, C_WHITE, centre,
                         (centre[0] + dx * radius * 0.86,
                          centre[1] + dy * radius * 0.86), 2)
        draw_text(surface, "%.0f deg" % vehicle.pitch_above_horizon(),
                  (centre[0], centre[1] + radius + 4), "tiny", C_DIM,
                  align="center")

    def draw_help(self, surface):
        overlay = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
        overlay.fill((6, 9, 13, 225))
        surface.blit(overlay, (0, 0))
        lines = [
            ("SPACE", "separate the current stage"),
            ("A / D", "pitch left / right"),
            ("SHIFT / CTRL", "throttle up / down"),
            ("Z / X", "full throttle / cut engines"),
            ("T", "cycle autopilot: off, ascent, prograde, circularise"),
            ("[ / ]", "lower / raise the autopilot target apoapsis"),
            (", / .", "time warp down / up"),
            ("M", "toggle map view"),
            ("P", "pause"),
            ("F1", "this help"),
            ("ESC", "end the flight and see the report"),
        ]
        draw_text(surface, "FLIGHT CONTROLS", (SCREEN_W // 2, 150), "big",
                  C_ACCENT, align="center")
        y = 210
        for key, description in lines:
            draw_text(surface, key, (SCREEN_W // 2 - 40, y), "body", C_AMBER,
                      align="right")
            draw_text(surface, description, (SCREEN_W // 2 - 10, y), "body",
                      C_TEXT)
            y += 30
        draw_text(surface, "Hint: pitch over gently once you pass 700 m. Let "
                          "the airflow do the turning.",
                  (SCREEN_W // 2, y + 24), "small", C_DIM, align="center")


def draw_plot(surface, rect, xs, ys, colour, title, scale=1.0, unit=""):
    draw_panel(surface, rect, title)
    if len(xs) < 2:
        draw_text(surface, "no data", (rect.centerx, rect.centery), "small",
                  C_DIM, align="center")
        return

    area = pygame.Rect(rect.x + 52, rect.y + 26, rect.width - 66,
                       rect.height - 48)
    x_min, x_max = xs[0], xs[-1]
    y_min = min(0.0, min(ys))
    y_max = max(ys)
    if y_max - y_min < 1e-9:
        y_max = y_min + 1.0

    for i in range(5):
        gy = area.y + area.height * i / 4.0
        pygame.draw.line(surface, (30, 38, 50), (area.x, gy),
                         (area.right, gy))
        value = lerp(y_max, y_min, i / 4.0) * scale
        draw_text(surface, "%.0f" % value, (area.x - 6, gy - 7), "tiny",
                  C_DIM, align="right")

    points = []
    for x_val, y_val in zip(xs, ys):
        px = area.x + area.width * inv_lerp(x_min, x_max, x_val)
        py = area.bottom - area.height * inv_lerp(y_min, y_max, y_val)
        points.append((px, py))
    if len(points) > 1:
        pygame.draw.lines(surface, colour, False, points, 2)

    draw_text(surface, "0 s", (area.x, area.bottom + 6), "tiny", C_DIM)
    draw_text(surface, "%.0f s" % x_max, (area.right, area.bottom + 6), "tiny",
              C_DIM, align="right")
    if unit:
        draw_text(surface, unit, (rect.right - 10, rect.y + 7), "tiny", C_DIM,
                  align="right")


class ReportScene(Scene):
    def __init__(self, app, vehicle, telemetry, achieved, new_objectives):
        Scene.__init__(self, app)
        self.vehicle = vehicle
        self.telemetry = telemetry
        self.achieved = achieved
        self.new_objectives = new_objectives
        self.state = orbital_state(vehicle.pos, vehicle.vel)
        self.export_note = ""

        self.buttons = [
            Button((SCREEN_W - 152, 12, 140, 30), "ASSEMBLY BAY",
                   lambda: app.set_scene(VABScene(app)), pygame.K_b),
            Button((SCREEN_W - 302, 12, 140, 30), "MAIN MENU",
                   lambda: app.set_scene(MenuScene(app)), pygame.K_ESCAPE),
            Button((SCREEN_W - 452, 12, 140, 30), "EXPORT CSV",
                   self.export, pygame.K_e),
        ]

    def export(self):
        name = "telemetry_%d.csv" % int(pygame.time.get_ticks() / 1000)
        if self.telemetry.export_csv(name):
            self.export_note = "Wrote %s (%d rows)" % (name,
                                                       len(self.telemetry.rows))
        else:
            self.export_note = "Export failed"

    def outcome_line(self):
        if self.vehicle.destroyed:
            return "VEHICLE LOST", C_RED
        if self.state["closed"] and self.state["periapsis"] >= ATMO_TOP:
            return "ORBIT ACHIEVED", C_GREEN
        if not self.state["closed"]:
            return "ESCAPE TRAJECTORY", C_PURPLE
        if self.vehicle.max_altitude >= KARMAN_LINE:
            return "SUBORBITAL - CROSSED THE KARMAN LINE", C_AMBER
        return "SUBORBITAL", C_AMBER

    def draw(self, surface):
        surface.fill(C_BG)
        vehicle = self.vehicle

        header = pygame.Rect(0, 0, SCREEN_W, 54)
        pygame.draw.rect(surface, C_PANEL, header)
        pygame.draw.line(surface, C_BORDER, (0, 54), (SCREEN_W, 54))
        draw_text(surface, "FLIGHT REPORT", (14, 8), "big", C_ACCENT)
        text, colour = self.outcome_line()
        draw_text(surface, text, (14, 32), "small", colour)

        summary = pygame.Rect(12, 66, 320, 300)
        draw_panel(surface, summary, "SUMMARY")
        x = summary.x + 12
        y = summary.y + 32
        rows = [
            ("Vehicle", vehicle.design.name),
            ("Flight time", fmt_time(vehicle.time)),
            ("Max altitude", fmt_distance(vehicle.max_altitude)),
            ("Max speed", "%.0f m/s" % vehicle.max_speed),
            ("Max dynamic pressure", "%.1f kPa" % (vehicle.max_q / 1000.0)),
            ("Max-Q at", "T+%s" % fmt_time(vehicle.max_q_time)),
            ("Peak acceleration", "%.2f g" % (vehicle.max_accel / G0)),
            ("Stages used", "%d of %d" % (vehicle.current + 1,
                                          len(vehicle.stages))),
            ("Propellant left",
             "%.0f%%" % (100.0 * vehicle.active_stage().fuel_fraction()
                         if vehicle.active_stage() else 0.0)),
            ("Delta-v remaining", "%.0f m/s" % vehicle.remaining_delta_v()),
            ("Apoapsis", "escape" if self.state["apoapsis"] == float("inf")
             else fmt_distance(self.state["apoapsis"])),
            ("Periapsis", fmt_distance(self.state["periapsis"])),
        ]
        for label, value in rows:
            draw_readout(surface, x, y, label, value, C_TEXT, 296)
            y += 20

        if vehicle.destroyed:
            draw_text(surface, vehicle.destroy_reason, (x, y + 6), "tiny", C_RED)

        #objectives
        obj_rect = pygame.Rect(12, 378, 320, 168)
        draw_panel(surface, obj_rect, "OBJECTIVES THIS FLIGHT")
        oy = obj_rect.y + 32
        if not self.achieved:
            draw_text(surface, "none", (obj_rect.x + 12, oy), "small", C_DIM)
        for key in sorted(self.achieved):
            title = OBJECTIVE_LOOKUP.get(key, (key, ""))[0]
            fresh = key in self.new_objectives
            draw_text(surface, ("* " if fresh else "  ") + title,
                      (obj_rect.x + 12, oy), "small",
                      C_GREEN if fresh else C_DIM)
            oy += 18
        draw_text(surface, "* = newly unlocked", (obj_rect.x + 12,
                                                  obj_rect.bottom - 22),
                  "tiny", C_DIM)

        # event log
        log_rect = pygame.Rect(12, 558, 320, SCREEN_H - 570)
        draw_panel(surface, log_rect, "EVENTS")
        ly = log_rect.y + 30
        for time_s, text in self.telemetry.events[-9:]:
            draw_text(surface, "T+%s %s" % (fmt_time(time_s), text),
                      (log_rect.x + 10, ly), "tiny", C_TEXT)
            ly += 15

        #plots
        times = self.telemetry.series("t")
        plot_w = (SCREEN_W - 372) // 2 - 12
        plot_h = 300
        draw_plot(surface, pygame.Rect(348, 66, plot_w, plot_h), times,
                  self.telemetry.series("alt"), C_ACCENT, "ALTITUDE",
                  0.001, "km")
        draw_plot(surface, pygame.Rect(360 + plot_w, 66, plot_w, plot_h), times,
                  self.telemetry.series("speed"), C_GREEN, "ORBITAL SPEED",
                  1.0, "m/s")
        draw_plot(surface, pygame.Rect(348, 380, plot_w, plot_h), times,
                  self.telemetry.series("q"), C_RED, "DYNAMIC PRESSURE",
                  0.001, "kPa")
        draw_plot(surface, pygame.Rect(360 + plot_w, 380, plot_w, plot_h), times,
                  self.telemetry.series("mass"), C_AMBER, "VEHICLE MASS",
                  0.001, "t")

        if self.export_note:
            draw_text(surface, self.export_note, (348, SCREEN_H - 40), "small",
                      C_AMBER)

        for button in self.buttons:
            button.draw(surface)


async def main():
    app = App()
    await app.run()
    return 0


if __name__ == "__main__":
    asyncio.run(main())
