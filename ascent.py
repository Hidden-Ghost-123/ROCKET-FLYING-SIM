



"""
ASCENT - Rocket Design and Launch Simulator
"""

import json


import math
from dataclasses import dataclass

import pygame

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
PAD_HEIGHT = 3.0                # pad holds us off the dirt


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
        ["eng_meridian", "tank_med", "util_fins"],
        ["eng_pebble", "tank_small", "pay_cubesat", "util_fairing"],
    ]
    presets.append(sparrow)

    harrier = Design("Harrier II")
    harrier.stages = [
        ["eng_meridian", "eng_meridian", "tank_core", "util_fins"],
        ["eng_auriga", "eng_auriga", "tank_med", "util_avionics"],
        ["pay_comsat", "util_fairing"],
    ]
    presets.append(harrier)

    bastion = Design("Bastion Heavy")
    bastion.stages = [
        ["eng_vulcan", "tank_core", "util_fins"],
        ["eng_titan", "tank_med", "util_avionics"],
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


#scratch check against the published ISA numbers, take this out later
def _atmosphere_check():
    published = [
        (0, 288.15, 101325.0),
        (11000, 216.65, 22632.1),
        (20000, 216.65, 5474.9),
        (32000, 228.65, 868.02),
        (47000, 270.65, 110.91),
    ]
    for alt, temp, press in published:
        t, p, d = atmosphere(alt)
        print("%6d m   T %7.2f (%7.2f)   P %10.3f (%10.3f)"
              % (alt, t, temp, p, press))


if __name__ == "__main__":
    _atmosphere_check()
