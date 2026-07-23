



"""
ASCENT - Rocket Design and Launch Simulator
"""

import json


import math
from dataclasses import dataclass

import pygame

PHYS_DT = 0.02          # fixed physics step (s)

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
        self.turn_start = 500.0
        self.turn_end = 45000.0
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

        if state["closed"] and state["periapsis"] >= 140000.0:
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


#drop a mass from 200 km with no thrust and no air, the specific orbital
#energy should not move
def _energy_test():
    vehicle = Vehicle(build_presets()[0])
    vehicle.pos = pygame.math.Vector2(0.0, R_EARTH + 200000.0)
    vehicle.vel = pygame.math.Vector2(7784.0, 0.0)
    vehicle.on_pad = False
    for stage in vehicle.stages:
        stage.fuel = 0.0
    start = orbital_state(vehicle.pos, vehicle.vel)["energy"]
    for _ in range(3000):
        vehicle.step(PHYS_DT, lambda text: None)
    end = orbital_state(vehicle.pos, vehicle.vel)["energy"]
    print("energy drift over 60 s: %.6f %%"
          % (abs(end - start) / abs(start) * 100.0))


if __name__ == "__main__":
    _atmosphere_check()
    _energy_test()
