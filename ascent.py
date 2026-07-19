



"""
ASCENT - Rocket Design and Launch Simulator
"""


import math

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