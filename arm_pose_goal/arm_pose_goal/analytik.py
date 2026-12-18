"""
analytik.py

Analytical IK for the 4-joint arm chain (base, shoulder/biceps, elbow/forearm,
wrist/palm). Palm is held at a constant -90 deg. Arm operates in the +y half
of the workspace (base_ang = atan2(x, y)).
"""

from numpy import sqrt, deg2rad, arctan2 as atan2, arcsin as asin, arccos as acos, arctan as atan, pi, isnan, clip

BASE_LEN = 0.135
BICEPS_LEN = 0.13
FOREARM_LEN = 0.13
PALM_LEN = 0.09

# Safety margin on max reach: right at the true geometric limit, floating
# point error can push the acos() argument slightly past +-1 and produce
# NaN instead of a valid (if extreme) angle. Backing off a couple percent
# keeps every point we accept safely inside acos's valid domain.
REACH_SAFETY_MARGIN = 0.98


def move_to_xyz(x, y, z):
    """
    Returns (base_ang, biceps_ang, forearm_ang, palm_ang) in radians,
    or None if the point is unreachable / too close.
    """
    reach_of_hand = sqrt((BICEPS_LEN + FOREARM_LEN) ** 2 + PALM_LEN ** 2) * REACH_SAFETY_MARGIN

    z_rel = z - BASE_LEN
    dist_sqr = x ** 2 + y ** 2 + z_rel ** 2
    dist = sqrt(dist_sqr)

    palm_ang = deg2rad(90)
    base_ang = atan2(x, -y)

    # Physical base servo only covers +-90 deg (180 deg total range), but
    # atan2 can return anywhere in +-180 deg. Treat anything outside the
    # servo's actual range as unreachable rather than sending an invalid
    # command.
    if base_ang > deg2rad(90) or base_ang < -deg2rad(90):
        return None

    if dist > reach_of_hand or dist == 0:
        return None

    add_ang = asin(z_rel / dist)
    palm_error = atan(PALM_LEN / FOREARM_LEN)

    # Clip acos() arguments into their valid [-1, 1] domain -- guards
    # against floating-point noise pushing a legitimately-reachable point
    # just outside that range and producing NaN instead of a real angle.
    acos_arg_1 = clip(
        ((BICEPS_LEN ** 2) + dist_sqr - (FOREARM_LEN ** 2)) / (2 * FOREARM_LEN * dist), -1.0, 1.0
    )
    acos_arg_2 = clip(
        ((BICEPS_LEN ** 2) + (FOREARM_LEN ** 2) - dist_sqr) / (2 * BICEPS_LEN * FOREARM_LEN), -1.0, 1.0
    )

    biceps_ang = pi / 2 - (add_ang + acos(acos_arg_1))
    forearm_ang = pi - acos(acos_arg_2) - palm_error

    # Last-resort safety net: never return NaN/inf angles to the caller,
    # regardless of what upstream path produced them.
    for ang in (base_ang, biceps_ang, forearm_ang, palm_ang):
        if isnan(ang):
            return None

    if biceps_ang <= deg2rad(90) or forearm_ang <= deg2rad(90) or base_ang <= deg2rad(180):
        return base_ang, biceps_ang, forearm_ang, palm_ang

    return None
