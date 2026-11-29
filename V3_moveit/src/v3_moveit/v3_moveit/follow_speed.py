"""Session limits for continuous JAKA S5 teleoperation. Speeds at the UI are mm/s."""
import math


# S series hardware manual V09, table 5-1 (S5). The left endpoint is the
# existing V3 profile. The intermediate settings interpolate both limits.
MIN_TCP_MM_S = 100
MAX_TCP_MM_S = 3000


def validate_follow_speed(mm_s):
    if type(mm_s) is not int or not MIN_TCP_MM_S <= mm_s <= MAX_TCP_MM_S:
        raise ValueError(f'跟随速度须为 {MIN_TCP_MM_S}–{MAX_TCP_MM_S} mm/s 的整数')
    return mm_s


def joint_speed_limits(mm_s):
    """Return v/a/j in radians. A/J are software ramp limits, not S5 ratings."""
    fraction = (validate_follow_speed(mm_s) - MIN_TCP_MM_S) / (MAX_TCP_MM_S - MIN_TCP_MM_S)
    # Upper A/J use JAKA's published joint S-curve filter defaults (180/720).
    # Native Guard independently checks the same contract before motion.
    return (math.radians(10 + 170 * fraction),
            math.radians(40 + 140 * fraction),
            math.radians(160 + 560 * fraction))
