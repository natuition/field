"""Same zone construction as navigation.GPSComputing, without its dependencies."""
import math

METRES_PER_DEGREE = 111195.10117748393


def destination(point, azimuth, metres):
    lat = point[0] + metres * math.cos(math.radians(azimuth)) / METRES_PER_DEGREE
    lon = point[1] + metres * math.sin(math.radians(azimuth)) / (
        METRES_PER_DEGREE * math.cos(math.radians(point[0])))
    return [lat, lon]


def _offset(start, end):
    north = (end[0] - start[0]) * METRES_PER_DEGREE
    east = (end[1] - start[1]) * METRES_PER_DEGREE * math.cos(math.radians(start[0]))
    return north, east


def azimuth(start, end):
    north, east = _offset(start, end)
    return math.degrees(math.atan2(east, north)) % 360


def distance(start, end):
    return math.hypot(*_offset(start, end))


def zone(point_a, point_b, length):
    """Corners in the order of CreateFieldState: B, C, D, A."""
    width = distance(point_a, point_b)
    point_c = destination(point_b, azimuth(point_b, point_a) - 90, length)
    point_d = destination(point_c, azimuth(point_c, point_b) - 90, width)
    return [point_b, point_c, point_d, point_a]


def spiral(corners, interval=2.0):
    """Points of an inward spiral, enough to look like a working robot."""
    b, c, d, a = corners
    across, along = azimuth(a, b), azimuth(b, c)
    width, length = distance(a, b), distance(b, c)
    path, inset = [], 0.0
    while width - 2 * inset > 1 and length - 2 * inset > 1:
        start = destination(destination(a, across, inset), along, inset)
        right = destination(start, across, width - 2 * inset)
        far = destination(right, along, length - 2 * inset)
        left = destination(start, along, length - 2 * inset)
        path += [start, right, far, left]
        inset += interval
    return path
