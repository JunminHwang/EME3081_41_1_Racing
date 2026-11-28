"""Common path geometry, projection and periodic interpolation."""
import csv
import math
import statistics
from bisect import bisect_right
from config import EPS


def clip(value, lo, hi):
    return max(lo, min(hi, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def load_xy(filename):
    points = []
    with open(filename, encoding="utf-8-sig", newline="") as f:
        for line, row in enumerate(csv.reader(f), 1):
            if not row or not any(cell.strip() for cell in row):
                continue
            if len(row) < 2:
                raise ValueError(f"CSV line {line}: expected x,y")
            if not points and row[0].strip().lower() in ("x", "x_m") and row[1].strip().lower() in ("y", "y_m"):
                continue
            points.append((float(row[0]), float(row[1])))
    return tuple(points)


class ReferencePath:
    """Closed polyline with vertex arc length, tangent and signed curvature."""
    def __init__(self, points):
        clean = []
        for x, y in points:
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError("Non-finite path point")
            if not clean or math.dist(clean[-1], (x, y)) > EPS:
                clean.append((x, y))
        if len(clean) > 1 and math.dist(clean[0], clean[-1]) <= EPS:
            clean.pop()
        self.points = tuple(clean)
        self.n = len(clean)
        if self.n < 3:
            raise ValueError("Closed path needs at least three points")
        segments = []
        arc = [0.0]
        for i, (x, y) in enumerate(clean):
            nx, ny = clean[(i + 1) % self.n]
            dx, dy = nx - x, ny - y
            ds = math.hypot(dx, dy)
            segments.append((dx, dy, ds))
            arc.append(arc[-1] + ds)
        self.segments = tuple(segments)
        self.s = tuple(arc)  # n+1 entries; last is total length
        self.length = arc[-1]
        if segments[-1][2] > 5 * statistics.median(d[2] for d in segments[:-1]):
            raise ValueError("Endpoints too far apart for a closed loop")
        yaw, raw = [], []
        for i in range(self.n):
            ax, ay, la = segments[(i-1) % self.n]
            bx, by, lb = segments[i]
            tx, ty = ax/la + bx/lb, ay/la + by/lb
            chord = math.hypot(ax+bx, ay+by)
            if math.hypot(tx, ty) < EPS or chord < EPS:
                raise ValueError("Path contains a reversal")
            yaw.append(math.atan2(ty, tx))
            raw.append(2*(ax*by-ay*bx)/(la*lb*chord))
        self.yaw = tuple(yaw)
        self.kappa = tuple((raw[(i-1)%self.n]+2*raw[i]+raw[(i+1)%self.n])/4 for i in range(self.n))

    def project(self, x, y, prev_s=None):
        """Return (qx, qy, yaw, kappa, s, distance) on the same path."""
        best = None
        for i, (dx, dy, ds) in enumerate(self.segments):
            if prev_s is not None:
                diff = (self.s[i]+0.5*ds-prev_s+self.length/2)%self.length-self.length/2
                if abs(diff) > 10.0+0.5*ds:
                    continue
            px, py = self.points[i]
            t = clip(((x-px)*dx+(y-py)*dy)/(ds*ds), 0.0, 1.0)
            qx, qy = px+t*dx, py+t*dy
            d2 = (qx-x)**2+(qy-y)**2
            if best is None or d2 < best[0]:
                best = (d2, i, t, qx, qy)
        if best is None:
            raise RuntimeError("No path segment found")
        d2, i, t, qx, qy = best
        j = (i+1)%self.n
        yaw = wrap(self.yaw[i]+t*wrap(self.yaw[j]-self.yaw[i]))
        kappa = (1-t)*self.kappa[i]+t*self.kappa[j]
        s = (self.s[i]+t*self.segments[i][2])%self.length
        return qx, qy, yaw, kappa, s, math.sqrt(d2)

    def interpolate(self, values, s):
        """Periodic linear interpolation of one scalar per path vertex."""
        if len(values) != self.n:
            raise ValueError("Expected one value per vertex")
        s = s % self.length
        i = bisect_right(self.s, s)-1
        t = (s-self.s[i])/self.segments[i][2]
        return (1-t)*values[i]+t*values[(i+1)%self.n]
