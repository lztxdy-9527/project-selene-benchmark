"""Small vector and two-body calculations in the native inertial frame."""
from math import acos, asin, atan2, cos, sin, sqrt, pi, cosh, sinh


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def scale(a, k):
    return tuple(x * k for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return y * k - z * j, z * i - x * k, x * j - y * i


def norm(a):
    return sqrt(dot(a, a))


def unit(a):
    return scale(a, 1 / norm(a))


def clip(value, low, high):
    return max(low, min(high, value))


def reject(a, axis):
    return sub(a, scale(axis, dot(a, axis)))


def angle(a, b):
    return atan2(norm(cross(a, b)), dot(a, b))


def wrap(x):
    return (x + pi) % (2 * pi) - pi


def hermite_table(table, x):
    for (a, y), (b, z) in zip(table, table[1:]):
        if x <= b:
            return y + clip((x-a)/(b-a), 0, 1)*(z-y)
    return table[-1][1]


class Orbit:
    """Propagate an elliptic state using Kepler's equation."""

    def __init__(self, r, v, mu):
        self.mu = mu
        radius = norm(r)
        h = cross(r, v)
        self.normal = unit(h)
        ev = sub(scale(cross(v, h), 1/mu), unit(r))
        self.e = norm(ev)
        self.a = 1/(2/radius - dot(v, v)/mu)
        if self.a <= 0 or self.e >= 1:
            raise ValueError('Two-body coast must be elliptic')
        self.peri = self.a*(1-self.e)
        self.mean_motion = sqrt(mu/self.a**3)
        self.period = 2*pi/self.mean_motion
        self.p = unit(ev) if self.e > 1e-10 else unit(r)
        self.q = cross(self.normal, self.p)
        self.s = sqrt(1-self.e**2)
        anomaly = atan2(dot(r, self.q)/self.s, dot(r, self.p)+self.a*self.e)
        self.m0 = anomaly-self.e*sin(anomaly)

    def at(self, dt):
        m = wrap(self.m0 + dt*self.mean_motion)
        e = m
        for _ in range(12):
            step = (e-self.e*sin(e)-m)/(1-self.e*cos(e))
            e -= step
            if abs(step) < 1e-12:
                break
        c, s = cos(e), sin(e)
        r = add(scale(self.p, self.a*(c-self.e)), scale(self.q, self.a*self.s*s))
        rate = self.mean_motion/(1-self.e*c)
        v = add(scale(self.p, -self.a*s*rate), scale(self.q, self.a*self.s*c*rate))
        return r, v


def stumpff(z):
    if abs(z) < 1e-4:
        return .5-z/24+z*z/720, 1/6-z/120+z*z/5040
    if z > 0:
        a = sqrt(z)
        return (1-cos(a))/z, (a-sin(a))/a**3
    a = sqrt(-z)
    return (cosh(a)-1)/(-z), (sinh(a)-a)/a**3


def lambert(r1, r2, seconds, mu, normal):
    """Zero-revolution prograde Lambert solution with universal variables."""
    m1, m2 = norm(r1), norm(r2)
    c = clip(dot(r1, r2)/(m1*m2), -1, 1)
    a = sqrt(m1*m2*(1+c))
    if dot(cross(r1, r2), normal) < 0:
        a = -a
    if abs(a) < 10 or seconds <= 0:
        raise ValueError('Degenerate transfer geometry')

    def all_at(z):
        c2, c3 = stumpff(z)
        y = m1+m2+a*(z*c3-1)/sqrt(c2)
        if y < 0:
            return 0, y
        return ((y/c2)**1.5*c3+a*sqrt(y))/sqrt(mu), y

    low, high = -64, (2*pi-.01)**2
    for _ in range(40):
        mid = (high+low)/2
        t, y = all_at(mid)
        if t < seconds:
            low = mid
        else:
            high = mid
    t, y = all_at((high+low)/2)
    if y <= 0 or abs(t-seconds) > .5:
        raise ValueError('No transfer solution for the requested time')
    g = a*sqrt(y/mu)
    f, gdot = 1-y/m1, 1-y/m2
    return scale(sub(r2, scale(r1, f)), 1/g), scale(sub(scale(r2, gdot), r1), 1/g)
