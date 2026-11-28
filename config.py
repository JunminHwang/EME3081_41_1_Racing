"""Shared configuration. Only the first three values are tuning targets."""
import math

STANLEY_K = 1.65
TARGET_SPEED = 3.0   # m/s; conservative baseline, not racing speed
SPEED_KP = 0.8

WHEELBASE = 1.023
MAX_STEER = math.radians(20.0)
SOFTENING = 0.1
EPS = 1e-8
