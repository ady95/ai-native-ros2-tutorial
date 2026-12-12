# Copyright 2026 reader
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Pure functions for front-sector minimum distance (no ROS dependency)."""

import math
from typing import Sequence


def normalize_angle(angle: float) -> float:
    """Normalize an angle to the range [-pi, pi]."""
    if not math.isfinite(angle):
        return angle
    result = math.atan2(math.sin(angle), math.cos(angle))
    # atan2 maps pi to pi and -pi to -pi; keep +pi for odd multiples of pi
    return result


def is_valid_range(value: float, range_min: float, range_max: float) -> bool:
    """Return True if value is finite and within [range_min, range_max]."""
    return math.isfinite(value) and range_min <= value <= range_max


def front_min_distance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    front_angle_deg: float,
) -> float:
    """
    Return the minimum valid range within +-front_angle_deg/2 of 0 rad.

    Returns inf when there is no valid beam in the front sector.
    """
    half_width = math.radians(front_angle_deg) / 2.0
    eps = 1e-9
    best = math.inf
    for i, r in enumerate(ranges):
        angle = normalize_angle(angle_min + i * angle_increment)
        if abs(angle) > half_width + eps:
            continue
        if not is_valid_range(r, range_min, range_max):
            continue
        if r < best:
            best = r
    return float(best)


def is_warning(min_distance: float, warn_distance: float) -> bool:
    """Return True when the minimum distance is closer than warn_distance."""
    return min_distance < warn_distance
