from __future__ import annotations

from .protocol import OfficialCommand20
from .springvr_calibration import CalibrationChannel, SpringVrCalibration, relative_rotation_vector
from .springvr_protocol import SpringVrFrame


class SpringVrRetargeter:
    def __init__(self, calibration: SpringVrCalibration) -> None:
        self.calibration = calibration

    def map(self, frame: SpringVrFrame) -> OfficialCommand20:
        if frame.device_id != self.calibration.device_id:
            raise ValueError("SpringVR frame device does not match calibration")
        if frame.coordinate_space != self.calibration.coordinate_space:
            raise ValueError("SpringVR frame coordinate space does not match calibration")
        if len(frame.rotations) != len(self.calibration.open_rotations):
            raise ValueError("SpringVR frame rotation count does not match calibration")
        values = [255.0] * 20
        for channel in self.calibration.channels:
            projection = sum(
                term.weight * sum(
                    component * axis
                    for component, axis in zip(
                        relative_rotation_vector(
                            self.calibration.open_rotations[term.bone_index],
                            frame.rotations[term.bone_index],
                        ),
                        term.axis,
                    )
                )
                for term in channel.terms
            )
            values[channel.slot] = _interpolate(channel, projection)
        return OfficialCommand20.from_values(values)


def _interpolate(channel: CalibrationChannel, value: float) -> float:
    value = min(channel.maximum, max(channel.minimum, value))
    if value <= channel.neutral:
        width = channel.neutral - channel.minimum
        if width <= 1e-12:
            mapped = channel.raw_neutral
        else:
            ratio = (value - channel.minimum) / width
            mapped = channel.raw_minimum + ratio * (channel.raw_neutral - channel.raw_minimum)
    else:
        width = channel.maximum - channel.neutral
        if width <= 1e-12:
            mapped = channel.raw_neutral
        else:
            ratio = (value - channel.neutral) / width
            mapped = channel.raw_neutral + ratio * (channel.raw_maximum - channel.raw_neutral)
    lower = min(channel.raw_minimum, channel.raw_neutral, channel.raw_maximum)
    upper = max(channel.raw_minimum, channel.raw_neutral, channel.raw_maximum)
    return min(upper, max(lower, mapped))
