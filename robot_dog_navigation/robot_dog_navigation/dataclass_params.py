"""Node parameters from a settings dataclass (odom_drift.yaml, sensor_noise.yaml, leg_odometry.yaml)."""
import dataclasses

from rcl_interfaces.msg import ParameterDescriptor


def declare_dataclass(node, cls):
    """Declare every field of the dataclass `cls` as a node parameter (the field's default is the parameter's default)
    and return a `cls` made from the parameter values. A whole number is fine for a float field (`velocity_noise: 0`)."""
    free = ParameterDescriptor(dynamic_typing=True)
    return cls(**{f.name: type(f.default)(node.declare_parameter(f.name, f.default, free).value)
                  for f in dataclasses.fields(cls)})
