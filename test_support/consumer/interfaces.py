"""Load installed generators and their type support from a consumer overlay."""
import pytest
from rclpy.type_support import check_for_type_support
from rosidl_runtime_py.utilities import get_message, get_service


@pytest.mark.parametrize('name', [
    'msg/DebugLevel', 'msg/DeviceInfo', 'msg/RobotMode', 'msg/RobotStatus',
    'msg/ServiceReturnCode', 'msg/TriState', 'srv/CmdJointTrajectory',
    'srv/GetRobotInfo', 'srv/SetDrivePower', 'srv/SetRemoteLoggerLevel',
    'srv/StartMotion', 'srv/StopMotion',
])
def test_type_support(name):
    load = get_message if name.startswith('msg/') else get_service
    check_for_type_support(load('industrial_msgs/' + name))
