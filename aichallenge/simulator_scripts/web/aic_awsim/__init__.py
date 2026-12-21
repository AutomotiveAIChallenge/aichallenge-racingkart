"""Python SDK for AWSIM Agent API protocol 3."""
from .client import (AdminClient, ApiResponseError, AwsimError, NotReadyError,
                     ConnectionClosedError, ProtocolMismatchError, SessionBusyError, VehicleClient,
                     decode_frame, encode_frame)
from .course import Course, load_course
from .geometry import map_distance, quat_yaw, vehicle_yaw
from .race import ensure_running, get_state
from .launcher import (AlreadyRunningError, AwsimProcess, awsim_status, launch,
                       start_awsim, stop_awsim)

__version__ = "3.0.0"
PROTOCOL = 3

__all__ = ["__version__", "PROTOCOL", "VehicleClient", "AdminClient", "AwsimError",
           "ProtocolMismatchError", "SessionBusyError", "ConnectionClosedError", "NotReadyError", "ApiResponseError",
           "encode_frame", "decode_frame", "ensure_running", "get_state", "quat_yaw",
           "vehicle_yaw", "map_distance", "Course", "load_course", "AwsimProcess",
           "AlreadyRunningError", "launch", "start_awsim", "stop_awsim", "awsim_status"]
