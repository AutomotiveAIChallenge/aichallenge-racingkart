#!/usr/bin/env python3
import rclpy
import rclpy.node
from autoware_auto_vehicle_msgs.msg import ControlModeReport
from autoware_auto_vehicle_msgs.srv import ControlModeCommand

# Forward service requests to the mode selector.
class ControlModeAdapterNode(rclpy.node.Node):
    def __init__(self):
        super().__init__("control_mode_adapter")
        self.sub = self.create_service(ControlModeCommand, "/control/control_mode_request", self.callback)
        self.pub = self.create_publisher(ControlModeReport, "/control/control_mode_selector/control_mode_request", 1)

    def callback(self, req, res):
        msg = ControlModeReport(stamp=self.get_clock().now().to_msg())
        if req.mode == ControlModeCommand.Request.AUTONOMOUS:
            res.success = True
            msg.mode = ControlModeReport.AUTONOMOUS
            self.pub.publish(msg)
            return res
        if req.mode == ControlModeCommand.Request.MANUAL:
            res.success = True
            msg.mode = ControlModeReport.MANUAL
            self.pub.publish(msg)
            return res
        res.success = False
        return res

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ControlModeAdapterNode())
    rclpy.shutdown()

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
