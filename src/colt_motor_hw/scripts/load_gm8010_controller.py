#!/usr/bin/env python3
"""Load the stopped motion controller once the hardware update loop is running."""
import rospy
from controller_manager_msgs.srv import LoadController
from sensor_msgs.msg import JointState


def main():
    rospy.init_node("gm8010_control_loader")
    rospy.loginfo("Waiting for /joint_states from the GM8010 control loop")
    msg = rospy.wait_for_message("/joint_states", JointState, timeout=30.0)
    expected = {leg + "_" + axis for leg in ("LF", "LH", "RF", "RH")
                for axis in ("HAA", "HFE", "KFE")}
    if (msg._connection_header.get("callerid") != "/colt_gm8010_hw" or len(msg.name) != 12 or
            set(msg.name) != expected or len(msg.position) != 12):
        raise RuntimeError("Expected /joint_states from the Colt GM8010 driver with all 12 joints")
    rospy.loginfo("Joint state controller running. Loading MPC; CppAD may compile for several minutes.")
    service = "/controller_manager/load_controller"
    rospy.wait_for_service(service, timeout=5.0)
    if not rospy.ServiceProxy(service, LoadController)("controllers/legged_controller").ok:
        raise RuntimeError("Failed to load controllers/legged_controller")
    rospy.loginfo("GM8010 standby ready: legged controller loaded, awaiting manual start.")


if __name__ == "__main__":
    try:
        main()
    except (rospy.ROSException, rospy.ServiceException, RuntimeError) as exc:
        rospy.logfatal("GM8010 standby initialization failed: %s", exc)
        raise SystemExit(1)
