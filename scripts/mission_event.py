#!/usr/bin/env python3
"""Publish one explicit operator/mission event to DAIB-Decision."""

import argparse
import time

import rospy

from daib_decision.msg import DaibEvent, DaibModuleStatus


EVENTS = {
    "start": DaibEvent.MISSION_START,
    "takeoff_confirmed": DaibEvent.TAKEOFF_CONFIRMED,
    "mission_complete": DaibEvent.MISSION_COMPLETE,
    "home_reached": DaibEvent.HOME_REACHED,
    "land_confirmed": DaibEvent.LAND_CONFIRMED,
    "hold": DaibEvent.OPERATOR_HOLD,
    "return_home": DaibEvent.OPERATOR_RETURN_HOME,
    "land": DaibEvent.OPERATOR_LAND,
    "emergency": DaibEvent.OPERATOR_EMERGENCY,
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("event", choices=sorted(EVENTS))
    parser.add_argument("--topic", default="/daib_decision/event")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("daib_mission_event", anonymous=True)
    publisher = rospy.Publisher(args.topic, DaibEvent, queue_size=1)
    deadline = time.monotonic() + 2.0
    while publisher.get_num_connections() == 0 and time.monotonic() < deadline:
        rospy.sleep(0.05)

    message = DaibEvent()
    message.header.stamp = rospy.Time.now()
    message.source = DaibModuleStatus.SOURCE_SUPERVISOR
    message.event_type = EVENTS[args.event]
    message.session = int(time.time_ns())
    message.sequence = 1
    message.valid_for_s = 5.0
    publisher.publish(message)
    rospy.sleep(0.1)


if __name__ == "__main__":
    main()
