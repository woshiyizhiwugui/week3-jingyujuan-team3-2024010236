#!/usr/bin/env python3

import sys
import rospy
from beginner_tutorials.srv import AddTwoInts


def add_two_ints_client(a, b):
    rospy.wait_for_service('/add_two_ints')

    try:
        add_two_ints = rospy.ServiceProxy(
            '/add_two_ints',
            AddTwoInts
        )

        response = add_two_ints(a, b)

        return response.sum

    except rospy.ServiceException as e:
        rospy.logerr("Service call failed: %s", e)
        return None


if __name__ == "__main__":
    rospy.init_node('add_two_ints_client')

    args = rospy.myargv(argv=sys.argv)

    if len(args) != 3:
        print("Usage: add_two_ints_client.py a b")
        sys.exit(1)

    try:
        a = int(args[1])
        b = int(args[2])
    except ValueError:
        print("Please enter two integers.")
        sys.exit(1)

    print("Requesting: %d + %d" % (a, b))

    result = add_two_ints_client(a, b)

    if result is not None:
        print("Result: %d + %d = %d" % (a, b, result))
