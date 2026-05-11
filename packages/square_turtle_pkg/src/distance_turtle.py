```python
#!/usr/bin/env python3

# Import Dependencies
import rospy 
from std_msgs.msg import Float64
from turtlesim.msg import Pose
import math


class DistanceReader:
    def __init__(self):
        
        # Initialize the node
        rospy.init_node('turtlesim_distance_node', anonymous=True)

        # Subscriber to turtle pose
        rospy.Subscriber("/turtle1/pose", Pose, self.callback)

        # Publisher for distance
        self.distance_publisher = rospy.Publisher('/turtle_dist', Float64, queue_size=10)

        rospy.loginfo("Initialized Distance Node!")

        # Variables to track movement
        self.prev_x = None
        self.prev_y = None
        self.total_distance = 0.0

        # Keep node running
        rospy.spin()

    def callback(self, msg):
        rospy.loginfo("Turtle Position: %f %f", msg.x, msg.y)

        # First reading → just store position
        if self.prev_x is None and self.prev_y is None:
            self.prev_x = msg.x
            self.prev_y = msg.y
            return

        # Calculate step distance
        dx = msg.x - self.prev_x
        dy = msg.y - self.prev_y
        distance = math.sqrt(dx**2 + dy**2)

        # Add to total distance
        self.total_distance += distance

        # Update previous position
        self.prev_x = msg.x
        self.prev_y = msg.y

        # Publish total distance
        self.distance_publisher.publish(self.total_distance)

        rospy.loginfo("Total Distance Travelled: %f", self.total_distance)


if __name__ == '__main__':
    try:
        DistanceReader()
    except rospy.ROSInterruptException:
        pass
```

