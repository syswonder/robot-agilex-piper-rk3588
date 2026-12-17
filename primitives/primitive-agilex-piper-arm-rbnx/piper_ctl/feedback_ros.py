"""Publish measured joints for the body TF tree; never create a ROS controller."""
import threading


class FeedbackPublisher:
    def __init__(self, provider, adapter):
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import JointState
        if not rclpy.ok():
            rclpy.init(args=None)
        self.adapter = adapter
        self.node = Node('piper_measured_joint_feedback')
        topic = adapter.config.get('joint_states_topic', '/arm/joint_states_single')
        self.publisher = self.node.create_publisher(JointState, topic, 10)
        self.message_type = JointState
        self.node.create_timer(.05, self.publish)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        provider.declare_ros2_topic('robonix/primitive/arm/joint_states', topic=topic,
            description='Measured Piper joints for robot_state_publisher; no ROS command subscription.')
        self.thread.start()

    def publish(self):
        try:
            state = self.adapter.state_snapshot()
        except ValueError:
            return  # Never republish stale feedback with a new timestamp.
        msg = self.message_type()
        stamp = state['sampled_at_unix_s']
        msg.header.stamp.sec = int(stamp)
        msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
        msg.header.frame_id = self.adapter.frame
        msg.name = [f'joint{i}' for i in range(1, 7)]
        msg.position = state['joints_rad']
        self.publisher.publish(msg)

    def close(self):
        self.executor.shutdown(timeout_sec=1.)
        self.thread.join(timeout=2.)
        self.executor.remove_node(self.node)
        self.node.destroy_node()
