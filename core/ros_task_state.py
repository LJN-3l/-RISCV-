"""控制适配器创建Runtime后调用bind(node,runtime)，发布持久任务状态。"""
import json

def bind(node, runtime):
 from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
 from std_msgs.msg import String
 qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
 pub=node.create_publisher(String,'/forward/cone_task_state',qos)
 runtime.bind_task_state(lambda state:pub.publish(String(data=json.dumps(state))))
 return pub
