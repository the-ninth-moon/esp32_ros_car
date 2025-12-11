#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys, select, termios, tty

# 帮助信息 (保持不变)
msg = """
Control Your ESP32 Mecanum Car!
---------------------------
移动控制:
        w
   a    s    d

q/e : 左/右 旋转

速度设置:
- u/j : 增加/减少 **线速度** (前进/平移) 10%
- m/, : 增加/减少 **角速度** (旋转) 10%

- 空格 或 其他按键 : 停止
- CTRL-C 退出
"""

# 按键与移动方向的映射 (保持不变)
moveBindings = {
    'w': (1, 0, 0, 0),
    's': (-1, 0, 0, 0),
    'a': (0, -1, 0, 0),
    'd': (0, 1, 0, 0),
    'q': (0, 0, 0, 1),
    'e': (0, 0, 0, -1),
}

# 速度调整的按键映射 (保持不变)
speedBindings = {
    'u': (1.1, 1.0),
    'j': (0.9, 1.0),
    'm': (1.0, 1.1),
    ',': (1.0, 0.9),
}

def getKey(settings):
    """
    获取键盘按键的函数。
    ROS2变更: 传入'settings'以在函数末尾恢复终端状态。
    """
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def vels(speed, turn):
    """
    格式化速度显示信息的函数 (保持不变)。
    """
    return f"当前: 线速度 {speed:.2f} m/s | 角速度 {turn:.2f} rad/s"

# ROS2变更: 将所有ROS逻辑封装在一个Node类中
class TeleopKeyboardNode(Node):

    def __init__(self):
        super().__init__('custom_teleop_keyboard')
        
        # ROS2变更: 创建发布者
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # ROS2变更: 声明并获取参数
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('turn', 1.0)
        
        self.speed = self.get_parameter('speed').get_parameter_value().double_value
        self.turn = self.get_parameter('turn').get_parameter_value().double_value

    def run(self):
        """
        节点的主运行循环。
        """
        # 保存终端初始设置
        settings = termios.tcgetattr(sys.stdin)
        
        # 初始化状态
        x, y, z, th = 0, 0, 0, 0
        status = 0
        
        print(msg)
        print(vels(self.speed, self.turn))

        # ROS2变更: 使用 rclpy.ok() 作为循环条件
        while rclpy.ok():
            key = getKey(settings)
            
            if key in moveBindings:
                x = moveBindings[key][0]
                y = moveBindings[key][1]
                z = moveBindings[key][2]
                th = moveBindings[key][3]
            elif key in speedBindings:
                self.speed *= speedBindings[key][0]
                self.turn *= speedBindings[key][1]
                print(vels(self.speed, self.turn))
                if (status == 14):
                    print(msg)
                status = (status + 1) % 15
                x, y, z, th = 0, 0, 0, 0  # 修改速度后重置移动
            else:
                x, y, z, th = 0, 0, 0, 0
                if (key == '\x03'): # CTRL-C
                    break

            twist = Twist()
            twist.linear.x = float(x * self.speed)
            twist.linear.y = float(y * self.speed)
            twist.linear.z = float(z * self.speed)
            twist.angular.x = 0.0
            twist.angular.y = 0.0
            twist.angular.z = float(th * self.turn)
            
            self.publisher_.publish(twist)
        
        # 在循环结束后，确保发布停止命令
        self.stop_robot()
        # 恢复终端设置
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    def stop_robot(self):
        """
        发送停止命令。
        """
        twist = Twist()
        # Twist消息的字段默认为0.0，所以不需要显式设置
        self.publisher_.publish(twist)
        self.get_logger().info("Robot stopped.")

# ROS2变更: 标准的main函数入口点
def main(args=None):
    rclpy.init(args=args)
    
    node = TeleopKeyboardNode()
    
    try:
        node.run()
    except Exception as e:
        node.get_logger().error(f"An exception occurred in the main loop: {e}")
    finally:
        # 确保在退出时节点被正确销毁
        node.stop_robot() # 再次确保机器人停止
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()