#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import sys, select, termios, tty

msg = """
控制你的 Lite3 机器狗!
---------------------------
状态切换指令:
   r : 进入关节阻尼模式 (Joint Damping)
   z : 准备站立 (Standing Up)
   c : 进入强化学习控制模式 (RL Control Mode)

移动控制 (每次按键增加/减少 0.1):
        w (前)
   a (左) s (后) d (右)

   q (左转)      e (右转)

   空格键 (Space) : 紧急刹车 (速度归零)

CTRL-C 退出程序
"""

def getKey(settings):
    """非阻塞读取终端按键"""
    tty.setraw(sys.stdin.fileno())
    # 设置 0.1 秒超时，确保不会一直卡在 read 上，让循环能继续发话题
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    settings = termios.tcgetattr(sys.stdin)

    rospy.init_node('lite3_keyboard_teleop')
    cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    state_pub = rospy.Publisher('/robot_state_cmd', String, queue_size=1)

    # 初始化速度
    x = 0.0
    y = 0.0
    z = 0.0
    step = 0.1

    print(msg)

    # 设置 50Hz 的发布频率
    rate = rospy.Rate(50) 

    try:
        while not rospy.is_shutdown():
            key = getKey(settings)

            # --- 处理状态指令 ---
            if key in ['r', 'z', 'c']:
                state_msg = String()
                state_msg.data = key
                state_pub.publish(state_msg)
                print(f"已发送状态切换指令: {key}")

            # --- 处理运动指令 ---
            elif key == 'w':
                x = min(x + step, 1.0)
            elif key == 's':
                x = max(x - step, -1.0)
            elif key == 'a':
                y = min(y + step, 1.0)
            elif key == 'd':
                y = max(y - step, -1.0)
            elif key == 'q':
                z = min(z + step, 1.0)
            elif key == 'e':
                z = max(z - step, -1.0)
            elif key == ' ': # 空格刹车
                x, y, z = 0.0, 0.0, 0.0
            else:
                if (key == '\x03'): # CTRL-C
                    break
            
            # --- 持续发布速度指令 ---
            twist = Twist()
            twist.linear.x = x
            twist.linear.y = y
            twist.angular.z = z
            cmd_pub.publish(twist)
            
            # 如果按了方向键，打印当前速度
            if key in ['w', 'a', 's', 'd', 'q', 'e', ' ']:
                print(f"\r当前目标速度 - 前后: {x:.1f}, 侧向: {y:.1f}, 转向: {z:.1f}   ", end="")

            rate.sleep()

    except Exception as e:
        print(e)

    finally:
        # 退出前发送零速度
        twist = Twist()
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.angular.z = 0.0
        cmd_pub.publish(twist)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print("\n已退出控制。")

if __name__=="__main__":
    main()