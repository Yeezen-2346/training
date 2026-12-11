#!/usr/bin/env python3

import sys
import math
import yaml
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


class PatrolNode(Node):

    def __init__(self):
        super().__init__('patrol_node')

        self.declare_parameter(
            'config_file',
            'config/waypoints_normal.yaml'
        )

        self.config_file = self.get_parameter(
            'config_file'
        ).value

        self.client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

    def load_waypoints(self):
        with open(self.config_file, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f)

        waypoints = config['waypoints']

        if not isinstance(waypoints, list) or not waypoints:
            raise ValueError('巡逻点列表为空或格式错误')

        for point in waypoints:
            for key in ['name', 'x', 'y', 'yaw']:
                if key not in point:
                    raise ValueError(f'缺少配置项: {key}')

            for key in ['x', 'y', 'yaw']:
                if not math.isfinite(float(point[key])):
                    raise ValueError(f'无效坐标: {key}')

        return waypoints

    def navigate(self, point):

        name = point['name']
        x = float(point['x'])
        y = float(point['y'])
        yaw = float(point['yaw'])

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0

        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(
            f'[发送目标] {name}: x={x:.3f}, y={y:.3f}'
        )

        send_future = self.client.send_goal_async(goal)

        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().error(
                f'[失败] {name}: 目标被拒绝'
            )
            return False

        self.get_logger().info(
            f'[执行中] {name}: 目标已接受，等待导航结果'
        )

        result_future = goal_handle.get_result_async()

        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result()
        status = result.status

        if status == GoalStatus.STATUS_SUCCEEDED:

            self.get_logger().info(
                f'[成功/SUCCEEDED] 已到达 {name}'
            )
            return True

        elif status == GoalStatus.STATUS_CANCELED:

            self.get_logger().warning(
                f'[取消/CANCELED] {name}'
            )
            return False

        elif status == GoalStatus.STATUS_ABORTED:

            self.get_logger().error(
                f'[失败/ABORTED] {name}'
            )
            return False

        else:

            self.get_logger().error(
                f'[异常] {name}: status={status}'
            )
            return False

    def run(self):

        waypoints = self.load_waypoints()

        total = len(waypoints)
        succeeded = 0

        order = ' -> '.join(
            str(point['name']) for point in waypoints
        )

        self.get_logger().info(
            f'配置文件: {self.config_file}'
        )

        self.get_logger().info(
            f'巡逻顺序: {order}'
        )

        self.get_logger().info(
            '等待 NavigateToPose Action Server...'
        )

        if not self.client.wait_for_server(timeout_sec=30.0):

            self.get_logger().error(
                'Action Server 不可用，停止巡逻'
            )
            return False

        for index, point in enumerate(waypoints, start=1):

            self.get_logger().info(
                f'========== 任务 {index}/{total} =========='
            )

            if self.navigate(point):

                succeeded += 1

            else:

                self.get_logger().error(
                    f'巡逻中止，失败或取消点位: {point["name"]}'
                )

                self.get_logger().error(
                    f'成功到达 {succeeded}/{total} 个点位'
                )

                self.get_logger().error(
                    '后续点位不再执行，巡逻未全部成功'
                )

                return False

        self.get_logger().info(
            f'全部巡逻成功: {succeeded}/{total}'
        )

        return True


def main(args=None):

    rclpy.init(args=args)

    node = PatrolNode()

    exit_code = 1

    try:

        if node.run():
            exit_code = 0

    except KeyboardInterrupt:

        print('程序被用户中断，巡逻未全部完成')
        print('注意：请检查并取消 Nav2 中仍在执行的目标')
        exit_code = 130

    except Exception as error:

        node.get_logger().error(
            f'程序运行异常: {error}'
        )

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':
    sys.exit(main())
