"""Cafe butler robot: order handling on top of Nav2.

Order flow (generic for any number of tables):
    home -> kitchen (collect) -> tables (deliver) -> [kitchen if food is left] -> home

Interfaces
    services  /butler/place_order   butler_interfaces/srv/PlaceOrder   {tables: [1, 2]}
              /butler/cancel_order  butler_interfaces/srv/CancelOrder  {table: 2}   (0 = all)
              /butler/confirm       butler_interfaces/srv/Confirm      {location: 'kitchen'}
    topic     /butler/status        butler_interfaces/msg/ButlerStatus
    action    navigate_to_pose      nav2_msgs/action/NavigateToPose    (client)
    params    locations, confirmation_timeout, require_confirmation, optimize_route
"""
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from butler_interfaces.msg import ButlerStatus
from butler_interfaces.srv import CancelOrder, Confirm, PlaceOrder


class ButlerNode(Node):

    def __init__(self):
        super().__init__('butler_node')

        # ---- parameters (nothing about the cafe is hard-coded) ----
        self.declare_parameter('confirmation_timeout', 15.0)
        self.declare_parameter('require_confirmation', True)
        self.declare_parameter('stop_time', 2.0)
        self.declare_parameter('optimize_route', True)
        self.declare_parameter('location_names', ['home', 'kitchen'])

        self.locations = {}
        for name in self.get_parameter('location_names').value:
            self.declare_parameter(name, [0.0, 0.0, 0.0])
            self.locations[name] = [float(v) for v in self.get_parameter(name).value]
        self.tables = sorted(int(n[5:]) for n in self.locations if n.startswith('table'))

        # ---- shared state (service callbacks and the mission thread) ----
        self.lock = threading.Lock()
        self.orders = []          # waiting to be collected from the kitchen
        self.onboard = []         # collected, being delivered
        self.cancelled = set()    # tables cancelled after collection
        self.delivered = []
        self.undelivered = []
        self.confirmed_at = None
        self.localized = False
        self.state = 'STARTING'
        self.target = ''

        # ---- ROS interfaces ----
        group = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self.create_service(PlaceOrder, 'butler/place_order', self.on_place_order,
                            callback_group=group)
        self.create_service(CancelOrder, 'butler/cancel_order', self.on_cancel_order,
                            callback_group=group)
        self.create_service(Confirm, 'butler/confirm', self.on_confirm, callback_group=group)
        self.status_pub = self.create_publisher(ButlerStatus, 'butler/status', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl_pose, 10,
                                 callback_group=group)
        self.create_timer(0.5, self.publish_status, callback_group=group)

        threading.Thread(target=self.mission_loop, daemon=True).start()
        self.get_logger().info(f'Butler ready for tables {self.tables}')

    # ------------------------------------------------------------------ services
    def on_place_order(self, request, response):
        valid = [t for t in request.tables if t in self.tables]
        invalid = [t for t in request.tables if t not in self.tables]
        if not valid:
            response.accepted = False
            response.message = f'No valid table in {list(request.tables)}'
            return response
        with self.lock:
            for t in valid:
                if t not in self.orders:
                    self.orders.append(t)
        response.accepted = True
        response.message = f'Order accepted for tables {valid}'
        if invalid:
            response.message += f' (ignored unknown tables {invalid})'
        self.get_logger().info(response.message)
        return response

    def on_cancel_order(self, request, response):
        with self.lock:
            targets = set(self.orders) | set(self.onboard) if request.table == 0 \
                else {request.table}
            found = [t for t in targets if t in self.orders or t in self.onboard]
            self.orders = [t for t in self.orders if t not in targets]
            self.cancelled |= {t for t in targets if t in self.onboard}
        response.success = bool(found)
        response.message = f'Cancelled tables {sorted(found)}' if found \
            else f'No active order for table {request.table}'
        self.get_logger().warn(response.message)
        return response

    def on_confirm(self, request, response):
        with self.lock:
            self.confirmed_at = request.location
        response.success = request.location in self.locations
        response.message = f'Confirmation received at {request.location}'
        self.get_logger().info(response.message)
        return response

    def on_amcl_pose(self, _msg):
        self.localized = True

    # ------------------------------------------------------------------ helpers
    def set_state(self, state, target=''):
        if state != self.state or target != self.target:
            self.get_logger().info(f'[{state}] {target}')
        self.state, self.target = state, target

    def publish_status(self):
        msg = ButlerStatus()
        with self.lock:
            msg.state, msg.current_target = self.state, self.target
            msg.pending_tables = list(self.orders)
            msg.onboard_tables = [t for t in self.onboard if t not in self.cancelled]
            msg.delivered_tables = list(self.delivered)
            msg.undelivered_tables = list(self.undelivered)
        self.status_pub.publish(msg)

    def has_orders(self):
        with self.lock:
            return bool(self.orders)

    def is_cancelled(self, table):
        with self.lock:
            return table in self.cancelled

    @staticmethod
    def wait_future(future, timeout=None):
        start = time.time()
        while not future.done():
            if timeout is not None and time.time() - start > timeout:
                return False
            time.sleep(0.05)
        return True

    def set_initial_pose(self):
        x, y, yaw = self.locations['home']
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pose_pub.publish(msg)
            time.sleep(0.5)

    def go_to(self, name, abort_if=lambda: False):
        """Drive to a named location. Returns SUCCEEDED, FAILED or CANCELLED."""
        x, y, yaw = self.locations[name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.set_state('MOVING', name)
        send = self.nav.send_goal_async(goal)
        self.wait_future(send)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f'Nav2 rejected goal {name}')
            return 'FAILED'

        result = handle.get_result_async()
        while not result.done():
            if abort_if():
                self.wait_future(handle.cancel_goal_async(), timeout=3.0)
                self.get_logger().warn(f'Trip to {name} cancelled')
                return 'CANCELLED'
            time.sleep(0.1)
        ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
        return 'SUCCEEDED' if ok else 'FAILED'

    def wait_confirmation(self, location, abort_if=lambda: False):
        """True if confirmed (or confirmation is disabled), False on timeout or abort."""
        if not self.get_parameter('require_confirmation').value:
            time.sleep(self.get_parameter('stop_time').value)
            return True
        timeout = self.get_parameter('confirmation_timeout').value
        with self.lock:
            self.confirmed_at = None
        self.set_state('WAITING_CONFIRMATION', location)
        start = time.time()
        while time.time() - start < timeout:
            with self.lock:
                if self.confirmed_at == location:
                    return True
            if abort_if():
                return False
            time.sleep(0.1)
        self.get_logger().warn(f'No confirmation at {location} after {timeout:.0f} s')
        return False

    def plan_route(self, tables):
        """Nearest-neighbour order of tables, starting from the kitchen."""
        if not self.get_parameter('optimize_route').value:
            return list(tables)
        route, here, left = [], self.locations['kitchen'], list(tables)
        while left:
            nxt = min(left, key=lambda t: math.dist(here[:2], self.locations[f'table{t}'][:2]))
            route.append(nxt)
            left.remove(nxt)
            here = self.locations[f'table{nxt}']
        return route

    # ------------------------------------------------------------------ mission
    def mission_loop(self):
        # AMCL needs a start pose before Nav2 can activate, so localize first
        self.set_state('LOCALIZING', 'home')
        while rclpy.ok() and not self.localized:
            self.set_initial_pose()
            time.sleep(1.0)
        self.set_state('WAITING_FOR_NAV2')
        self.nav.wait_for_server()
        self.set_state('IDLE', 'home')
        while rclpy.ok():
            if self.has_orders():
                self.run_mission()
            else:
                time.sleep(0.2)

    def run_mission(self):
        with self.lock:
            self.delivered, self.undelivered, self.cancelled = [], [], set()

        # 1. home -> kitchen. Abort if every order is cancelled on the way.
        if self.go_to('kitchen', abort_if=lambda: not self.has_orders()) != 'SUCCEEDED':
            return self.finish('No order left, returning home')

        # 2. collect the food (timeout -> home)
        if not self.wait_confirmation('kitchen', abort_if=lambda: not self.has_orders()):
            with self.lock:
                self.orders = []
            return self.finish('Kitchen did not confirm, returning home')
        with self.lock:
            self.onboard, self.orders = list(self.orders), []
        self.get_logger().info(f'Collected food for tables {self.onboard}')

        # 3. deliver table by table; skip cancelled or unconfirmed tables
        for table in self.plan_route(self.onboard):
            name = f'table{table}'
            if self.is_cancelled(table):
                self.mark_undelivered(table, 'cancelled')
                continue
            trip = self.go_to(name, abort_if=lambda t=table: self.is_cancelled(t))
            if trip != 'SUCCEEDED':
                self.mark_undelivered(table, trip.lower())
                continue
            if self.wait_confirmation(name, abort_if=lambda t=table: self.is_cancelled(t)):
                with self.lock:
                    self.delivered.append(table)
                self.get_logger().info(f'Delivered to {name}')
            else:
                self.mark_undelivered(table, 'not confirmed')

        # 4. food still on board goes back to the kitchen before home
        if self.undelivered:
            self.set_state('RETURNING_FOOD', 'kitchen')
            self.go_to('kitchen')
        self.finish(f'Delivered {self.delivered}, returned {self.undelivered}')

    def mark_undelivered(self, table, reason):
        with self.lock:
            self.undelivered.append(table)
        self.get_logger().warn(f'table{table} skipped ({reason})')

    def finish(self, summary):
        self.get_logger().info(summary)
        self.go_to('home')
        with self.lock:
            self.onboard = []
        self.set_state('IDLE', 'home')


def main(args=None):
    rclpy.init(args=args)
    node = ButlerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
