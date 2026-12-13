"""Automatic runner for the 7 cafe butler test cases.

Usage (with the demo already running):
    ros2 run cafe_butler run_tests            # all tests in order
    ros2 run cafe_butler run_tests 5 6 7      # selected tests
Test ids: 1 2 3a 3b 4a 4b 5 6 7

It plays the roles of the host (orders), the kitchen and the customers
(confirmations), reacting to /butler/status, then checks what was delivered.
"""
import sys
import threading
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from butler_interfaces.msg import ButlerStatus
from butler_interfaces.srv import CancelOrder, Confirm, PlaceOrder

# id: (description, tables, require_confirmation, plan, expected delivered, expected returned)
# plan = list of (wait_state, wait_target, action, argument)
TESTS = {
    '1':  ('Single order, no confirmation needed: home > kitchen > table1 > home',
           [1], False, [], [1], []),
    '2':  ('Nobody attends: robot waits for confirmation, then returns home after timeout',
           [1], True, [], [], []),
    '3a': ('No confirmation at the kitchen: timeout > home',
           [2], True, [], [], []),
    '3b': ('Food collected, no confirmation at table3: timeout > kitchen > home',
           [3], True, [('WAITING_CONFIRMATION', 'kitchen', 'confirm', 'kitchen')], [], [3]),
    '4a': ('Order cancelled while going to the table: > kitchen > home',
           [2], True, [('WAITING_CONFIRMATION', 'kitchen', 'confirm', 'kitchen'),
                       ('MOVING', 'table2', 'cancel', 2)], [], [2]),
    '4b': ('Order cancelled while going to the kitchen: > home',
           [2], True, [('MOVING', 'kitchen', 'cancel', 2)], [], []),
    '5':  ('Multiple orders, all confirmed: kitchen > table1 > table2 > table3 > home',
           [1, 2, 3], True, [('WAITING_CONFIRMATION', 'kitchen', 'confirm', 'kitchen'),
                             ('WAITING_CONFIRMATION', 'table1', 'confirm', 'table1'),
                             ('WAITING_CONFIRMATION', 'table2', 'confirm', 'table2'),
                             ('WAITING_CONFIRMATION', 'table3', 'confirm', 'table3')],
           [1, 2, 3], []),
    '6':  ('Multiple orders, table1 does not confirm: skip it > table2 > table3 > kitchen > home',
           [1, 2, 3], True, [('WAITING_CONFIRMATION', 'kitchen', 'confirm', 'kitchen'),
                             ('WAITING_CONFIRMATION', 'table2', 'confirm', 'table2'),
                             ('WAITING_CONFIRMATION', 'table3', 'confirm', 'table3')],
           [2, 3], [1]),
    '7':  ('Multiple orders, table2 cancelled: table1 > table3 > kitchen > home',
           [1, 2, 3], True, [('WAITING_CONFIRMATION', 'kitchen', 'confirm', 'kitchen'),
                             ('MOVING', 'table1', 'cancel', 2),
                             ('WAITING_CONFIRMATION', 'table1', 'confirm', 'table1'),
                             ('WAITING_CONFIRMATION', 'table3', 'confirm', 'table3')],
           [1, 3], [2]),
}


class TestRunner(Node):

    def __init__(self):
        super().__init__('butler_test_runner')
        self.status = None
        self.status_lock = threading.Lock()
        self.create_subscription(ButlerStatus, 'butler/status', self.on_status, 10)
        self.order_cli = self.create_client(PlaceOrder, 'butler/place_order')
        self.cancel_cli = self.create_client(CancelOrder, 'butler/cancel_order')
        self.confirm_cli = self.create_client(Confirm, 'butler/confirm')
        self.param_cli = self.create_client(SetParameters, 'butler_node/set_parameters')

    def on_status(self, msg):
        with self.status_lock:
            self.status = msg

    def current(self):
        with self.status_lock:
            return self.status

    # ---------------------------------------------------------------- helpers
    @staticmethod
    def call(client, request):
        client.wait_for_service()
        future = client.call_async(request)
        while not future.done():
            time.sleep(0.05)
        return future.result()

    def set_param(self, name, value):
        param = Parameter(name=name)
        if isinstance(value, bool):
            param.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
        else:
            param.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                         double_value=float(value))
        self.call(self.param_cli, SetParameters.Request(parameters=[param]))

    def wait_for(self, state, target, timeout=180.0):
        start = time.time()
        while time.time() - start < timeout:
            s = self.current()
            if s and s.state == state and s.current_target == target:
                return True
            time.sleep(0.1)
        return False

    def wait_until_idle(self, timeout=300.0):
        start = time.time()
        while time.time() - start < timeout:
            s = self.current()
            if s and s.state == 'IDLE' and not s.pending_tables:
                return True
            time.sleep(0.2)
        return False

    def say(self, text):
        print(f'    {text}', flush=True)

    # ---------------------------------------------------------------- one test
    def run_test(self, test_id):
        desc, tables, need_confirm, plan, exp_delivered, exp_returned = TESTS[test_id]
        print(f'\n========== TEST {test_id} ==========\n{desc}', flush=True)
        if not self.wait_until_idle():
            self.say('Robot is not idle, skipping')
            return False

        self.set_param('require_confirmation', need_confirm)
        order = PlaceOrder.Request(tables=tables)
        self.say(f'Host places order for tables {tables}')
        self.call(self.order_cli, order)
        self.wait_for('MOVING', 'kitchen', timeout=10.0)

        for state, target, action, arg in plan:
            if not self.wait_for(state, target):
                self.say(f'Did not see {state} {target}')
                break
            if action == 'confirm':
                time.sleep(1.0)
                self.say(f'{arg} confirms')
                self.call(self.confirm_cli, Confirm.Request(location=arg))
            else:
                time.sleep(2.0)
                self.say(f'Host cancels table {arg}')
                self.call(self.cancel_cli, CancelOrder.Request(table=arg))
                time.sleep(1.0)

        time.sleep(1.0)
        self.wait_until_idle()
        s = self.current()
        delivered, returned = sorted(s.delivered_tables), sorted(s.undelivered_tables)
        ok = delivered == exp_delivered and returned == exp_returned
        self.say(f'Delivered {delivered} (expected {exp_delivered}), '
                 f'returned {returned} (expected {exp_returned})')
        print(f'TEST {test_id}: {"PASS" if ok else "FAIL"}', flush=True)
        return ok


def main(args=None):
    rclpy.init(args=args)
    wanted = remove_ros_args(sys.argv)[1:] or list(TESTS)
    unknown = [t for t in wanted if t not in TESTS]
    if unknown:
        print(f'Unknown test ids {unknown}. Choose from {list(TESTS)}')
        return

    node = TestRunner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    print('Waiting for the butler...', flush=True)
    node.wait_until_idle()
    node.set_param('confirmation_timeout', 8.0)

    results = {t: node.run_test(t) for t in wanted}
    node.set_param('require_confirmation', True)

    print('\n========== SUMMARY ==========')
    for t, ok in results.items():
        print(f'  Test {t:<3} {"PASS" if ok else "FAIL"}  {TESTS[t][0]}')
    print(f'  {sum(results.values())}/{len(results)} passed', flush=True)

    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
