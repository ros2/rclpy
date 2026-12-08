# Copyright 2023 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import threading
import time
from typing import Any
from typing import Callable, Optional
import unittest

import pytest

from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterEvent
import rclpy.context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from rclpy.parameter_event_handler import ParameterCallbackHandle
from rclpy.parameter_event_handler import ParameterEventCallbackHandle
from rclpy.parameter_event_handler import ParameterEventHandler


from rclpy.qos import qos_profile_parameter_events


class ParameterEventHandlerTester(ParameterEventHandler):

    def test_event(self, parameter_event: ParameterEvent) -> None:
        self._callbacks.event_callback(parameter_event)


class CallbackChecker:

    def __init__(self) -> None:
        self.received = False

    def callback(self, _: Any) -> None:
        self.received = True


class CallCounter:

    def __init__(self) -> None:
        self.counter = 0
        self.first_callback_call_order = 0
        self.second_callback_call_order = 0

    def first_callback(self, _: Any) -> None:
        self.counter += 1
        self.first_callback_call_order = self.counter

    def second_callback(self, _: Any) -> None:
        self.counter += 1
        self.second_callback_call_order = self.counter


class TestParameterEventHandler(unittest.TestCase):

    def setUp(self) -> None:
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.handler_node = rclpy.create_node(
            'test_parameter_event_handler',
            namespace='/rclpy',
            context=self.context
        )
        self.target_node = rclpy.create_node(
            'test_parameter_event_handler_target',
            namespace='/rclpy',
            allow_undeclared_parameters=True,
            context=self.context
        )
        self.target_node.declare_parameter('int_arr_param', [1, 2, 3])
        self.target_node.declare_parameter('float.param..', 3.14)

        self.parameter_event_handler = ParameterEventHandlerTester(
            self.handler_node,
            qos_profile_parameter_events,
        )
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.handler_node)
        self.executor.add_node(self.target_node)

    def tearDown(self) -> None:
        self.executor.shutdown()
        self.handler_node.destroy_node()
        self.target_node.destroy_node()
        rclpy.shutdown(context=self.context)

    def test_register_parameter_callback(self) -> None:
        self.parameter_event_handler._callbacks.parameter_callbacks.clear()

        parameter_name = 'double_param'
        node_name = self.target_node.get_fully_qualified_name()

        # Callback is not called in this test anyway
        handle = self.parameter_event_handler.add_parameter_callback(
            parameter_name, node_name, lambda _: None
        )

        assert isinstance(handle, ParameterCallbackHandle)
        assert {(parameter_name, node_name): [handle]} ==\
            self.parameter_event_handler._callbacks.parameter_callbacks

    def test_get_parameter_from_event(self) -> None:
        int_param = Parameter('int_param', Parameter.Type.INTEGER, 1).to_parameter_msg()
        str_param = Parameter('str_param', Parameter.Type.STRING, 'hello world').to_parameter_msg()

        new_params_event = ParameterEvent(
            node=self.target_node.get_fully_qualified_name(),
            new_parameters=[int_param, str_param]
        )

        # Correct parameter name, correct node name
        assert int_param == ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'int_param', self.target_node.get_fully_qualified_name()
        )
        assert str_param == ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'str_param', self.target_node.get_fully_qualified_name()
        )

        # Correct parameter name, incorrect node name
        assert None is ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'int_param', '/wrong_node_name'
        )
        assert None is ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'str_param', '/wrong_node_name'
        )

        # Incorrect parameter name, correct node name
        assert None is ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'wrong_int_param', self.target_node.get_fully_qualified_name()
        )
        assert None is ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'wrong_str_param', self.target_node.get_fully_qualified_name()
        )

        # Incorrect parameter name, incorrect node name
        assert None is ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'wrong_int_param', '/wrong_node_name'
        )
        assert None is ParameterEventHandler.get_parameter_from_event(
            new_params_event, 'wrong_str_param', '/wrong_node_name'
        )

    def test_get_parameters_from_event(self) -> None:
        int_param = Parameter('int_param', Parameter.Type.INTEGER, 1).to_parameter_msg()
        str_param = Parameter('str_param', Parameter.Type.STRING, 'hello world').to_parameter_msg()

        event = ParameterEvent(
            node=self.target_node.get_fully_qualified_name(),
            changed_parameters=[int_param, str_param]
        )

        res = ParameterEventHandler.get_parameters_from_event(event)

        # Ensure both exist
        res_list = list(res)
        assert len(res_list) == 2
        assert int_param in res_list
        assert str_param in res_list

    def test_register_parameter_event_callback(self) -> None:
        self.parameter_event_handler._callbacks.event_callbacks.clear()

        handle = self.parameter_event_handler.add_parameter_event_callback(
            lambda x: None
        )

        assert isinstance(handle, ParameterEventCallbackHandle)
        assert [handle] == self.parameter_event_handler._callbacks.event_callbacks

    def test_parameter_callback(self) -> None:
        callback_checker = CallbackChecker()

        parameter_name = 'int_param'
        node_name = self.target_node.get_fully_qualified_name()

        parameter = Parameter(parameter_name, Parameter.Type.INTEGER, 1).to_parameter_msg()
        parameter_event = ParameterEvent(
            node=node_name,
            changed_parameters=[parameter]
        )

        callback_handle = self.parameter_event_handler.add_parameter_callback(
            parameter_name, node_name, callback_checker.callback
        )

        assert not callback_checker.received
        self.parameter_event_handler.test_event(parameter_event)
        assert callback_checker.received

        self.parameter_event_handler.remove_parameter_callback(callback_handle)
        callback_checker.received = False

        self.parameter_event_handler.test_event(parameter_event)
        assert not callback_checker.received

        with pytest.raises(RuntimeError):
            self.parameter_event_handler.remove_parameter_callback(callback_handle)

    def test_parameter_event_callback(self) -> None:
        callback_checker = CallbackChecker()

        parameter_name = 'int_param'
        node_name = self.target_node.get_fully_qualified_name()

        parameter = Parameter(parameter_name, Parameter.Type.INTEGER, 1).to_parameter_msg()
        parameter_event = ParameterEvent(
            node=node_name,
            changed_parameters=[parameter]
        )

        callback_handle = self.parameter_event_handler.add_parameter_event_callback(
            callback_checker.callback
        )

        assert not callback_checker.received
        self.parameter_event_handler.test_event(parameter_event)
        assert callback_checker.received

        self.parameter_event_handler.remove_parameter_event_callback(callback_handle)
        callback_checker.received = False

        self.parameter_event_handler.test_event(parameter_event)
        assert not callback_checker.received

        with pytest.raises(RuntimeError):
            self.parameter_event_handler.remove_parameter_event_callback(callback_handle)

    def test_last_in_first_call_for_parameter_callbacks(self) -> None:
        call_counter = CallCounter()

        parameter_name = 'int_param'
        parameter = Parameter(parameter_name, Parameter.Type.INTEGER, 1).to_parameter_msg()

        node_name = self.target_node.get_fully_qualified_name()
        parameter_event = ParameterEvent(
            node=node_name,
            changed_parameters=[parameter]
        )

        self.parameter_event_handler.add_parameter_callback(
            parameter_name, node_name, call_counter.first_callback
        )
        self.parameter_event_handler.add_parameter_callback(
            parameter_name, node_name, call_counter.second_callback
        )

        assert call_counter.first_callback_call_order == 0
        assert call_counter.second_callback_call_order == 0
        self.parameter_event_handler.test_event(parameter_event)

        # Last in first called
        assert call_counter.first_callback_call_order == 2
        assert call_counter.second_callback_call_order == 1

    def test_last_in_first_call_for_parameter_event_callbacks(self) -> None:
        call_counter = CallCounter()

        parameter_name = 'int_param'
        parameter = Parameter(parameter_name, Parameter.Type.INTEGER, 1).to_parameter_msg()

        node_name = self.target_node.get_fully_qualified_name()
        parameter_event = ParameterEvent(
            node=node_name,
            changed_parameters=[parameter]
        )

        self.parameter_event_handler.add_parameter_event_callback(
            call_counter.first_callback
        )
        self.parameter_event_handler.add_parameter_event_callback(
            call_counter.second_callback
        )

        assert call_counter.first_callback_call_order == 0
        assert call_counter.second_callback_call_order == 0
        self.parameter_event_handler.test_event(parameter_event)

        # Last in first called
        assert call_counter.first_callback_call_order == 2
        assert call_counter.second_callback_call_order == 1

    def _run_event_in_thread(self, event: ParameterEvent) -> None:
        # Run the event in another thread, so the test fails instead of hanging
        # if the callbacks deadlock.
        thread = threading.Thread(
            target=self.parameter_event_handler.test_event, args=(event,), daemon=True)
        thread.start()
        thread.join(timeout=5.0)
        assert not thread.is_alive(), 'event callback deadlocked'

    def test_callbacks_can_add_and_remove_callbacks(self) -> None:
        node_name = self.target_node.get_fully_qualified_name()
        parameter_name = 'int_param'
        event = ParameterEvent(
            node=node_name,
            changed_parameters=[
                Parameter(parameter_name, Parameter.Type.INTEGER, 1).to_parameter_msg()])

        calls = []
        handles: dict[str, Any] = {}

        def added_parameter_callback(_: ParameterMsg) -> None:
            calls.append('added_parameter_callback')

        def added_event_callback(_: ParameterEvent) -> None:
            calls.append('added_event_callback')

        def parameter_callback(_: ParameterMsg) -> None:
            calls.append('parameter_callback')
            # Remove itself and add new callbacks from inside a callback
            self.parameter_event_handler.remove_parameter_callback(
                handles['parameter_callback'])
            handles['added_parameter_callback'] = \
                self.parameter_event_handler.add_parameter_callback(
                    parameter_name, node_name, added_parameter_callback)
            handles['added_event_callback'] = \
                self.parameter_event_handler.add_parameter_event_callback(
                    added_event_callback)

        def event_callback(_: ParameterEvent) -> None:
            calls.append('event_callback')
            # Remove itself from inside a callback
            self.parameter_event_handler.remove_parameter_event_callback(
                handles['event_callback'])

        handles['parameter_callback'] = self.parameter_event_handler.add_parameter_callback(
            parameter_name, node_name, parameter_callback)
        handles['event_callback'] = self.parameter_event_handler.add_parameter_event_callback(
            event_callback)

        self._run_event_in_thread(event)
        # Callbacks added while handling an event are called from the next event on
        assert calls == ['parameter_callback', 'event_callback']

        calls.clear()
        self._run_event_in_thread(event)
        # The removed callbacks are not called anymore
        assert calls == ['added_parameter_callback', 'added_event_callback']

    def test_callback_removed_by_earlier_callback_is_not_called(self) -> None:
        node_name = self.target_node.get_fully_qualified_name()
        parameter_name = 'int_param'
        event = ParameterEvent(
            node=node_name,
            changed_parameters=[
                Parameter(parameter_name, Parameter.Type.INTEGER, 1).to_parameter_msg()])

        calls = []
        handles: dict[str, Any] = {}

        def first_parameter_callback(_: ParameterMsg) -> None:
            calls.append('first_parameter_callback')
            self.parameter_event_handler.remove_parameter_callback(
                handles['second_parameter_callback'])

        def second_parameter_callback(_: ParameterMsg) -> None:
            calls.append('second_parameter_callback')

        def first_event_callback(_: ParameterEvent) -> None:
            calls.append('first_event_callback')
            self.parameter_event_handler.remove_parameter_event_callback(
                handles['second_event_callback'])

        def second_event_callback(_: ParameterEvent) -> None:
            calls.append('second_event_callback')

        # Callbacks are called in FILO order, so add the second callbacks first
        handles['second_parameter_callback'] = \
            self.parameter_event_handler.add_parameter_callback(
                parameter_name, node_name, second_parameter_callback)
        self.parameter_event_handler.add_parameter_callback(
            parameter_name, node_name, first_parameter_callback)
        handles['second_event_callback'] = \
            self.parameter_event_handler.add_parameter_event_callback(second_event_callback)
        self.parameter_event_handler.add_parameter_event_callback(first_event_callback)

        self._run_event_in_thread(event)
        assert calls == ['first_parameter_callback', 'first_event_callback']

    def test_resolve_path_empty_path(self) -> None:
        assert '/rclpy/test_parameter_event_handler' ==\
               self.parameter_event_handler._resolve_path()

    def test_resolve_path_same_namespace(self) -> None:
        assert '/rclpy/test_node' == self.parameter_event_handler._resolve_path('test_node')

    def test_resolve_path_other_namespace(self) -> None:
        assert '/test_node' == self.parameter_event_handler._resolve_path('/test_node')

    def test_configure_nodes_filter_with_check_add_parameter_event_callback(self) -> None:
        if rclpy.get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp' and \
           rclpy.get_rmw_implementation_identifier() != 'rmw_connextdds':
            pytest.skip('Content filter is now only supported in FastDDS and ConnextDDS.')

        remote_node_name1 = 'remote_node_1'
        remote_node1 = rclpy.create_node(
            remote_node_name1,
            namespace='/rclpy',
            context=self.context)
        remote_node_name2 = 'remote_node_2'
        remote_node2 = rclpy.create_node(
            remote_node_name2,
            namespace='/rclpy',
            context=self.context)

        remote_node1_param_name = 'param_node1'
        remote_node2_param_name = 'param_node2'
        remote_node1.declare_parameter(remote_node1_param_name, 10)
        remote_node2.declare_parameter(remote_node2_param_name, 'Default')

        received_event_from_remote_node1 = False
        received_event_from_remote_node2 = False

        # The ParameterEventHandler creates its /parameter_events subscription (with no
        # content filter) at construction time. When declare_parameter is later called on
        # remote nodes, it internally triggers set_parameter which publishes a ParameterEvent
        # with the parameter in the new_parameters field. That event arrives on the
        # already-existing, unfiltered subscription and is stored in its queue.
        # When configure_nodes_filter is subsequently called, it applies a content filter to
        # the subscription, but events already sitting in the subscriber's queue are not
        # affected. Per the DDS specification, a content-filtered topic filter applies at the
        # point of data delivery/insertion into the reader's cache. Once data is in the cache,
        # it has been "received." Retroactively purging it when the filter changes is not
        # standard behavior.
        # rmw_connextdds correctly honors this: only future incoming samples are filtered, so
        # queued declaration events would still be delivered. rmw_fastrtps_cpp may retroactively
        # apply filters to already-queued messages or deliver them lazily, causing those
        # events to be silently discarded - which is arguably incorrect but happens to make
        # naive tests pass.
        # Only track changed_parameters to ignore queued declare_parameter events.
        def callback(param: ParameterEvent) -> None:
            nonlocal received_event_from_remote_node1, received_event_from_remote_node2
            for changed_parameter in param.changed_parameters:
                if (param.node == f'/rclpy/{remote_node_name1}'
                        and changed_parameter.name == remote_node1_param_name):
                    received_event_from_remote_node1 = True
                elif (param.node == f'/rclpy/{remote_node_name2}'
                        and changed_parameter.name == remote_node2_param_name):
                    received_event_from_remote_node2 = True

        # Configure to only receive parameter events from remote_node_name2
        assert self.parameter_event_handler.configure_nodes_filter(
            [f'/rclpy/{remote_node_name2}'])

        self.parameter_event_handler.add_parameter_event_callback(callback)

        def wait_param_event(executor: SingleThreadedExecutor, timeout: int,
                             condition: Optional[Callable[[], bool]] = None) -> None:
            start = time.monotonic()
            while time.monotonic() - start < timeout:
                executor.spin_once(0.2)
                if condition is not None and condition():
                    break

        thread = threading.Thread(
            target=wait_param_event,
            args=(self.executor, 3, lambda: received_event_from_remote_node2))
        thread.start()
        time.sleep(0.1)  # 100ms
        remote_node1.set_parameters(
            [Parameter(remote_node1_param_name, Parameter.Type.INTEGER, 20)])
        remote_node2.set_parameters(
            [Parameter(remote_node2_param_name, Parameter.Type.STRING, 'abc')])
        thread.join()

        assert not received_event_from_remote_node1
        assert received_event_from_remote_node2

        # Clear node filter and all parameter events from remote nodes should be received
        assert self.parameter_event_handler.configure_nodes_filter()

        received_event_from_remote_node1 = False
        received_event_from_remote_node2 = False

        def check_both_received() -> bool:
            return received_event_from_remote_node1 and received_event_from_remote_node2

        thread = threading.Thread(
            target=wait_param_event,
            args=(self.executor, 2, check_both_received))
        thread.start()
        time.sleep(0.1)  # 100ms
        remote_node1.set_parameters(
            [Parameter(remote_node1_param_name, Parameter.Type.INTEGER, 30)])
        remote_node2.set_parameters(
            [Parameter(remote_node2_param_name, Parameter.Type.STRING, 'def')])
        thread.join()

        assert received_event_from_remote_node1
        assert received_event_from_remote_node2

        remote_node1.destroy_node()
        remote_node2.destroy_node()

    def test_configure_nodes_filter_with_check_add_parameter_callback(self) -> None:
        if rclpy.get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp' and \
           rclpy.get_rmw_implementation_identifier() != 'rmw_connextdds':
            pytest.skip('Content filter is now only supported in FastDDS and ConnextDDS.')

        remote_node_name1 = 'remote_node_1'
        remote_node1 = rclpy.create_node(
            remote_node_name1,
            namespace='/rclpy',
            context=self.context)
        remote_node_name2 = 'remote_node_2'
        remote_node2 = rclpy.create_node(
            remote_node_name2,
            namespace='/rclpy',
            context=self.context)

        remote_node1_param_name = 'param_node1'
        remote_node2_param_name = 'param_node2'
        remote_node1.declare_parameter(remote_node1_param_name, 10)
        remote_node2.declare_parameter(remote_node2_param_name, 'Default')

        # Recreate the ParameterEventHandler after declaring parameters so that
        # its subscription starts with an empty queue. This avoids leftover
        # declare_parameter events (new_parameters) that would trigger
        # add_parameter_callback before the content filter takes effect.
        self.parameter_event_handler = ParameterEventHandlerTester(
            self.handler_node,
            qos_profile_parameter_events,
        )

        received_event_from_remote_node1 = False
        received_event_from_remote_node2 = False

        def callback_node1(param: ParameterMsg) -> None:
            nonlocal received_event_from_remote_node1
            received_event_from_remote_node1 = True

        def callback_node2(param: ParameterMsg) -> None:
            nonlocal received_event_from_remote_node2
            received_event_from_remote_node2 = True

        # Configure to only receive parameter events from remote_node_name2
        assert self.parameter_event_handler.configure_nodes_filter(
            [f'/rclpy/{remote_node_name2}'])

        self.parameter_event_handler.add_parameter_callback(
            remote_node1_param_name,
            f'/rclpy/{remote_node_name1}',
            callback_node1
        )
        self.parameter_event_handler.add_parameter_callback(
            remote_node2_param_name,
            f'/rclpy/{remote_node_name2}',
            callback_node2
        )

        def wait_param_event(executor: SingleThreadedExecutor, timeout: int,
                             condition: Optional[Callable[[], bool]] = None) -> None:
            start = time.monotonic()
            while time.monotonic() - start < timeout:
                executor.spin_once(0.2)
                if condition is not None and condition():
                    break

        thread = threading.Thread(
            target=wait_param_event,
            args=(self.executor, 3, lambda: received_event_from_remote_node2))
        thread.start()
        time.sleep(0.1)  # 100ms
        remote_node1.set_parameters(
            [Parameter(remote_node1_param_name, Parameter.Type.INTEGER, 20)])
        remote_node2.set_parameters(
            [Parameter(remote_node2_param_name, Parameter.Type.STRING, 'abc')])
        thread.join()

        assert not received_event_from_remote_node1
        assert received_event_from_remote_node2

        # Clear node filter and all parameter events from remote nodes should be received
        assert self.parameter_event_handler.configure_nodes_filter()

        received_event_from_remote_node1 = False
        received_event_from_remote_node2 = False

        def check_both_received() -> bool:
            return received_event_from_remote_node1 and received_event_from_remote_node2

        thread = threading.Thread(
            target=wait_param_event,
            args=(self.executor, 2, check_both_received))
        thread.start()
        time.sleep(0.1)  # 100ms
        remote_node1.set_parameters(
            [Parameter(remote_node1_param_name, Parameter.Type.INTEGER, 30)])
        remote_node2.set_parameters(
            [Parameter(remote_node2_param_name, Parameter.Type.STRING, 'def')])
        thread.join()

        assert received_event_from_remote_node1
        assert received_event_from_remote_node2

        remote_node1.destroy_node()
        remote_node2.destroy_node()


if __name__ == '__main__':
    unittest.main()
