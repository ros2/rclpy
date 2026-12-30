# Copyright 2017 Open Source Robotics Foundation, Inc.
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

import platform
import threading
import time
import traceback
from typing import List
from typing import Optional
from typing import Tuple
from typing import TYPE_CHECKING
import unittest

from rcl_interfaces.srv import GetParameters
import rclpy
import rclpy.context
import rclpy.executors
import rclpy.node
import rclpy.parameter
from rclpy.utilities import get_rmw_implementation_identifier
from test_msgs.srv import Empty

from typing_extensions import TypeAlias

# TODO(sloretz) Reduce fudge once wait_for_service uses node graph events
TIME_FUDGE = 0.3

TestServiceName: TypeAlias = List[Tuple[str, Optional[str], Optional[List[str]], str]]


class TestClient(unittest.TestCase):

    if TYPE_CHECKING:
        context: rclpy.context.Context
        node: rclpy.node.Node

    @classmethod
    def setUpClass(cls) -> None:
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.node = rclpy.create_node('TestClient', context=cls.context)

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown(context=cls.context)

    @classmethod
    def do_test_service_name(cls, test_service_name_list: TestServiceName) -> None:
        for service_name, ns, cli_args, target_service_name in test_service_name_list:
            node = rclpy.create_node(
                node_name='node_name',
                context=cls.context,
                namespace=ns,
                cli_args=cli_args,
                start_parameter_services=False)
            client = node.create_client(
                srv_type=Empty,
                srv_name=service_name
            )
            assert client.service_name == target_service_name
            client.destroy()
            node.destroy_node()

    @staticmethod
    def _spin_rclpy_node(
        rclpy_node: rclpy.node.Node,
        rclpy_executor: rclpy.executors.SingleThreadedExecutor
    ) -> None:
        try:
            rclpy_executor.spin()
        except rclpy.executors.ExternalShutdownException:
            pass
        except Exception as err:
            traceback.print_exc()
            print(rclpy_node.get_name() + ': ' + str(err))
        print(rclpy_node.get_name() + ': rclpy_node exit')
#        rclpy_node.destroy_node()

    def test_wait_for_service_5sec(self) -> None:
        cli = self.node.create_client(GetParameters, 'get/parameters')
        try:
            start = time.monotonic()
            self.assertFalse(cli.wait_for_service(timeout_sec=5.0))
            end = time.monotonic()
            self.assertGreater(5.0, end - start - TIME_FUDGE)
            self.assertLess(5.0, end - start + TIME_FUDGE)
        finally:
            self.node.destroy_client(cli)

    def test_wait_for_service_nowait(self) -> None:
        cli = self.node.create_client(GetParameters, 'get/parameters')
        try:
            start = time.monotonic()
            self.assertFalse(cli.wait_for_service(timeout_sec=0))
            end = time.monotonic()
            self.assertGreater(0, end - start - TIME_FUDGE)
            self.assertLess(0, end - start + TIME_FUDGE)
        finally:
            self.node.destroy_client(cli)

    def test_wait_for_service_exists(self) -> None:
        cli = self.node.create_client(GetParameters, 'test_wfs_exists')
        srv = self.node.create_service(GetParameters, 'test_wfs_exists',
                                       lambda request, response: GetParameters.Response())
        try:
            start = time.monotonic()
            self.assertTrue(cli.wait_for_service(timeout_sec=1.0))
            end = time.monotonic()
            self.assertGreater(0, end - start - TIME_FUDGE)
            self.assertLess(0, end - start + TIME_FUDGE)
        finally:
            self.node.destroy_client(cli)
            self.node.destroy_service(srv)

    def test_wait_for_service_wakes_on_graph_change(self) -> None:
        cli = self.node.create_client(GetParameters, 'test_wfs_graph_change')
        results: List[bool] = []
        waiter = threading.Thread(
            target=lambda: results.append(cli.wait_for_service(timeout_sec=10.0)))
        start = time.monotonic()
        waiter.start()
        try:
            # Let the waiter block in its graph wait before the server appears.
            time.sleep(0.05)
            srv = self.node.create_service(
                GetParameters, 'test_wfs_graph_change',
                lambda request, response: GetParameters.Response())
            try:
                waiter.join()
                end = time.monotonic()
                self.assertEqual([True], results)
                # Polling every 0.25 s instead of waking on the graph event would return no sooner
                # than 0.25 s after the wait starts.
                self.assertLess(end - start, 0.25)
            finally:
                self.node.destroy_service(srv)
        finally:
            waiter.join()
            self.node.destroy_client(cli)

    def test_wait_for_service_from_two_threads(self) -> None:
        cli = self.node.create_client(GetParameters, 'test_wfs_two_threads')
        results: List[bool] = []
        # Only one waiter has the node's graph guard condition in a wait set; the other is woken
        # by it. Neither may raise or hang, and both return True.
        waiters = [
            threading.Thread(target=lambda: results.append(cli.wait_for_service(timeout_sec=10.0)))
            for _ in range(2)]
        for waiter in waiters:
            waiter.start()
        try:
            # Let both waiters block in their graph waits before the server appears.
            time.sleep(0.05)
            srv = self.node.create_service(
                GetParameters, 'test_wfs_two_threads',
                lambda request, response: GetParameters.Response())
            try:
                for waiter in waiters:
                    waiter.join()
                self.assertEqual([True, True], results)
            finally:
                self.node.destroy_service(srv)
        finally:
            for waiter in waiters:
                waiter.join()
            self.node.destroy_client(cli)

    def test_wait_for_service_waiter_takes_over_after_the_other_times_out(self) -> None:
        cli = self.node.create_client(GetParameters, 'test_wfs_takes_over')
        # Creating the client changed the graph; let those events go by so the short wait below
        # times out.
        for _ in range(20):
            if not cli._wait_for_graph_change(100_000_000):
                break
        else:
            self.fail('the graph kept changing for 2 s after creating the client')
        short_result: List[bool] = []
        long_result: List[bool] = []
        # One graph wait each, without wait_for_service's loop, which would call again after
        # 0.1 s and so take the guard condition on its own.
        short = threading.Thread(
            target=lambda: short_result.append(cli._wait_for_graph_change(200_000_000)))
        long = threading.Thread(
            target=lambda: long_result.append(cli._wait_for_graph_change(10_000_000_000)))
        short.start()
        # The short waiter has the guard condition; the long one waits on it.
        time.sleep(0.05)
        long.start()
        try:
            short.join()
            self.assertEqual([False], short_result)
            srv = self.node.create_service(
                GetParameters, 'test_wfs_takes_over',
                lambda request, response: GetParameters.Response())
            try:
                start = time.monotonic()
                long.join()
                self.assertEqual([True], long_result)
                # If the short waiter left without handing over, the long one would sleep until
                # its own 10 s deadline.
                self.assertLess(time.monotonic() - start, 1.0)
            finally:
                self.node.destroy_service(srv)
        finally:
            short.join()
            long.join()
            self.node.destroy_client(cli)

    def test_wait_for_service_timeout_is_wall_time_with_paused_sim_clock(self) -> None:
        node = rclpy.create_node(
            'TestClientSimTime', context=self.context, start_parameter_services=False,
            parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        cli = node.create_client(GetParameters, 'test_wfs_paused_sim_clock')
        try:
            # Nothing publishes /clock, so ROS time stands still while steady time runs out.
            start = time.monotonic()
            self.assertFalse(cli.wait_for_service(timeout_sec=1.0))
            end = time.monotonic()
            self.assertGreater(1.0, end - start - TIME_FUDGE)
            self.assertLess(1.0, end - start + TIME_FUDGE)
        finally:
            node.destroy_client(cli)
            node.destroy_node()

    def test_concurrent_calls_to_service(self) -> None:
        cli = self.node.create_client(GetParameters, 'get/parameters')
        srv = self.node.create_service(
            GetParameters, 'get/parameters',
            lambda request, response: response)
        try:
            self.assertTrue(cli.wait_for_service(timeout_sec=20))
            future1 = cli.call_async(GetParameters.Request())
            future2 = cli.call_async(GetParameters.Request())
            executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
            rclpy.spin_until_future_complete(self.node, future1, executor=executor)
            rclpy.spin_until_future_complete(self.node, future2, executor=executor)
            self.assertTrue(future1.result() is not None)
            self.assertTrue(future2.result() is not None)
        finally:
            self.node.destroy_client(cli)
            self.node.destroy_service(srv)

    @unittest.skipIf(
        get_rmw_implementation_identifier() == 'rmw_connextdds' and platform.system() == 'Windows',
        reason='Source timestamp not implemented for Connext on Windows')
    def test_service_timestamps(self) -> None:
        cli = self.node.create_client(GetParameters, 'get/parameters')
        srv = self.node.create_service(
            GetParameters, 'get/parameters',
            lambda request, response: response)
        try:
            self.assertTrue(cli.wait_for_service(timeout_sec=20))
            cli.call_async(GetParameters.Request())
            for i in range(5):
                with srv.handle:
                    result = srv.handle.service_take_request(srv.srv_type.Request)
                if result != (None, None):
                    request, header = result
                    assert header is not None
                    self.assertTrue(header is not None)
                    self.assertNotEqual(0, header.source_timestamp)
                    return
                else:
                    time.sleep(0.2)
            self.fail('Did not get a request in time')
        finally:
            self.node.destroy_client(cli)
            self.node.destroy_service(srv)

    def test_different_type_raises(self) -> None:
        cli = self.node.create_client(GetParameters, 'get/parameters')
        srv = self.node.create_service(
            GetParameters, 'get/parameters',
            lambda request, response: 'different response type')  # type: ignore
        try:
            with self.assertRaises(TypeError):
                cli.call('different request type')  # type: ignore
            with self.assertRaises(TypeError):
                cli.call_async('different request type')  # type: ignore
            self.assertTrue(cli.wait_for_service(timeout_sec=20))
            future = cli.call_async(GetParameters.Request())
            executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
            with self.assertRaises(TypeError):
                rclpy.spin_until_future_complete(self.node, future, executor=executor)
        finally:
            self.node.destroy_client(cli)
            self.node.destroy_service(srv)

    def test_get_service_name(self) -> None:
        test_service_name_list: TestServiceName = [
            # test_service_name, namespace, cli_args for remap, expected service name
            # No namespaces
            ('service', None, None, '/service'),
            ('example/service', None, None, '/example/service'),
            # Using service names with namespaces
            ('service', 'ns', None, '/ns/service'),
            ('example/service', 'ns', None, '/ns/example/service'),
            ('example/service', 'my/ns', None, '/my/ns/example/service'),
            ('example/service', '/my/ns', None, '/my/ns/example/service'),
            # Global service name
            ('/service', 'ns', None, '/service'),
            ('/example/service', 'ns', None, '/example/service')
        ]
        TestClient.do_test_service_name(test_service_name_list)

    def test_get_service_name_after_remapping(self) -> None:
        test_service_name_list: TestServiceName = [
            ('service', None, ['--ros-args', '--remap', 'service:=new_service'], '/new_service'),
            ('service', 'ns', ['--ros-args', '--remap', 'service:=new_service'],
             '/ns/new_service'),
            ('service', 'ns', ['--ros-args', '--remap', 'service:=example/new_service'],
             '/ns/example/new_service'),
            ('example/service', 'ns', ['--ros-args', '--remap', 'example/service:=new_service'],
             '/ns/new_service')
        ]
        TestClient.do_test_service_name(test_service_name_list)

    def test_sync_call(self) -> None:
        def _service(request: GetParameters.Request,
                     response: GetParameters.Response) -> GetParameters.Response:
            return response
        cli = self.node.create_client(GetParameters, 'get/parameters')
        srv = self.node.create_service(GetParameters, 'get/parameters', _service)
        try:
            self.assertTrue(cli.wait_for_service(timeout_sec=20))
            executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
            executor.add_node(self.node)
            executor_thread = threading.Thread(
                target=TestClient._spin_rclpy_node, args=(self.node, executor))
            executor_thread.start()
            # make sure thread has started to avoid exception via join()
            self.assertTrue(executor_thread.is_alive())
            result = cli.call(GetParameters.Request(), 0.5)
            self.assertTrue(result is not None)
            executor.shutdown()
            executor_thread.join()
        finally:
            self.node.destroy_client(cli)
            self.node.destroy_service(srv)

    def test_sync_call_timeout(self) -> None:
        def _service(request: GetParameters.Request,
                     response: GetParameters.Response) -> GetParameters.Response:
            time.sleep(1)
            return response
        cli = self.node.create_client(GetParameters, 'get/parameters')
        srv = self.node.create_service(GetParameters, 'get/parameters', _service)
        try:
            self.assertTrue(cli.wait_for_service(timeout_sec=20))
            executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
            executor.add_node(self.node)
            executor_thread = threading.Thread(
                target=TestClient._spin_rclpy_node, args=(self.node, executor))
            executor_thread.start()
            # make sure thread has started to avoid exception via join()
            self.assertTrue(executor_thread.is_alive())
            with self.assertRaises(TimeoutError):
                cli.call(GetParameters.Request(), 0.5)
        finally:
            executor.shutdown()
            executor_thread.join()
            self.node.destroy_client(cli)
            self.node.destroy_service(srv)

    def test_sync_call_context_manager(self) -> None:
        def _service(request: GetParameters.Request,
                     response: GetParameters.Response) -> GetParameters.Response:
            return response
        with self.node.create_client(GetParameters, 'get/parameters') as cli:
            with self.node.create_service(GetParameters, 'get/parameters', _service):
                self.assertTrue(cli.wait_for_service(timeout_sec=20))
                executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
                executor.add_node(self.node)
                executor_thread = threading.Thread(
                    target=TestClient._spin_rclpy_node, args=(self.node, executor))
                executor_thread.start()
                # make sure thread has started to avoid exception via join()
                self.assertTrue(executor_thread.is_alive())
                result = cli.call(GetParameters.Request(), 0.5)
                self.assertTrue(result is not None)
                executor.shutdown()
                executor_thread.join()

    def test_logger_name_is_equal_to_node_name(self) -> None:
        with self.node.create_client(GetParameters, 'get/parameters') as cli:
            self.assertEqual(cli.logger_name, 'TestClient')

    def test_client_direct_destroy(self) -> None:
        cli = self.node.create_client(Empty, '/test_direct_destroy')

        self.assertIn(cli, list(self.node.clients))
        cli.destroy()
        self.assertNotIn(cli, list(self.node.clients))
        cli.destroy()
        self.assertFalse(self.node.destroy_client(cli))


if __name__ == '__main__':
    unittest.main()
