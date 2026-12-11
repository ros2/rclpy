# Copyright 2022 Sony Group Corporation.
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

import unittest

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import DescribeParameters
from rcl_interfaces.srv import GetParameters
import rclpy
import rclpy.context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_services_default


class TestParameterService(unittest.TestCase):

    def setUp(self) -> None:
        self.context = rclpy.context.Context()
        rclpy.init(context=self.context)
        self.test_node = rclpy.create_node(
            'test_parameter_service',
            namespace='/rclpy',
            context=self.context)

        self.get_parameter_client = self.test_node.create_client(
            GetParameters, '/rclpy/test_parameter_service/get_parameters',
            qos_profile=qos_profile_services_default
        )

        self.describe_parameters_client = \
            self.test_node.create_client(
                DescribeParameters,
                '/rclpy/test_parameter_service/describe_parameters',
                qos_profile=qos_profile_services_default)

        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.test_node)

    def tearDown(self) -> None:
        self.executor.shutdown()
        self.test_node.destroy_node()
        rclpy.shutdown(context=self.context)

    def test_get_uninitialized_parameter(self) -> None:
        self.test_node.declare_parameter('uninitialized_parameter', Parameter.Type.STRING)

        # The type in description should be STRING
        descr_request = DescribeParameters.Request()
        descr_request.names = ['uninitialized_parameter']
        descr_future = self.describe_parameters_client.call_async(descr_request)
        self.executor.spin_until_future_complete(descr_future)
        descr_results = descr_future.result()
        assert descr_results is not None
        assert len(descr_results.descriptors) == 1
        assert descr_results.descriptors[0].type == ParameterType.PARAMETER_STRING
        assert descr_results.descriptors[0].name == 'uninitialized_parameter'

        # The value should be not set
        get_request = GetParameters.Request()
        get_request.names = ['uninitialized_parameter']
        get_future = self.get_parameter_client.call_async(get_request)
        self.executor.spin_until_future_complete(get_future)
        get_results = get_future.result()
        assert get_results is not None
        assert [v.type for v in get_results.values] == [ParameterType.PARAMETER_NOT_SET]

    def test_uninitialized_parameter_does_not_hide_others(self) -> None:
        self.test_node.declare_parameter('first', 1)
        self.test_node.declare_parameter('uninitialized_parameter', Parameter.Type.STRING)
        self.test_node.declare_parameter('last', 'value')

        get_request = GetParameters.Request()
        get_request.names = ['first', 'uninitialized_parameter', 'last']
        get_future = self.get_parameter_client.call_async(get_request)
        self.executor.spin_until_future_complete(get_future)
        get_results = get_future.result()
        assert get_results is not None
        assert [v.type for v in get_results.values] == [
            ParameterType.PARAMETER_INTEGER,
            ParameterType.PARAMETER_NOT_SET,
            ParameterType.PARAMETER_STRING,
        ]
        assert get_results.values[0].integer_value == 1
        assert get_results.values[2].string_value == 'value'


if __name__ == '__main__':
    unittest.main()
