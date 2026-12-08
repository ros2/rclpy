# Copyright 2020 Open Source Robotics Foundation, Inc.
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

from typing import Generator

import pytest

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.publisher import Publisher
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSHistoryPolicy
from rclpy.qos import QoSLivelinessPolicy
from rclpy.qos import QoSPolicyKind
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy
from rclpy.qos_overriding_options import _declare_qos_parameters
from rclpy.qos_overriding_options import _get_qos_policy_parameter
from rclpy.qos_overriding_options import InvalidQosOverridesError
from rclpy.qos_overriding_options import QosCallbackResult
from rclpy.qos_overriding_options import QoSOverridingOptions
from test_msgs.msg import Empty


@pytest.fixture(autouse=True)
def init_shutdown() -> Generator[None, None, None]:
    rclpy.init()
    yield
    rclpy.shutdown()


def test_get_qos_policy_parameter() -> None:
    qos = QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
        lifespan=Duration(nanoseconds=1e3),
        deadline=Duration(nanoseconds=1e6),
        liveliness=QoSLivelinessPolicy.SYSTEM_DEFAULT,
        liveliness_lease_duration=Duration(nanoseconds=1e9)
        )
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.HISTORY)
    assert value == 'keep_last'
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.DEPTH)
    assert value == qos.depth
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.RELIABILITY)
    assert value == 'reliable'
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.DURABILITY)
    assert value == 'volatile'
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.LIFESPAN)
    assert value == qos.lifespan.nanoseconds
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.DEADLINE)
    assert value == qos.deadline.nanoseconds
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.LIVELINESS)
    assert value == 'system_default'
    value = _get_qos_policy_parameter(qos, QoSPolicyKind.LIVELINESS_LEASE_DURATION)
    assert value == qos.liveliness_lease_duration.nanoseconds


def test_declare_qos_parameters() -> None:
    node = Node('my_node')
    _declare_qos_parameters(
        Publisher, node, '/my_topic', QoSProfile(depth=10),
        QoSOverridingOptions.with_default_policies()
    )
    qos_overrides = node.get_parameters_by_prefix('qos_overrides')
    assert len(qos_overrides) == 3
    expected_params = (
        ('/my_topic.publisher.depth', 10),
        ('/my_topic.publisher.history', 'keep_last'),
        ('/my_topic.publisher.reliability', 'reliable'),
    )
    for actual, expected in zip(
        sorted(qos_overrides.items(), key=lambda x: x[0]), expected_params
    ):
        assert actual[0] == expected[0]  # same param name
        assert actual[1].value == expected[1]  # same param value


def test_declare_qos_parameters_with_overrides() -> None:
    node = Node('my_node', parameter_overrides=[
        Parameter('qos_overrides./my_topic.publisher.depth', value=100),
        Parameter('qos_overrides./my_topic.publisher.reliability', value='best_effort'),
    ])
    for i in range(2):  # try twice, the second time the parameters will be get and not declared
        _declare_qos_parameters(
            Publisher, node, '/my_topic', QoSProfile(depth=10),
            QoSOverridingOptions.with_default_policies()
        )
        qos_overrides = node.get_parameters_by_prefix('qos_overrides')
        assert len(qos_overrides) == 3
        expected_params = (
            ('/my_topic.publisher.depth', 100),
            ('/my_topic.publisher.history', 'keep_last'),
            ('/my_topic.publisher.reliability', 'best_effort'),
        )
        for actual, expected in zip(
            sorted(qos_overrides.items(), key=lambda x: x[0]), expected_params
        ):
            assert actual[0] == expected[0]  # same param name
            assert actual[1].value == expected[1]  # same param value


def test_declare_qos_parameters_with_happy_callback() -> None:
    def qos_validation_callback(qos: QoSProfile) -> QosCallbackResult:
        result = QosCallbackResult()
        result.successful = True
        return result

    node = Node('my_node')
    _declare_qos_parameters(
        Publisher, node, '/my_topic', QoSProfile(depth=10),
        QoSOverridingOptions.with_default_policies(callback=qos_validation_callback)
    )
    qos_overrides = node.get_parameters_by_prefix('qos_overrides')
    assert len(qos_overrides) == 3
    expected_params = (
        ('/my_topic.publisher.depth', 10),
        ('/my_topic.publisher.history', 'keep_last'),
        ('/my_topic.publisher.reliability', 'reliable'),
    )
    for actual, expected in zip(
        sorted(qos_overrides.items(), key=lambda x: x[0]), expected_params
    ):
        assert actual[0] == expected[0]  # same param name
        assert actual[1].value == expected[1]  # same param value


def test_declare_qos_parameters_with_unhappy_callback() -> None:
    def qos_validation_callback(qos: QoSProfile) -> QosCallbackResult:
        result = QosCallbackResult()
        result.successful = False
        result.reason = 'my_custom_error_message'
        return result

    node = Node('my_node')

    with pytest.raises(InvalidQosOverridesError) as err:
        _declare_qos_parameters(
            Publisher, node, '/my_topic', QoSProfile(depth=10),
            QoSOverridingOptions.with_default_policies(callback=qos_validation_callback)
        )
    assert 'my_custom_error_message' in str(err.value)


def test_declare_qos_parameters_with_id() -> None:
    node = Node('my_node')
    _declare_qos_parameters(
        Publisher, node, '/my_topic', QoSProfile(depth=10),
        QoSOverridingOptions.with_default_policies(entity_id='i_have_an_id')
    )
    qos_overrides = node.get_parameters_by_prefix('qos_overrides')
    assert len(qos_overrides) == 3
    expected_params = (
        ('/my_topic.publisher_i_have_an_id.depth', 10),
        ('/my_topic.publisher_i_have_an_id.history', 'keep_last'),
        ('/my_topic.publisher_i_have_an_id.reliability', 'reliable'),
    )
    for actual, expected in zip(
        sorted(qos_overrides.items(), key=lambda x: x[0]), expected_params
    ):
        assert actual[0] == expected[0]  # same param name
        assert actual[1].value == expected[1]  # same param value


def test_qos_overrides_do_not_modify_the_given_profile() -> None:
    node = Node(
        'my_node',
        parameter_overrides=[
            Parameter('qos_overrides./chatter.publisher.depth', value=1000),
            Parameter('qos_overrides./chatter.publisher.reliability', value='reliable'),
            Parameter('qos_overrides./chatter.subscription.depth', value=1000),
            Parameter('qos_overrides./chatter.subscription.reliability', value='reliable'),
        ]
    )
    original = QoSProfile(
        depth=qos_profile_sensor_data.depth,
        reliability=qos_profile_sensor_data.reliability,
        history=qos_profile_sensor_data.history,
        durability=qos_profile_sensor_data.durability,
    )
    assert qos_profile_sensor_data == original

    publisher = node.create_publisher(
        Empty, 'chatter', qos_profile_sensor_data,
        qos_overriding_options=QoSOverridingOptions.with_default_policies())
    subscription = node.create_subscription(
        Empty, 'chatter', lambda msg: None, qos_profile_sensor_data,
        qos_overriding_options=QoSOverridingOptions.with_default_policies())

    # The entities get the overridden QoS ...
    for entity in (publisher, subscription):
        assert entity.qos_profile.depth == 1000
        assert entity.qos_profile.reliability == QoSReliabilityPolicy.RELIABLE
    # ... but the profile passed by the caller (here a shared preset) is unchanged.
    assert qos_profile_sensor_data == original

    # Another entity created with the same preset and no overrides uses the preset values.
    other = node.create_publisher(Empty, 'other', qos_profile_sensor_data)
    assert other.qos_profile.depth == original.depth
    assert other.qos_profile.reliability == original.reliability
    node.destroy_node()
