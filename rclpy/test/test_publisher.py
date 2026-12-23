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

import time
from typing import List
from typing import Tuple
from typing import TYPE_CHECKING
import unittest

import rclpy
from rclpy.duration import Duration

import rclpy.node
from rclpy.serialization import serialize_message
from test_msgs.msg import BasicTypes

TEST_NODE_NAMESPACE = 'test_node_ns'

TEST_TOPIC = 'my_topic'
TEST_TOPIC_FROM = 'topic_from'
TEST_TOPIC_TO = 'topic_to'
TEST_FQN_TOPIC_FROM = '/original/my_ns/my_topic'
TEST_FQN_TOPIC_TO = '/remapped/another_ns/new_topic'


class TestPublisher(unittest.TestCase):

    if TYPE_CHECKING:
        context: rclpy.context.Context
        node: rclpy.node.Node
        node_with_ns: rclpy.node.Node

    @classmethod
    def setUp(cls) -> None:
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        cls.node = rclpy.create_node(
            'node',
            context=cls.context,
            cli_args=[
                '--ros-args', '-r', '{}:={}'.format(TEST_TOPIC_FROM, TEST_TOPIC_TO),
                '--ros-args', '-r', '{}:={}'.format(TEST_FQN_TOPIC_FROM, TEST_FQN_TOPIC_TO)
            ],
        )
        cls.node_with_ns = rclpy.create_node(
            'node_withns',
            context=cls.context,
            namespace=TEST_NODE_NAMESPACE,
        )

    @classmethod
    def tearDown(cls) -> None:
        cls.node.destroy_node()
        cls.node_with_ns.destroy_node()
        rclpy.shutdown(context=cls.context)

    @classmethod
    def do_test_topic_name(cls, test_topics: List[Tuple[str, str]], node: rclpy.node.Node) -> None:
        """
        Test the topic names of publishers created by the given node.

        The node will create publishers with topic in test_topics, and then test if
        the publisher's topic_name property is equal to the expected value.

        :param test_topics: A list of binary tuple in the form (topic, expected topic), the
            former will be passed to node.create_publisher and the latter will be compared
            with publisher.topic_name
        :param node: The node used to create the publisher. The node's namespace will have
            an effect on the publisher's topic_name.
        """
        for topic, target_topic in test_topics:
            publisher = node.create_publisher(BasicTypes, topic, 1)
            assert publisher.topic_name == target_topic
            publisher.destroy()

    def test_topic_name(self) -> None:
        test_topics = [
            (TEST_TOPIC, '/' + TEST_TOPIC),
            ('/' + TEST_TOPIC, '/' + TEST_TOPIC),
            ('/my_ns/' + TEST_TOPIC, '/my_ns/' + TEST_TOPIC),
            ('my_ns/' + TEST_TOPIC, '/my_ns/' + TEST_TOPIC),
        ]
        TestPublisher.do_test_topic_name(test_topics, self.node)

        # topics in a node which has a namespace
        test_topics = [
            (TEST_TOPIC, '/' + TEST_NODE_NAMESPACE + '/' + TEST_TOPIC),
            ('/' + TEST_TOPIC, '/' + TEST_TOPIC),
            ('/my_ns/' + TEST_TOPIC, '/my_ns/' + TEST_TOPIC),
            ('my_ns/' + TEST_TOPIC, '/' + TEST_NODE_NAMESPACE + '/my_ns/' + TEST_TOPIC),
        ]
        TestPublisher.do_test_topic_name(test_topics, self.node_with_ns)

    def test_topic_name_remapping(self) -> None:
        test_topics = [
            (TEST_TOPIC_FROM, '/' + TEST_TOPIC_TO),
            ('/' + TEST_TOPIC_FROM, '/' + TEST_TOPIC_TO),
            ('/my_ns/' + TEST_TOPIC_FROM, '/my_ns/' + TEST_TOPIC_FROM),
            ('my_ns/' + TEST_TOPIC_FROM, '/my_ns/' + TEST_TOPIC_FROM),
            (TEST_FQN_TOPIC_FROM, TEST_FQN_TOPIC_TO),
        ]
        TestPublisher.do_test_topic_name(test_topics, self.node)

    def test_wait_for_all_acked(self) -> None:
        qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.QoSReliabilityPolicy.RELIABLE)

        pub = self.node.create_publisher(BasicTypes, TEST_TOPIC, qos)
        sub = self.node.create_subscription(BasicTypes, TEST_TOPIC, lambda msg: print(msg), qos)

        max_seconds_to_wait = 5
        end_time = time.time() + max_seconds_to_wait
        while pub.get_subscription_count() != 1:
            time.sleep(0.05)
            assert time.time() <= end_time  # timeout waiting for pub/sub to discover each other
        assert pub.get_subscription_count() == 1

        basic_types_msg = BasicTypes()
        pub.publish(basic_types_msg)

        assert pub.wait_for_all_acked(Duration(seconds=max_seconds_to_wait))

        pub.destroy()
        sub.destroy()

    def test_logger_name_is_equal_to_node_name(self) -> None:
        with self.node.create_publisher(BasicTypes, TEST_TOPIC, 10) as pub:
            self.assertEqual(pub.logger_name, 'node')

    def test_direct_destroy(self) -> None:
        pub = self.node.create_publisher(BasicTypes, 'topic', 1)

        self.assertIn(pub, list(self.node.publishers))
        pub.destroy()
        self.assertNotIn(pub, list(self.node.publishers))
        pub.destroy()
        self.assertFalse(self.node.destroy_publisher(pub))


def test_publisher_context_manager() -> None:
    rclpy.init()
    try:
        with rclpy.create_node('pub_node', namespace='/pub_node_ns') as node:
            with node.create_publisher(BasicTypes, 'chatter', 1) as pub:
                assert pub.get_subscription_count() == 0

    finally:
        rclpy.shutdown()


def test_publish_after_context_shutdown_drops_the_message() -> None:
    context = rclpy.context.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('pub_node', context=context)
    try:
        pub = node.create_publisher(BasicTypes, 'chatter', 1)
        # Shut down only the rcl context, as the SIGINT and SIGTERM handler does.
        # The node and the publisher stay valid.
        assert context.handle is not None
        context.handle.shutdown()
        pub.publish(BasicTypes())
        pub.publish(serialize_message(BasicTypes()))
    finally:
        node.destroy_node()
        context.try_shutdown()


if __name__ == '__main__':
    unittest.main()
