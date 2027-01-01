# Copyright 2016 Open Source Robotics Foundation, Inc.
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

import subprocess
import sys
import textwrap
import threading

import pytest
import rclpy
from rclpy import signals
from rclpy.exceptions import NotInitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


def test_init() -> None:
    context = rclpy.context.Context()
    rclpy.init(context=context)
    assert context.ok()
    rclpy.shutdown(context=context)


def test_init_with_unknown_ros_args() -> None:
    from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy

    context = rclpy.context.Context()
    unknown_ros_args_error_pattern = r'\[\'unknown\'\]'
    with pytest.raises(_rclpy.UnknownROSArgsError, match=unknown_ros_args_error_pattern):
        rclpy.init(context=context, args=['--ros-args', 'unknown'])


def test_init_with_non_utf8_arguments() -> None:
    context = rclpy.context.Context()
    # Embed non decodable characters e.g. due to
    # wrong locale settings.
    # See PEP-383 for further reference.
    args = ['my-node.py', 'Ragnar\udcc3\udcb6k']
    with pytest.raises(UnicodeEncodeError):
        rclpy.init(context=context, args=args)


def test_init_shutdown_sequence() -> None:
    context = rclpy.context.Context()
    rclpy.init(context=context)
    assert context.ok()
    rclpy.shutdown(context=context)
    context = rclpy.context.Context()  # context cannot be reused but should not interfere
    rclpy.init(context=context)
    assert context.ok()
    rclpy.shutdown(context=context)

    # global
    rclpy.init()
    assert rclpy.ok()
    rclpy.shutdown()
    rclpy.init()
    assert rclpy.ok()
    rclpy.shutdown()


def test_double_init() -> None:
    context = rclpy.context.Context()
    rclpy.init(context=context)
    try:
        with pytest.raises(RuntimeError):
            rclpy.init(context=context)
    finally:
        rclpy.shutdown(context=context)


def test_double_shutdown() -> None:
    context = rclpy.context.Context()
    rclpy.init(context=context)
    assert context.ok()
    rclpy.shutdown(context=context)
    with pytest.raises(RuntimeError):
        rclpy.shutdown(context=context)


def test_create_node_without_init() -> None:
    context = rclpy.context.Context()
    with pytest.raises(NotInitializedException):
        rclpy.create_node('foo', context=context)


def test_init_with_domain_id() -> None:
    rclpy.init(domain_id=123)
    assert rclpy.get_default_context().get_domain_id() == 123
    rclpy.shutdown()
    context = rclpy.context.Context()
    rclpy.init(context=context, domain_id=123)
    assert context.get_domain_id() == 123
    rclpy.shutdown(context=context)


def test_signal_handlers() -> None:
    rclpy.init()
    assert SignalHandlerOptions.ALL == signals.get_current_signal_handlers_options()
    rclpy.shutdown()
    assert SignalHandlerOptions.NO == signals.get_current_signal_handlers_options()


def test_init_with_invalid_domain_id() -> None:
    with pytest.raises(RuntimeError):
        rclpy.init(domain_id=-1)


def test_managed_init() -> None:
    with rclpy.init(domain_id=123) as init:
        assert init.context.get_domain_id() == 123
        assert init.context.ok()


def test_shutdown_while_spinning_in_another_thread() -> None:
    # Shutting down shuts down the global executor, which waits for the spinning thread to exit.
    # That thread keeps calling Context.ok(), so shutdown must not hold the context lock meanwhile.
    def spin(node: Node) -> None:
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass  # Raised by spin() once the context is shut down.

    for _ in range(10):
        rclpy.init()
        node = rclpy.create_node('shutdown_while_spinning')
        spin_thread = threading.Thread(target=spin, args=(node,), daemon=True)
        spin_thread.start()
        # Daemon threads so a deadlock fails the test instead of hanging it.
        shutdown_thread = threading.Thread(target=rclpy.shutdown, daemon=True)
        shutdown_thread.start()
        shutdown_thread.join(timeout=10.0)
        assert not shutdown_thread.is_alive(), 'rclpy.shutdown() deadlocked'
        spin_thread.join(timeout=10.0)
        assert not spin_thread.is_alive()


def test_destroy_guard_conditions_while_handling_sigint() -> None:
    # Destroy guard conditions while the deferred signal handling thread triggers them.
    # In a subprocess because a failure is a segmentation fault.
    script = textwrap.dedent("""
        import signal

        import rclpy
        from rclpy.signals import SignalHandlerGuardCondition

        signal.signal(signal.SIGINT, lambda *_: None)
        rclpy.init()
        guard_conditions = [SignalHandlerGuardCondition() for _ in range(500)]
        signal.raise_signal(signal.SIGINT)
        while rclpy.ok():
            pass
        for guard_condition in reversed(guard_conditions):
            guard_condition.destroy()
    """)
    result = subprocess.run(
        [sys.executable, '-c', script], capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
