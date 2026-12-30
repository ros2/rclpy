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

import os
import sys
import threading
import time
from typing import Callable
from typing import List
from typing import Optional
from typing import Sequence
from typing import Set

import ament_index_python

from rclpy.constants import S_TO_NS
from rclpy.context import Context

g_default_context = None
g_context_lock = threading.Lock()


def get_default_context(*, shutting_down: bool = False) -> Context:
    """Return the global default context singleton."""
    with g_context_lock:
        global g_default_context
        if g_default_context is None:
            g_default_context = Context()
        if shutting_down:
            old_context = g_default_context
            g_default_context = None
            return old_context
        return g_default_context


def remove_ros_args(args: Optional[Sequence[str]] = None) -> List[str]:
    """
    Return a list of only the non-ROS command line arguments.

    :param args: A list of command line arguments to filter from. If None then
        ``sys.argv`` is used instead.
    :returns: A list of all command line arguments that are not used by ROS.
    """
    # imported locally to avoid loading extensions on module import
    from rclpy.impl.implementation_singleton import rclpy_implementation
    return rclpy_implementation.rclpy_remove_ros_args(
        args if args is not None else sys.argv)


def ok(*, context: Optional[Context] = None) -> bool:
    """
    Return ``True`` if the given ``Context`` is initialized and not shut down.

    :param context: a ``Context`` to check, else the global default context is
        used.
    :return: ``True`` if the context is valid.
    """
    if context is None:
        context = get_default_context()
    return context.ok()


def shutdown(*, context: Optional[Context] = None) -> None:
    """
    Shutdown the given ``Context``.

    :param context: a ``Context`` to check, else the global default context is
        used.
    """
    if context is None:
        context = get_default_context(shutting_down=True)
    context.shutdown()


def try_shutdown(*, context: Optional[Context] = None) -> None:
    """
    Shutdown the given ``Context`` if not already shutdown.

    :param context: a ``Context`` to check, else the global default context is
        used.
    """
    global g_default_context
    if context is None:
        # Replace the default context with a new one if shutdown was successful
        # or if the context was already shutdown.
        with g_context_lock:
            if g_default_context is None:
                g_default_context = Context()
            g_default_context.try_shutdown()
            if not g_default_context.ok():
                g_default_context = None
    else:
        context.try_shutdown()


def get_rmw_implementation_identifier() -> str:
    """Return the identifier of the current RMW implementation."""
    # imported locally to avoid loading extensions on module import
    from rclpy.impl.implementation_singleton import rclpy_implementation
    return rclpy_implementation.rclpy_get_rmw_implementation_identifier()


def get_available_rmw_implementations() -> Set[str]:
    """
    Return the set of all available RMW implementations as registered in the ament index.

    The result can be overridden by setting an environment variable named
    ``RMW_IMPLEMENTATIONS``.
    The variable can contain RMW implementation names separated by the platform
    specific path separator.

    :raises RuntimeError: if the environment variable includes a missing RMW implementation.
    """
    available_rmw_implementations_dictionary = ament_index_python.get_resources(
        'rmw_typesupport')
    available_rmw_implementations = {
        name for name in available_rmw_implementations_dictionary
        if name != 'rmw_implementation'}

    # filter by implementations in environment variable if provided
    rmw_implementations = os.environ.get('RMW_IMPLEMENTATIONS')
    if rmw_implementations:
        rmw_implementations_array = rmw_implementations.split(os.pathsep)
        missing_rmw_implementations = set(rmw_implementations_array) - \
            available_rmw_implementations
        if missing_rmw_implementations:
            # TODO(sloretz) function name suggests to me it would return available ones even
            # if some were missing.
            raise RuntimeError(
                f'The RMW implementations {missing_rmw_implementations} '
                "specified in 'RMW_IMPLEMENTATIONS' are not available (" +
                ', '.join(sorted(available_rmw_implementations)) + ')')
        available_rmw_implementations = {
            name for name in available_rmw_implementations
            if name in rmw_implementations}

    return available_rmw_implementations


def timeout_sec_to_nsec(timeout_sec: Optional[float]) -> int:
    """
    Convert timeout in seconds to rcl compatible timeout in nanoseconds.

    Python tends to use floating point numbers in seconds for timeouts. This utility converts a
    python-style timeout to an integer in nanoseconds that can be used by ``rcl_wait``.

    :param timeout_sec: Seconds to wait. Block forever if None or negative. Don't wait if < 1ns
    :returns: rcl_wait compatible timeout in nanoseconds
    """
    if timeout_sec is None or timeout_sec < 0:
        # Block forever
        return -1
    else:
        # wait for given time
        return int(float(timeout_sec) * S_TO_NS)


# A middleware can report a server ready a little after the graph event for it, and no further
# event may follow, so each wait on the graph is cut to this many seconds before readiness is
# checked again. rclcpp's ClientBase::wait_for_service_nanoseconds caps its waits at 100 ms for the
# same reason.
_GRAPH_WAIT_SLICE_SEC = 0.1


def _wait_for_graph_ready(
    is_ready: Callable[[], bool],
    wait_for_graph_change: Callable[[int], bool],
    context: Context,
    timeout_sec: Optional[float],
) -> bool:
    """
    Wait until ``is_ready()`` is true, checking again each time the ROS graph changes.

    The timeout runs on steady time, so a server that is already up is still noticed when
    ``use_sim_time`` is set and the simulation clock is paused.

    :param is_ready: Returns ``True`` once what is waited for is in the graph.
    :param wait_for_graph_change: Blocks for at most the given nanoseconds, returning early when
        the graph changes.
    :param context: Stop waiting once this context is shut down.
    :param timeout_sec: Seconds to wait. If ``None``, then wait forever.
    :return: ``is_ready()`` when the wait ends.
    """
    # On Windows with CPython < 3.13, monotonic() ticks every ~15.6 ms and can end this loop a
    # tick early; perf_counter() is steady and fine-grained everywhere, as in
    # Executor.spin_until_future_complete.
    deadline = None if timeout_sec is None else time.perf_counter() + timeout_sec
    while context.ok() and not is_ready():
        wait_sec = _GRAPH_WAIT_SLICE_SEC
        if deadline is not None:
            remaining_sec = deadline - time.perf_counter()
            if remaining_sec <= 0.0:
                break
            wait_sec = min(wait_sec, remaining_sec)
        wait_for_graph_change(timeout_sec_to_nsec(wait_sec))
    return is_ready()
