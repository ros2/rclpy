// Copyright 2021 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef RCLPY__NODE_HPP_
#define RCLPY__NODE_HPP_

#include <pybind11/pybind11.h>

#include <rcl/node.h>

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>

#include "context.hpp"
#include "destroyable.hpp"

namespace py = pybind11;

namespace rclpy
{
/// Lets one thread at a time wait on a node's graph guard condition.
/**
 * rcl_wait and rmw_wait do not allow one guard condition in two wait sets that are waited on at
 * the same time. The first thread to wait puts the guard condition in its wait set; any other
 * thread waits on `changed` instead, and is woken when that thread sees a change or stops
 * waiting, so that one of them can take over.
 */
struct GraphWaiter
{
  std::mutex mutex;
  std::condition_variable changed;
  bool waiting = false;
  uint64_t change_count = 0;
};

class Node : public Destroyable, public std::enable_shared_from_this<Node>
{
public:
  /// Create a node
  /**
   * Raises ValueError if the node name or namespace is invalid
   * Raises RCLError if the node could not be initialized for an unexpected reason
   * Raises RCLInvalidROSArgsError if the given CLI arguments could not be parsed
   * Raises UnknownROSArgsError if there are unknown CLI arguments given
   * Raises MemoryError if memory could not be allocated for the node
   *
   * \param[in] node_name name of the node to be created
   * \param[in] namespace_ namespace for the node
   * \param[in] context Context
   * \param[in] pycli_args a sequence of command line arguments for just this node, or None
   * \param[in] use_global_arguments if true then the node will also use cli arguments on context
   * \param[in] enable rosout if true then enable rosout logging
   * \param[in] rosout_qos_profile rmw_qos_profile_t object for rosout publisher.
   */
  Node(
    const char * node_name,
    const char * namespace_,
    Context & context,
    py::object pycli_args,
    bool use_global_arguments,
    bool enable_rosout,
    py::object rosout_qos_profile);

  /// Get the fully qualified name of the node.
  /**
   * Raises RCLError if name is not set
   *
   * \return String containing the fully qualified name of the node
   */
  const char *
  get_fully_qualified_name();

  /// Get the name of the logger associated with a node.
  /**
   * Raises RCLError if logger name is not set
   *
   * \return logger_name
   */
  const char *
  logger_name();

  /// Get the name of a node.
  /**
   * Raises RCLError if name is not set
   *
   * \return name of the node
   */
  const char *
  get_node_name();

  /// Get the namespace of a node.
  /**
   * Raises RCLError if namespace is not set
   *
   * \return namespace
   */
  const char *
  get_namespace();

  /// Returns the count of all the publishers known for that topic in the entire ROS graph.
  /**
   * Raises RCLError if an error occurs in rcl
   *
   * \param[in] topic_name Name of the topic to count the number of publishers
   * \return the count of all the publishers known for that topic in the entire ROS graph.
   */
  size_t
  get_count_publishers(const char * topic_name);

  /// Returns the count of all the subscribers known for that topic in the entire ROS graph
  /**
   * Raises RCLError if an error occurs in rcl
   *
   * \param[in] topic_name Name of the topic to count the number of subscribers
   * \return the count of all the subscribers known for that topic in the entire ROS graph
   */
  size_t
  get_count_subscribers(const char * topic_name);

  /// Returns the count of all the clients known for that service in the entire ROS graph
  /**
   * Raises RCLError if an error occurs in rcl
   *
   * \param[in] service_name Name of the service to count the number of clients
   * \return the count of all the clients known for that service in the entire ROS graph
   */
  size_t
  get_count_clients(const char * service_name);

  /// Returns the count of all the servers known for that service in the entire ROS graph
  /**
   * Raises RCLError if an error occurs in rcl
   *
   * \param[in] service_name Name of the service to count the number of servers
   * \return the count of all the servers known for that service in the entire ROS graph
   */
  size_t
  get_count_services(const char * service_name);

  /// Returns the count of all the action clients known for that action in the entire ROS graph
  /**
   * Raises RCLError if an error occurs in rcl
   *
   * \param[in] action_name Name of the action to count the number of action clients
   * \return the count of all the action clients known for that action in the entire ROS graph
   */
  size_t
  get_count_action_clients(const char * action_name);

  /// Returns the count of all the action servers known for that action in the entire ROS graph
  /**
   * Raises RCLError if an error occurs in rcl
   *
   * \param[in] action_name Name of the action to count the number of action servers
   * \return the count of all the action servers known for that action in the entire ROS graph
   */
  size_t
  get_count_action_servers(const char * action_name);

  /// Get the list of nodes discovered by the provided node
  /**
   * Raises RCLError if the names are unavailable.
   *
   * \return Python list of tuples where each tuple contains the two strings:
   *   the node name and node namespace
   */
  py::list
  get_node_names_and_namespaces();

  /// Get the list of nodes discovered by the provided node, with their respective enclaves.
  /**
   * Raises RCLError if the names are unavailable.
   *
   * \return Python list of tuples where each tuple contains three strings:
   *   node name, node namespace, and enclave.
   */
  py::list
  get_node_names_and_namespaces_with_enclaves();

  /// Get a list of parameters for the current node
  /**
   * Raises RCLError if any rcl function call fails
   * Raises AttributeError if pyparameter_cls doesn't have a 'Type' attribute
   * Raises RuntimeError if assumptions about rcl structures are violated
   *
   * \param[in] pyparameter_cls The rclpy.parameter.Parameter class object.
   * \return A dict mapping parameter names to rclpy.parameter.Parameter (may be empty).
   */
  py::dict
  get_parameters(py::object pyparameter_cls);

  /// Get rcl_node_t pointer
  rcl_node_t *
  rcl_ptr() const
  {
    return rcl_node_.get();
  }

  /// Wait until the ROS graph seen by this node changes, or until a timeout.
  /**
   * Waits on the node's graph guard condition, which the middleware triggers when an entity
   * anywhere in the graph appears or disappears.
   * Only one thread at a time has the guard condition in a wait set; other threads calling this
   * on the same node wait for that thread to report a change, or to stop waiting, and then one
   * of them takes its place.
   * The timeout is measured on the steady clock, so a paused sim clock does not stop it.
   * The GIL is released while waiting.
   *
   * Raises RCLError if the wait set cannot be set up or the wait fails.
   *
   * \param[in] timeout_nsec nanoseconds to wait; negative waits forever
   * \return True if the graph changed, False if the timeout expired first
   */
  bool
  wait_for_graph_change(int64_t timeout_nsec) const;

  /// Force an early destruction of this object
  void
  destroy() override;

private:
  /// Get the list of nodes discovered by the provided node
  /**
   * Raises RCLError if the names are unavailable.
   *
   * \param[in] get_enclaves specifies whether the output includes the enclaves names
   * \return Python list of tuples, containing:
   *  node name, node namespace, and
   *  enclave if `get_enclaves` is true.
   */
  py::list
  get_names_impl(bool get_enclaves);

  Context context_;
  std::shared_ptr<rcl_node_t> rcl_node_;
  // Clients keep their own copy of the Node, so the waiter is shared between copies like
  // rcl_node_ is.
  std::shared_ptr<GraphWaiter> graph_waiter_ = std::make_shared<GraphWaiter>();
};

void
define_node(py::object module);
}  // namespace rclpy
#endif  // RCLPY__NODE_HPP_
