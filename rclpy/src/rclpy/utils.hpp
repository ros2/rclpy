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

#ifndef RCLPY__UTILS_HPP_
#define RCLPY__UTILS_HPP_

#include <pybind11/pybind11.h>

#include <rcl/arguments.h>
#include <rcl/graph.h>  // rcl_names_and_types_t
#include <rcl_action/graph.h>  // rcl_action_endpoint_info_array_t
#include <rcutils/types/string_array.h>
#include <rmw/topic_endpoint_info.h>
#include <rmw/types.h>

#include <memory>

#include "publisher.hpp"

namespace py = pybind11;

namespace rclpy
{

typedef void destroy_ros_message_function (void *);

/// Convert a C rcl_names_and_types_t into a Python list.
/**
 * \param[in] topic_names_and_types The names and types struct to convert.
 * \return List of tuples, where the first element of each tuple is a string
 *   for the name and the second element is a list of strings for the types.
 */
py::list
convert_to_py_names_and_types(const rcl_names_and_types_t * topic_names_and_types);

/// Decode a string from the graph as UTF-8, replacing invalid bytes with U+FFFD.
/**
 * Names, namespaces, types and enclaves in the graph can come from any participant on the
 * DDS domain, so they are not guaranteed to be valid UTF-8.
 * Decoding them strictly would make the whole graph query raise because of one bad entry.
 *
 * \param[in] value Null terminated string to decode.
 * \return Python string.
 */
py::str
decode_graph_string(const char * value);

/// Convert C arrays of node names, namespaces and optionally enclaves into a Python list.
/**
 * \param[in] node_names The node names.
 * \param[in] node_namespaces The node namespaces, same size as node_names.
 * \param[in] enclaves The node enclaves, same size as node_names, or nullptr to leave them out.
 * \return List of (name, namespace) tuples, or (name, namespace, enclave) tuples
 *   if enclaves is not nullptr.
 */
py::list
convert_to_py_node_names_and_namespaces(
  const rcutils_string_array_t * node_names,
  const rcutils_string_array_t * node_namespaces,
  const rcutils_string_array_t * enclaves);

/// Get the type support structure for a Python ROS message type.
/**
 * \param[in] pymessage The Python ROS message type.
 * \return The type support structure or NULL if an error occurred.
 */
void *
common_get_type_support(py::object pymessage);

/// Create the equivalent ROS message C type instance for a given Python type.
/**
* Raises AttributeError if \p pyclass is missing a required attribute.
*
* \param[in] pyclass ROS message Python type to extract typesupport data from.
* \return a ROS message C type instance.
*/
std::unique_ptr<void, destroy_ros_message_function *>
create_from_py(py::object pyclass);

/// Convert a ROS message from a Python type to a C type.
/**
 * Raises AttributeError if the Python message type is missing a required attribute.
 *
 * \param[in] pyclass ROS message Python type to extract data from.
 * \return unique pointer with the C version of the input ROS message.
 */
std::unique_ptr<void, destroy_ros_message_function *>
convert_from_py(py::object pyclass);

/// Convert a ROS message from a C type to a Python type.
/**
 * Raises AttributeError if \p pyclass is missing a required attribute.
 *
 * \param[in] message ROS message C type instance to be converted.
 * \param[in] pyclass ROS message Python type to convert to.
 * \return an instance of \p pyclass.
 */
py::object
convert_to_py(void * message, py::object pyclass);

/// Return the identifier of the current rmw_implementation
/**
 * \return string containing the identifier of the current rmw_implementation
 */
const char *
get_rmw_implementation_identifier();

/// Manually assert that an entity is alive.
/**
 * When using RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC, the application must
 * call this function at least as often as the qos policy
 * liveliness_lease_duration. The passed entity can be a Publisher.
 *
 * Raises RCLError on failure to assert liveliness
 * Raises TypeError if passed object is not a valid Publisher
 *
 * \param[in] publisher A capsule containing an rcl_publisher_t
 * \return None
 */
void
assert_liveliness(rclpy::Publisher * publisher);

/// Remove ROS specific args from a list of args.
/**
 * Raises RCLInvalidROSArgsError if args contains invalid ROS arguments
 * Raises RCLError on failure of parsing arguments or object cleanup
 * Raises ValueError if number of arguments exceeds limit
 * Raises UnparsedROSArgsError if ROS arguments are not fully parsed
 *
 * \param[in] pycli_args A list of strings
 * \return Parsed list of strings
 */
py::list
remove_ros_args(py::object pycli_args);

/// Throw UnparsedROSArgsError with a message saying which args are unparsed.
void
throw_if_unparsed_ros_args(py::list pyargs, const rcl_arguments_t & rcl_args);

/// Fetch a predefined qos_profile from rcl_action and convert it to a Python QoSProfile object.
/**
 * Raises RuntimeError if the QoS profile is unknown.
 *
 * This function takes a string defining a rmw_qos_profile_t and returns the
 * corresponding Python QoSProfile object.
 * \param[in] rmw_profile String with the name of the profile to load.
 * \return QoSProfile object.
 */
py::dict
rclpy_action_get_rmw_qos_profile(const char * rmw_profile);

/// Convert a C rmw_topic_endpoint_info_array_t into a Python list.
/**
 * Raises RuntimeError if the rmw_profile profile is null.
 *
 * \param[in] info_array a pointer to a rmw_topic_endpoint_info_array_t
 * \return Python list
 */
py::list
convert_to_py_topic_endpoint_info_list(const rmw_topic_endpoint_info_array_t * info_array);

/// Convert a C rmw_service_endpoint_info_array_t into a Python list.
/**
 * Raises RuntimeError if the rmw_profile profile is null.
 *
 * \param[in] info_array a pointer to a rmw_service_endpoint_info_array_t
 * \return Python list
 */
py::list
convert_to_py_service_endpoint_info_list(const rmw_service_endpoint_info_array_t * info_array);

/// Convert a C rcl_action_endpoint_info_array_t into a Python list.
/**
 * Raises RuntimeError if the info_array is null.
 *
 * Each entry of the returned list is a dictionary aggregating the endpoint
 * information of all the underlying entities of one action client or one
 * action server (goal, cancel, and result services and feedback and status
 * topics).
 * Sub-entities that have not been discovered are represented as None.
 *
 * \param[in] info_array a pointer to a rcl_action_endpoint_info_array_t
 * \return Python list
 */
py::list
convert_to_py_action_endpoint_info_list(const rcl_action_endpoint_info_array_t * info_array);

/// Convert a C rmw_qos_profile_t into a Python dictionary with qos profile args.
/**
 * \param[in] qos_profile Pointer to a rmw_qos_profile_t to convert
 * \return Python dictionary
 */
py::dict
convert_to_qos_dict(const rmw_qos_profile_t * qos_profile);

/// Convert a C rosidl_type_hash_t into a Python dictionary.
/**
 * \param[in] type_hash Pointer to a rosidl_type_hash_t to convert
 * \return Python dictionary
 */
py::dict
convert_to_type_hash_dict(const rosidl_type_hash_t * type_hash);

/// Issue a Python RuntimeWarning for an rcl fini failure and reset the rcl error.
/**
 * Intended for use inside shared_ptr deleters where throwing is not safe.
 * Emits a warning of the form "Failed to fini <entity_name>: <rcl error string>".
 *
 * \param[in] entity_name Name of the entity whose finalization failed.
 */
void
warn_fini_failure(const char * entity_name);
}  // namespace rclpy

#endif  // RCLPY__UTILS_HPP_
