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

#include <pybind11/pybind11.h>

#include <rcl/client.h>
#include <rcl/error_handling.h>
#include <rcl/graph.h>
#include <rcl/service_introspection.h>
#include <rosidl_runtime_c/service_type_support_struct.h>
#include <rmw/types.h>

#include <memory>
#include <string>
#include <utility>

#include "client.hpp"
#include "clock.hpp"
#include "exceptions.hpp"
#include "node.hpp"
#include "python_allocator.hpp"
#include "utils.hpp"
#include "wakeup_socket.hpp"
#include "events_executor/rcl_support.hpp"

namespace rclpy
{
using events_executor::RclEventCallbackTrampoline;

void
Client::destroy()
{
  try {
    clear_on_new_response_callback();
  } catch (const rclpy::RCLError &) {
  }
  rcl_client_.reset();
  node_.destroy();
}

Client::Client(
  Node & node, py::object pysrv_type, const std::string & service_name, py::object pyqos_profile)
: node_(node)
{
  srv_type_ = static_cast<rosidl_service_type_support_t *>(common_get_type_support(pysrv_type));
  if (nullptr == srv_type_) {
    throw py::error_already_set();
  }

  rcl_client_options_t client_ops = rcl_client_get_default_options();

  if (!pyqos_profile.is_none()) {
    client_ops.qos = pyqos_profile.cast<rmw_qos_profile_t>();
  }

  // Create a client
  rcl_client_ = std::shared_ptr<rcl_client_t>(
    PythonAllocator<rcl_client_t>().allocate(1),
    [node](rcl_client_t * client)
    {
      // Intentionally capture node by value so shared_ptr can be transferred to copies
      rcl_ret_t ret = rcl_client_fini(client, node.rcl_ptr());
      if (RCL_RET_OK != ret) {
        warn_fini_failure("client");
      }
      PythonAllocator<rcl_client_t>().deallocate(client, 1);
    });

  *rcl_client_ = rcl_get_zero_initialized_client();

  rcl_ret_t ret = rcl_client_init(
    rcl_client_.get(), node_.rcl_ptr(), srv_type_, service_name.c_str(), &client_ops);
  if (RCL_RET_OK != ret) {
    if (RCL_RET_SERVICE_NAME_INVALID == ret) {
      std::string error_text{"failed to create client due to invalid service name '"};
      error_text += service_name;
      error_text += "': ";
      error_text += rcl_get_error_string().str;
      rcl_reset_error();
      throw py::value_error(error_text);
    }
    throw RCLError("failed to create client");
  }
}

int64_t
Client::send_request(py::object pyrequest)
{
  auto raw_ros_request = convert_from_py(pyrequest);
  if (!raw_ros_request) {
    throw py::error_already_set();
  }

  int64_t sequence_number;
  rcl_ret_t ret = rcl_send_request(rcl_client_.get(), raw_ros_request.get(), &sequence_number);
  if (RCL_RET_OK != ret) {
    throw RCLError("failed to send request");
  }

  return sequence_number;
}

bool
Client::service_server_is_available()
{
  bool is_ready;
  rcl_ret_t ret = rcl_service_server_is_available(node_.rcl_ptr(), rcl_client_.get(), &is_ready);
  if (RCL_RET_OK != ret) {
    throw RCLError("failed to check service availability");
  }

  return is_ready;
}

bool
Client::wait_for_graph_change(int64_t timeout_nsec)
{
  return rclpy::wait_for_graph_change(node_, timeout_nsec);
}

py::tuple
Client::take_response(py::object pyresponse_type)
{
  auto taken_response = create_from_py(pyresponse_type);

  rmw_service_info_t header;

  py::tuple result_tuple(2);
  rcl_ret_t ret = rcl_take_response_with_info(
    rcl_client_.get(), &header, taken_response.get());
  if (ret == RCL_RET_CLIENT_TAKE_FAILED) {
    result_tuple[0] = py::none();
    result_tuple[1] = py::none();
    return result_tuple;
  }
  if (RCL_RET_OK != ret) {
    throw RCLError("encountered error when taking client response");
  }

  result_tuple[0] = header;
  result_tuple[1] = convert_to_py(taken_response.get(), pyresponse_type);

  return result_tuple;
}

void
Client::configure_introspection(
  Clock & clock, py::object pyqos_service_event_pub,
  rcl_service_introspection_state_t introspection_state)
{
  rcl_publisher_options_t pub_opts = rcl_publisher_get_default_options();
  pub_opts.qos =
    pyqos_service_event_pub.is_none() ? rcl_publisher_get_default_options().qos :
    pyqos_service_event_pub.cast<rmw_qos_profile_t>();

  rcl_ret_t ret = rcl_client_configure_service_introspection(
    rcl_client_.get(), node_.rcl_ptr(), clock.rcl_ptr(), srv_type_, pub_opts, introspection_state);

  if (RCL_RET_OK != ret) {
    throw RCLError("failed to configure client introspection");
  }
}

const char *
Client::get_service_name()
{
  return rcl_client_get_service_name(rcl_client_.get());
}

const char *
Client::get_logger_name() const
{
  const char * node_logger_name = rcl_node_get_logger_name(node_.rcl_ptr());
  if (!node_logger_name) {
    throw RCLError("Node logger name not set");
  }

  return node_logger_name;
}

void
Client::set_callback(
  rcl_event_callback_t callback,
  const void * user_data)
{
  rcl_ret_t ret = rcl_client_set_on_new_response_callback(
    rcl_client_.get(),
    callback,
    user_data);

  if (RCL_RET_OK != ret) {
    throw RCLError(std::string("Failed to set the on new response callback for client: ") +
      rcl_get_error_string().str);
  }
}

void
Client::set_on_new_response_callback(std::function<void(size_t)> callback)
{
  clear_on_new_response_callback();
  on_new_response_callback_ = std::move(callback);
  set_callback(
    RclEventCallbackTrampoline,
    static_cast<const void *>(&on_new_response_callback_));
}

void
Client::clear_on_new_response_callback()
{
  if (on_new_response_callback_) {
    set_callback(nullptr, nullptr);
    on_new_response_callback_ = nullptr;
  }
}

void
Client::set_on_new_response_wakeup(std::uintptr_t handle)
{
  set_on_new_response_callback([handle](size_t /*number_of_events*/) {send_wakeup_byte(handle);});
}

void
define_client(py::object module)
{
  py::class_<Client, Destroyable, std::shared_ptr<Client>>(module, "Client")
  .def(py::init<Node &, py::object, const std::string &, py::object>())
  .def_property_readonly(
    "service_name", &Client::get_service_name,
    "Get the name of the service")
  .def_property_readonly(
    "pointer", [](const Client & client) {
      return reinterpret_cast<size_t>(client.rcl_ptr());
    },
    "Get the address of the entity as an integer")
  .def(
    "send_request", &Client::send_request,
    "Send a request")
  .def(
    "service_server_is_available", &Client::service_server_is_available,
    "Return true if the service server is available")
  .def(
    "wait_for_graph_change", &Client::wait_for_graph_change,
    "Wait until the client's node sees the ROS graph change; false on timeout.")
  .def(
    "take_response", &Client::take_response,
    "Take a received response from an earlier request")
  .def(
    "configure_introspection", &Client::configure_introspection,
    "Configure whether introspection is enabled")
  .def(
    "get_logger_name", &Client::get_logger_name,
    "Get the name of the logger associated with the node of the client.")
  .def(
    "set_on_new_response_wakeup", &Client::set_on_new_response_wakeup,
    py::arg("handle"))
  .def("clear_on_new_response_callback", &Client::clear_on_new_response_callback);
}
}  // namespace rclpy
