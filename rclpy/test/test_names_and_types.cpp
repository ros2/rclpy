// Copyright 2026 Sudarshan Sridhar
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

#include <pybind11/embed.h>

#include <gtest/gtest.h>

#include <rcl/graph.h>
#include <rcl_action/graph.h>
#include <rcutils/allocator.h>
#include <rcutils/strdup.h>
#include <rcutils/types/string_array.h>
#include <rmw/service_endpoint_info.h>
#include <rmw/service_endpoint_info_array.h>
#include <rmw/topic_endpoint_info.h>
#include <rmw/topic_endpoint_info_array.h>

#include <string>

#include "utils.hpp"

namespace py = pybind11;

namespace
{

// Fill one entry of an initialized rcl_names_and_types_t with a name and a single type.
void
set_entry(
  rcl_names_and_types_t * names_and_types, size_t index, const char * name, const char * type,
  rcutils_allocator_t * allocator)
{
  names_and_types->names.data[index] = rcutils_strdup(name, *allocator);
  ASSERT_NE(nullptr, names_and_types->names.data[index]);
  ASSERT_EQ(
    RCUTILS_RET_OK, rcutils_string_array_init(&names_and_types->types[index], 1, allocator));
  names_and_types->types[index].data[0] = rcutils_strdup(type, *allocator);
  ASSERT_NE(nullptr, names_and_types->types[index].data[0]);
}

}  // namespace

// Names and types in the graph can come from any DDS participant on the domain, so they are
// not guaranteed to be valid UTF-8. One bad entry must not make the whole graph query fail.
TEST(test_names_and_types, invalid_utf8_does_not_break_conversion) {
  py::scoped_interpreter guard{};  // Start a Python interpreter

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  rcl_names_and_types_t names_and_types = rcl_get_zero_initialized_names_and_types();
  ASSERT_EQ(RCL_RET_OK, rcl_names_and_types_init(&names_and_types, 2, &allocator));

  ASSERT_NO_FATAL_FAILURE(
    set_entry(&names_and_types, 0, "/chatter", "std_msgs/msg/String", &allocator));
  ASSERT_NO_FATAL_FAILURE(
    set_entry(&names_and_types, 1, "/bad_\xff\xfe_topic", "bad_msgs/msg/\xff" "Bad", &allocator));

  py::list result;
  try {
    result = rclpy::convert_to_py_names_and_types(&names_and_types);
  } catch (const py::error_already_set & e) {
    ADD_FAILURE() << "conversion raised: " << e.what();
  }
  EXPECT_EQ(RCL_RET_OK, rcl_names_and_types_fini(&names_and_types));
  ASSERT_EQ(2u, result.size());

  auto good = result[0].cast<py::tuple>();
  EXPECT_EQ("/chatter", good[0].cast<std::string>());
  auto good_types = good[1].cast<py::list>();
  ASSERT_EQ(1u, good_types.size());
  EXPECT_EQ("std_msgs/msg/String", good_types[0].cast<std::string>());

  // Invalid bytes are replaced with U+FFFD, the same way rosidl_generator_py decodes strings.
  auto bad = result[1].cast<py::tuple>();
  EXPECT_EQ("/bad_\xef\xbf\xbd\xef\xbf\xbd_topic", bad[0].cast<std::string>());
  auto bad_types = bad[1].cast<py::list>();
  ASSERT_EQ(1u, bad_types.size());
  EXPECT_EQ("bad_msgs/msg/\xef\xbf\xbd" "Bad", bad_types[0].cast<std::string>());
}

namespace
{

// convert_to_qos_dict() builds rclpy.duration.Duration objects, and the real module needs the
// compiled rclpy extension. The strings under test do not depend on it, so a stand-in is enough.
void
stub_rclpy_duration()
{
  py::exec(
    R"(
import sys
import types

rclpy = types.ModuleType('rclpy')
duration = types.ModuleType('rclpy.duration')


class Duration:

    def __init__(self, *, seconds=0, nanoseconds=0):
        self.seconds = seconds
        self.nanoseconds = nanoseconds


duration.Duration = Duration
rclpy.duration = duration
sys.modules['rclpy'] = rclpy
sys.modules['rclpy.duration'] = duration
)");
}

const char kBadNodeName[] = "bad_\xff_node";
const char kBadNamespace[] = "/bad_\xfe_ns";
const char kBadType[] = "bad_msgs/msg/\xff" "Bad";
const char kBadEnclave[] = "/bad_\xff_enclave";

const char kReplacedNodeName[] = "bad_\xef\xbf\xbd_node";
const char kReplacedNamespace[] = "/bad_\xef\xbf\xbd_ns";
const char kReplacedType[] = "bad_msgs/msg/\xef\xbf\xbd" "Bad";
const char kReplacedEnclave[] = "/bad_\xef\xbf\xbd_enclave";

}  // namespace

TEST(test_names_and_types, invalid_utf8_in_topic_endpoint_info) {
  py::scoped_interpreter guard{};  // Start a Python interpreter
  stub_rclpy_duration();

  rmw_topic_endpoint_info_t info = rmw_get_zero_initialized_topic_endpoint_info();
  info.node_name = kBadNodeName;
  info.node_namespace = kBadNamespace;
  info.topic_type = kBadType;
  rmw_topic_endpoint_info_array_t info_array = rmw_get_zero_initialized_topic_endpoint_info_array();
  info_array.size = 1;
  info_array.info_array = &info;

  py::list result;
  try {
    result = rclpy::convert_to_py_topic_endpoint_info_list(&info_array);
  } catch (const py::error_already_set & e) {
    ADD_FAILURE() << "conversion raised: " << e.what();
  }
  ASSERT_EQ(1u, result.size());
  auto endpoint = result[0].cast<py::dict>();
  EXPECT_EQ(kReplacedNodeName, endpoint["node_name"].cast<std::string>());
  EXPECT_EQ(kReplacedNamespace, endpoint["node_namespace"].cast<std::string>());
  EXPECT_EQ(kReplacedType, endpoint["topic_type"].cast<std::string>());
}

TEST(test_names_and_types, invalid_utf8_in_service_endpoint_info) {
  py::scoped_interpreter guard{};  // Start a Python interpreter
  stub_rclpy_duration();

  rmw_service_endpoint_info_t info = rmw_get_zero_initialized_service_endpoint_info();
  info.node_name = kBadNodeName;
  info.node_namespace = kBadNamespace;
  info.service_type = kBadType;
  rmw_service_endpoint_info_array_t info_array =
    rmw_get_zero_initialized_service_endpoint_info_array();
  info_array.size = 1;
  info_array.info_array = &info;

  py::list result;
  try {
    result = rclpy::convert_to_py_service_endpoint_info_list(&info_array);
  } catch (const py::error_already_set & e) {
    ADD_FAILURE() << "conversion raised: " << e.what();
  }
  ASSERT_EQ(1u, result.size());
  auto endpoint = result[0].cast<py::dict>();
  EXPECT_EQ(kReplacedNodeName, endpoint["node_name"].cast<std::string>());
  EXPECT_EQ(kReplacedNamespace, endpoint["node_namespace"].cast<std::string>());
  EXPECT_EQ(kReplacedType, endpoint["service_type"].cast<std::string>());
}

// Action endpoint info is built from the topic and service endpoint conversions above.
TEST(test_names_and_types, invalid_utf8_in_action_endpoint_info) {
  py::scoped_interpreter guard{};  // Start a Python interpreter
  stub_rclpy_duration();

  rcl_action_endpoint_info_t info{};
  info.goal_service_info = rmw_get_zero_initialized_service_endpoint_info();
  info.goal_service_info.node_name = kBadNodeName;
  info.goal_service_info.node_namespace = kBadNamespace;
  info.goal_service_info.service_type = kBadType;
  info.cancel_service_info = rmw_get_zero_initialized_service_endpoint_info();
  info.result_service_info = rmw_get_zero_initialized_service_endpoint_info();
  info.feedback_topic_info = rmw_get_zero_initialized_topic_endpoint_info();
  info.feedback_topic_info.node_name = kBadNodeName;
  info.feedback_topic_info.node_namespace = kBadNamespace;
  info.feedback_topic_info.topic_type = kBadType;
  info.status_topic_info = rmw_get_zero_initialized_topic_endpoint_info();
  rcl_action_endpoint_info_array_t info_array{};
  info_array.size = 1;
  info_array.info_array = &info;

  py::list result;
  try {
    result = rclpy::convert_to_py_action_endpoint_info_list(&info_array);
  } catch (const py::error_already_set & e) {
    ADD_FAILURE() << "conversion raised: " << e.what();
  }
  ASSERT_EQ(1u, result.size());
  auto endpoint = result[0].cast<py::dict>();
  auto goal = endpoint["goal_service_info"].cast<py::dict>();
  EXPECT_EQ(kReplacedNodeName, goal["node_name"].cast<std::string>());
  EXPECT_EQ(kReplacedNamespace, goal["node_namespace"].cast<std::string>());
  EXPECT_EQ(kReplacedType, goal["service_type"].cast<std::string>());
  auto feedback = endpoint["feedback_topic_info"].cast<py::dict>();
  EXPECT_EQ(kReplacedNodeName, feedback["node_name"].cast<std::string>());
  EXPECT_EQ(kReplacedNamespace, feedback["node_namespace"].cast<std::string>());
  EXPECT_EQ(kReplacedType, feedback["topic_type"].cast<std::string>());
  EXPECT_TRUE(endpoint["cancel_service_info"].is_none());
}

TEST(test_names_and_types, invalid_utf8_in_node_names) {
  py::scoped_interpreter guard{};  // Start a Python interpreter

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  rcutils_string_array_t node_names = rcutils_get_zero_initialized_string_array();
  rcutils_string_array_t node_namespaces = rcutils_get_zero_initialized_string_array();
  rcutils_string_array_t enclaves = rcutils_get_zero_initialized_string_array();
  ASSERT_EQ(RCUTILS_RET_OK, rcutils_string_array_init(&node_names, 1, &allocator));
  ASSERT_EQ(RCUTILS_RET_OK, rcutils_string_array_init(&node_namespaces, 1, &allocator));
  ASSERT_EQ(RCUTILS_RET_OK, rcutils_string_array_init(&enclaves, 1, &allocator));
  node_names.data[0] = rcutils_strdup(kBadNodeName, allocator);
  node_namespaces.data[0] = rcutils_strdup(kBadNamespace, allocator);
  enclaves.data[0] = rcutils_strdup(kBadEnclave, allocator);
  ASSERT_NE(nullptr, node_names.data[0]);
  ASSERT_NE(nullptr, node_namespaces.data[0]);
  ASSERT_NE(nullptr, enclaves.data[0]);

  py::list with_enclaves;
  py::list without_enclaves;
  try {
    with_enclaves = rclpy::convert_to_py_node_names_and_namespaces(
      &node_names, &node_namespaces, &enclaves);
    without_enclaves = rclpy::convert_to_py_node_names_and_namespaces(
      &node_names, &node_namespaces, nullptr);
  } catch (const py::error_already_set & e) {
    ADD_FAILURE() << "conversion raised: " << e.what();
  }
  EXPECT_EQ(RCUTILS_RET_OK, rcutils_string_array_fini(&node_names));
  EXPECT_EQ(RCUTILS_RET_OK, rcutils_string_array_fini(&node_namespaces));
  EXPECT_EQ(RCUTILS_RET_OK, rcutils_string_array_fini(&enclaves));

  ASSERT_EQ(1u, with_enclaves.size());
  auto node = with_enclaves[0].cast<py::tuple>();
  ASSERT_EQ(3u, node.size());
  EXPECT_EQ(kReplacedNodeName, node[0].cast<std::string>());
  EXPECT_EQ(kReplacedNamespace, node[1].cast<std::string>());
  EXPECT_EQ(kReplacedEnclave, node[2].cast<std::string>());

  ASSERT_EQ(1u, without_enclaves.size());
  node = without_enclaves[0].cast<py::tuple>();
  ASSERT_EQ(2u, node.size());
  EXPECT_EQ(kReplacedNodeName, node[0].cast<std::string>());
  EXPECT_EQ(kReplacedNamespace, node[1].cast<std::string>());
}
