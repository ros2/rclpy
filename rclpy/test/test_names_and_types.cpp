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
#include <rcutils/allocator.h>
#include <rcutils/strdup.h>
#include <rcutils/types/string_array.h>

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
