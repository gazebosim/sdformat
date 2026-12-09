/*
 * Copyright 2015 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

#include <sstream>
#include <string>

#include <gtest/gtest.h>

#include "sdf/parser.hh"

#include "test_config.hh"

////////////////////////////////////////////////////
/// Ensure that include sdf descriptions can be overridden
TEST(Include, IncludeDescription)
{
  const std::string SDF_DESCRIPTION_PATH =
    sdf::testing::TestFile("integration", "include_description.sdf");

  std::ostringstream stream;
  std::string version = SDF_VERSION;
  stream
    << "<sdf version='" << version << "'>"
    << "  <pose>0 0 0 0 0 0</pose>"
    << "</sdf>";

  std::string filename = SDF_DESCRIPTION_PATH;

  sdf::SDFPtr sdf(new sdf::SDF());
  EXPECT_TRUE(sdf::initFile(filename, sdf));

  ASSERT_TRUE(sdf::readString(stream.str(), sdf));

  EXPECT_TRUE(sdf->Root()->HasElement("pose"));
  sdf::ElementPtr poseElem = sdf->Root()->GetElement("pose");
  EXPECT_EQ(poseElem->GetDescription(), "override");
}

namespace
{
/// \brief Helper to verify that reading a cyclic SDF file fails with a
/// FILE_READ error mentioning a cyclic <include>.
void expectCyclicIncludeRejected(const std::string &_sdfFilename)
{
  sdf::ParserConfig config;
  config.AddURIPath("file://", sdf::testing::TestFile("integration"));

  const std::string path = sdf::testing::TestFile(
      "integration", _sdfFilename);

  sdf::SDFPtr sdf(new sdf::SDF());
  ASSERT_TRUE(sdf::init(sdf, config));

  sdf::Errors errors;
  EXPECT_FALSE(sdf::readFile(path, config, sdf, errors));
  ASSERT_FALSE(errors.empty());

  bool foundCyclicError = false;
  for (const auto &error : errors)
  {
    if (error.Code() == sdf::ErrorCode::FILE_READ &&
        error.Message().find("Cyclic <include>") != std::string::npos)
    {
      foundCyclicError = true;
    }
  }
  EXPECT_TRUE(foundCyclicError) << errors;
}
}  // namespace

////////////////////////////////////////////////////
/// Ensure that a file which includes itself is rejected with an error instead
/// of being read recursively until the stack or memory is exhausted.
TEST(Include, SelfReferentialInclude)
{
  // include_self_reference.sdf has an <include> whose uri resolves back to the
  // file itself through the uri path registered here.
  expectCyclicIncludeRejected("include_self_reference.sdf");
}

////////////////////////////////////////////////////
/// Ensure that an indirect cycle (A -> B -> A) is rejected with an error.
TEST(Include, IndirectCyclicInclude)
{
  expectCyclicIncludeRejected("include_cycle_a.sdf");
}

////////////////////////////////////////////////////
/// Ensure that a non-canonical path (containing "..") to a self-referential
/// file is rejected on the first <include> hop rather than recursing once more.
TEST(Include, NonCanonicalSelfReferentialInclude)
{
  sdf::ParserConfig config;
  config.AddURIPath("file://", sdf::testing::TestFile("integration"));

  const std::string nonCanonicalPath = sdf::testing::TestFile(
      "integration", "..", "integration", "include_self_reference.sdf");

  sdf::SDFPtr sdf(new sdf::SDF());
  ASSERT_TRUE(sdf::init(sdf, config));

  sdf::Errors errors;
  EXPECT_FALSE(sdf::readFile(nonCanonicalPath, config, sdf, errors));

  int cyclicErrorCount = 0;
  int unableToReadCount = 0;
  for (const auto &error : errors)
  {
    if (error.Code() == sdf::ErrorCode::FILE_READ)
    {
      if (error.Message().find("Cyclic <include>") != std::string::npos)
        ++cyclicErrorCount;
      else if (error.Message().find("Unable to read file:") != std::string::npos)
        ++unableToReadCount;
    }
  }
  EXPECT_EQ(1, cyclicErrorCount) << errors;
  EXPECT_EQ(1, unableToReadCount) << errors;
}

////////////////////////////////////////////////////
/// Ensure that including the same file multiple times in non-cyclic siblings
/// succeeds (verifying g_filesBeingRead is cleaned up after each read).
TEST(Include, RepeatedNonCyclicInclude)
{
  sdf::ParserConfig config;
  config.AddURIPath("file://", sdf::testing::TestFile("integration"));

  sdf::SDFPtr sdf(new sdf::SDF());
  ASSERT_TRUE(sdf::init(sdf, config));

  const std::string xml = R"(
<?xml version="1.0" ?>
<sdf version="1.12">
  <world name="repeated_include">
    <include>
      <uri>file://include_diamond_leaf.sdf</uri>
      <name>leaf_1</name>
    </include>
    <include>
      <uri>file://include_diamond_leaf.sdf</uri>
      <name>leaf_2</name>
    </include>
  </world>
</sdf>)";

  sdf::Errors errors;
  EXPECT_TRUE(sdf::readString(xml, config, sdf, errors)) << errors;
  EXPECT_TRUE(errors.empty()) << errors;
}
