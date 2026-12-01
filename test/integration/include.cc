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

////////////////////////////////////////////////////
/// Ensure that a file which includes itself is rejected with an error instead
/// of being read recursively until the stack or memory is exhausted.
TEST(Include, SelfReferentialInclude)
{
  // include_self_reference.sdf has an <include> whose uri resolves back to the
  // file itself through the uri path registered here.
  sdf::ParserConfig config;
  config.AddURIPath("file://", sdf::testing::TestFile("integration"));

  const std::string path = sdf::testing::TestFile(
      "integration", "include_self_reference.sdf");

  sdf::SDFPtr sdf(new sdf::SDF());
  ASSERT_TRUE(sdf::init(sdf, config));

  sdf::Errors errors;
  EXPECT_FALSE(sdf::readFile(path, config, sdf, errors));
  ASSERT_FALSE(errors.empty());

  bool foundFileReadError = false;
  for (const auto &error : errors)
  {
    if (error.Code() == sdf::ErrorCode::FILE_READ)
      foundFileReadError = true;
  }
  EXPECT_TRUE(foundFileReadError) << errors;
}
