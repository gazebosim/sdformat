/*
 * Copyright 2012 Open Source Robotics Foundation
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

#include <gtest/gtest.h>
#include <array>
#include <sstream>
#include "sdf/Exception.hh"
#include "sdf/Filesystem.hh"
#include "sdf/ParserConfig.hh"

#include "Converter.hh"
#include "test_utils.hh"
#include "XmlUtils.hh"

#include "test_config.hh"

////////////////////////////////////////////////////
/// Set up an xml string for testing
std::string getXmlString()
{
  std::stringstream stream;
  stream << "<elemA attrA='A'>"
         << "  <elemB attrB='B'>"
         << "    <elemC attrC='C'>"
         << "      <elemD>D</elemD>"
         << "    </elemC>"
         << "  </elemB>"
         << "</elemA>";
  return stream.str();
}

////////////////////////////////////////////////////
/// Set up an xml string with a repeated element for testing
std::string getRepeatedXmlString()
{
  std::stringstream stream;
  stream << "<elemA attrA='A'>"
         << "  <elemB attrB='B'>"
         << "    <elemC attrC='C' attrEmpty=''>"
         << "      <elemD></elemD>"
         << "      <elemD attrD='D'></elemD>"
         << "      <elemD>D</elemD>"
         << "      <elemD>D</elemD>"
         << "      <elemD>D</elemD>"
         << "      <elemD>D</elemD>"
         << "    </elemC>"
         << "  </elemB>"
         << "</elemA>";
  return stream.str();
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from elem to elem
TEST(Converter, MoveElemElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test moving from elem to elem
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <move>"
                << "      <from element='elemC::elemD'/>"
                << "      <to element='elemE'/>"
                << "    </move>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemE"));
  std::string elemValue = convertedElem->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "D");
  convertedElem =  convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_FALSE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from elem to attr
TEST(Converter, MoveElemAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from elem to attr
  tinyxml2::XMLDocument xmlDoc2;
  xmlDoc2.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <move>"
                << "      <from element='elemC::elemD'/>"
                << "      <to attribute='attrE'/>"
                << "    </move>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc2;
  convertXmlDoc2.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors,  &xmlDoc2, &convertXmlDoc2, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc2.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->Attribute("attrE"));
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "D");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_FALSE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from attr to attr
TEST(Converter, MoveAttrAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to attr
  tinyxml2::XMLDocument xmlDoc3;
  xmlDoc3.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <move>"
                << "      <from attribute='elemC::attrC'/>"
                << "      <to attribute='attrE'/>"
                << "    </move>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc3;
  convertXmlDoc3.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc3, &convertXmlDoc3, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc3.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->Attribute("attrE"));
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "C");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_FALSE(convertedElem->Attribute("attrC"));
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from attr to elem
TEST(Converter, MoveAttrElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to elem
  tinyxml2::XMLDocument xmlDoc4;
  xmlDoc4.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <move>"
                << "      <from attribute='elemC::attrC'/>"
                << "      <to element='elemE'/>"
                << "    </move>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc4;
  convertXmlDoc4.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc4, &convertXmlDoc4, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc4.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemE"));
  std::string elemValue = convertedElem->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "C");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem =  convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_FALSE(convertedElem->Attribute("attrC"));
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from elem to elem across multiple levels
TEST(Converter, MoveElemElemMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from elem to elem across multiple levels
  tinyxml2::XMLDocument xmlDoc5;
  xmlDoc5.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <move>"
                << "    <from element='elemB::elemC::elemD'/>"
                << "    <to element='elemE'/>"
                << "  </move>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc5;
  convertXmlDoc5.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc5, &convertXmlDoc5, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc5.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemE"));
  std::string elemValue = convertedElem->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "D");
  convertedElem =  convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_FALSE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from attr to attr across multiple levels
TEST(Converter, MoveAttrAttrMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to attr across multiple levels
  tinyxml2::XMLDocument xmlDoc6;
  xmlDoc6.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <move>"
                << "    <from attribute='elemB::elemC::attrC'/>"
                << "    <to attribute='attrE'/>"
                << "  </move>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc6;
  convertXmlDoc6.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc6, &convertXmlDoc6, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc6.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "C");
  convertedElem = convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_FALSE(convertedElem->Attribute("attrC"));
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from elem to attr across multiple levels
TEST(Converter, MoveElemAttrMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from elem to attr across multiple levels
  tinyxml2::XMLDocument xmlDoc7;
  xmlDoc7.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <move>"
                << "    <from element='elemB::elemC::elemD'/>"
                << "    <to attribute='attrE'/>"
                << "  </move>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc7;
  convertXmlDoc7.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc7, &convertXmlDoc7, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc7.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "D");
  convertedElem = convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_FALSE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test moving from attr to elem across multiple levels
TEST(Converter, MoveAttrElemMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to elem across multiple levels
  tinyxml2::XMLDocument xmlDoc8;
  xmlDoc8.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <move>"
                << "    <from attribute='elemB::elemC::attrC'/>"
                << "    <to element='elemE'/>"
                << "  </move>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc8;
  convertXmlDoc8.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc8, &convertXmlDoc8, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc8.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemE"));
  std::string elemValue = convertedElem->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "C");
  convertedElem =  convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_FALSE(convertedElem->Attribute("attrC"));
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Add function is working
/// Test adding element and attribute
TEST(Converter, Add)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test adding element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <add element='elemBB' value='BB'/>"
                << "    <convert name='elemC'>"
                << "      <convert name='elemD'>"
                << "        <add attribute='attrDD' value='DD'/>"
                << "      </convert>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  ASSERT_NE(nullptr, convertedElem->FirstChildElement("elemBB"));
  std::string elemValue = convertedElem->FirstChildElement("elemBB")->GetText();
  EXPECT_EQ(elemValue, "BB");
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement("elemD");
  ASSERT_NE(nullptr, convertedElem);
  std::string attrValue = convertedElem->Attribute("attrDD");
  EXPECT_EQ(attrValue, "DD");
}

////////////////////////////////////////////////////
TEST(Converter, AddNoElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Test adding element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <add element='elemBB' value='BB'/>"
                << "    <convert name='elemC'>"
                << "      <convert name='elemD'>"
                << "        <add/>"
                << "      </convert>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[0].Message().find(
      "Exactly one 'element' or 'attribute' must be specified in <add>"));
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // Verify the xml
  tinyxml2::XMLElement *childElem = xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");
}

////////////////////////////////////////////////////
TEST(Converter, AddNoValue)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Test adding element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <add element='elemBB' value='BB'/>"
                << "    <convert name='elemC'>"
                << "      <convert name='elemD'>"
                << "        <add attribute='attrDD'/>"
                << "      </convert>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
      errors[0].Message().find("No 'value' specified in <add>"));
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *childElem = xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working
/// Test removing element
TEST(Converter, RemoveElement)
{
  // Set up an xml string for testing
  std::string xmlString = getRepeatedXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test removing element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <remove element='elemD'/>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement("elemD");
  ASSERT_TRUE(convertedElem == nullptr);
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working with descendant_name
/// Test removing element
TEST(Converter, RemoveDescendantElement)
{
  // Set up an xml string for testing
  std::string xmlString = getRepeatedXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test removing element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert descendant_name='elemC'>"
                << "    <remove element='elemD'/>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem = xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);

  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement("elemD");
  ASSERT_TRUE(convertedElem == nullptr);
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working
/// Test removing empty elements only
TEST(Converter, RemoveEmptyElement)
{
  // Set up an xml string for testing
  std::string xmlString = getRepeatedXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test removing empty elements
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <remove_empty element='elemD'/>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);

  auto elemD = convertedElem->FirstChildElement("elemD");
  ASSERT_NE(nullptr, elemD);

  // first <elemD/> should have an attribute but no value
  EXPECT_EQ(nullptr, elemD->GetText());
  ASSERT_NE(nullptr, elemD->Attribute("attrD"));
  EXPECT_EQ("D", std::string(elemD->Attribute("attrD")));

  // subsequent <elemD/> should have value "D"
  elemD = elemD->NextSiblingElement("elemD");
  while (elemD)
  {
    std::string elemValue = elemD->GetText();
    EXPECT_EQ(elemValue, "D");
    elemD = elemD->NextSiblingElement("elemD");
  }
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working with descendant_name
/// Test removing empty elements only
TEST(Converter, RemoveEmptyDescendantElement)
{
  // Set up an xml string for testing
  std::string xmlString = getRepeatedXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test removing empty elements
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert descendant_name='elemC'>"
                << "    <remove_empty element='elemD'/>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem = xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);

  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);


  auto elemD = convertedElem->FirstChildElement("elemD");
  ASSERT_NE(nullptr, elemD);

  // first <elemD/> should have an attribute but no value
  EXPECT_EQ(nullptr, elemD->GetText());
  ASSERT_NE(nullptr, elemD->Attribute("attrD"));
  EXPECT_EQ("D", std::string(elemD->Attribute("attrD")));

  // subsequent <elemD/> should have value "D"
  elemD = elemD->NextSiblingElement("elemD");
  while (elemD)
  {
    std::string elemValue = elemD->GetText();
    EXPECT_EQ(elemValue, "D");
    elemD = elemD->NextSiblingElement("elemD");
  }
}

////////////////////////////////////////////////////
TEST(Converter, RemoveDescendantNestedElement)
{
  // Set up an xml string for testing
  std::string xmlString = R"(
  <sdf>
    <model name="M">
      <frame name="F1"/>
      <link name="L1"/>
      <link name="L2"/>
      <model name="NM1">
        <frame name="L1"/>
      </model>
      <model name="NM2">
        <frame name="L2"/>
      </model>
      <link name="L3"/>
    </model>
  </sdf>)";

  std::string convertString = R"(
    <convert name="sdf">
      <convert descendant_name="model">
        <remove element="frame"/>
      </convert>
    </convert>)";

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertString.c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  std::string expectedString = R"(
  <sdf>
    <model name="M">
      <link name="L1"/>
      <link name="L2"/>
      <model name="NM1"/>
      <model name="NM2"/>
      <link name="L3"/>
    </model>
  </sdf>)";
  tinyxml2::XMLDocument expectedXmlDoc;
  expectedXmlDoc.Parse(expectedString.c_str());

  tinyxml2::XMLPrinter xmlDocOut;
  xmlDoc.Print(&xmlDocOut);

  tinyxml2::XMLPrinter expectedXmlDocOut;
  expectedXmlDoc.Print(&expectedXmlDocOut);

  EXPECT_STREQ(xmlDocOut.CStr(), expectedXmlDocOut.CStr());
}

////////////////////////////////////////////////////
/// Ensure that Converter ignores descendants of <plugin> or namespaced elements
TEST(Converter, DescendantIgnorePluginOrNamespacedElements)
{
  // Set up an xml string for testing
  std::string xmlString = R"(
  <sdf>
      <elemA>
        <elemB />
      </elemA>
      <plugin name="P">
        <elemA>
          <elemB />
        </elemA>
      </plugin>
      <nsA:elemC>
        <elemA>
          <elemB />
        </elemA>
      </nsA:elemC>
  </sdf>)";

  std::string convertString = R"(
    <convert name="sdf">
      <convert descendant_name="elemA">
        <remove element="elemB"/>
      </convert>
    </convert>)";

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertString.c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // Only the elemB directly under the first elemA should be removed
  std::string expectedString = R"(
  <sdf>
      <elemA/>
      <plugin name="P">
        <elemA>
          <elemB />
        </elemA>
      </plugin>
      <nsA:elemC>
        <elemA>
          <elemB />
        </elemA>
      </nsA:elemC>
  </sdf>)";
  tinyxml2::XMLDocument expectedXmlDoc;
  expectedXmlDoc.Parse(expectedString.c_str());

  tinyxml2::XMLPrinter xmlDocOut;
  xmlDoc.Print(&xmlDocOut);

  tinyxml2::XMLPrinter expectedXmlDocOut;
  expectedXmlDoc.Print(&expectedXmlDocOut);

  EXPECT_STREQ(xmlDocOut.CStr(), expectedXmlDocOut.CStr());
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working
/// Test removing element and sub-elements
TEST(Converter, RemoveElementSubElement)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test adding element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <remove element='elemC'/>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  ASSERT_TRUE(convertedElem->FirstChildElement("elemC") == nullptr);
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working
/// Test removing attribute
TEST(Converter, RemoveAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test removing attrC attributes
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <remove attribute='attrC'/>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_TRUE(convertedElem->Attribute("attrC") == nullptr);
  convertedElem = convertedElem->FirstChildElement("elemD");
  ASSERT_NE(nullptr, convertedElem);
}

////////////////////////////////////////////////////
/// Ensure that Converter::Remove function is working
/// Test removing empty attributes only
TEST(Converter, RemoveEmptyAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getRepeatedXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test adding element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <remove_empty attribute='attrC'/>"
                << "      <remove_empty attribute='attrEmpty'/>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_NE(nullptr, convertedElem->Attribute("attrC"));
  EXPECT_EQ(nullptr, convertedElem->Attribute("attrEmpty"));
  convertedElem = convertedElem->FirstChildElement("elemD");
  ASSERT_NE(nullptr, convertedElem);
}

////////////////////////////////////////////////////
TEST(Converter, RemoveNoElement)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Test adding element
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <remove/>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[0].Message().find(
    "Exactly one 'element' or 'attribute' must be specified in <remove>"));
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test an invalid move
TEST(Converter, MoveInvalid)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <move>"
                << "      <from element='elemC::'/>"
                << "      <to element='elemE'/>"
                << "    </move>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // In this case, we had an invalid elemC:: in the conversion, which
  // means that the conversion quietly failed.  Make sure the new
  // document is the same as the original.
  // Verify the xml
  tinyxml2::XMLElement *convertElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemA");
  convertElem = convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemB");
  convertElem = convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemC");
  convertElem = convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Move function is working
/// Test an invalid move
TEST(Converter, MoveInvalidPrefix)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <move>"
                << "      <from element='::elemC'/>"
                << "      <to element='elemE'/>"
                << "    </move>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // In this case, we had an invalid ::elemC in the conversion, which
  // means that the conversion quietly failed.  Make sure the new
  // document is the same as the original.
  // Verify the xml
  tinyxml2::XMLElement *convertElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemA");
  convertElem =  convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemB");
  convertElem =  convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemC");
  convertElem =  convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Copy function is working
/// Test moving from elem to elem
TEST(Converter, CopyElemElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test moving from elem to elem
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <copy>"
                << "      <from element='elemC::elemD'/>"
                << "      <to element='elemE'/>"
                << "    </copy>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  tinyxml2::XMLElement *elemB = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, elemB);
  EXPECT_STREQ(elemB->Name(), "elemB");
  tinyxml2::XMLElement *elemC = elemB->FirstChildElement("elemC");
  ASSERT_NE(nullptr, elemC);
  tinyxml2::XMLElement *elemD = elemC->FirstChildElement();
  ASSERT_NE(nullptr, elemD);
  std::string elemValue = elemD->GetText();
  EXPECT_EQ(elemValue, "D");
  tinyxml2::XMLElement *elemE = elemB->FirstChildElement("elemE");
  ASSERT_NE(nullptr, elemE);
  elemValue = elemE->GetText();
  EXPECT_EQ(elemValue, "D");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test an invalid map
TEST(Converter, MapInvalid)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Set up an invalid convert file that should do nothing
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                // missing from and to
                << "  <map/>"
                << "  <map>"
                << "    <from/>"
                << "  </map>"
                // missing/empty name attributes
                << "  <map>"
                << "    <from/>"
                << "    <to/>"
                << "  </map>"
                << "  <map>"
                << "    <from name=''/>"
                << "    <to/>"
                << "  </map>"
                << "  <map>"
                << "    <from name='attrA'/>"
                << "    <to name=''/>"
                << "  </map>"
                // missing value elements
                << "  <map>"
                << "    <from name='attrA'/>"
                << "    <to name='attrB'/>"
                << "  </map>"
                << "  <map>"
                << "    <from name='attrA'>"
                << "      <value/>"
                << "    </from>"
                << "    <to name='attrB'/>"
                << "  </map>"
                // empty first value elements
                << "  <map>"
                << "    <from name='attrA'>"
                << "      <value/>"
                << "    </from>"
                << "    <to name='attrB'>"
                << "      <value/>"
                << "    </to>"
                << "  </map>"
                << "  <map>"
                << "    <from name='attrA'>"
                << "      <value>A</value>"
                << "    </from>"
                << "    <to name='attrB'>"
                << "      <value/>"
                << "    </to>"
                << "  </map>"
                // empty subsequent value elements
                << "  <map>"
                << "    <from name='attrA'>"
                << "      <value>A</value>"
                << "      <value/>"
                << "    </from>"
                << "    <to name='attrB'>"
                << "      <value>A1</value>"
                << "    </to>"
                << "  </map>"
                << "  <map>"
                << "    <from name='attrA'>"
                << "      <value>A</value>"
                << "      <value>B</value>"
                << "    </from>"
                << "    <to name='attrB'>"
                << "      <value>A1</value>"
                << "      <value/>"
                << "    </to>"
                << "  </map>"
                << "  <convert name='elemB'>"
                // invalid elemC/
                << "    <map>"
                << "      <from name='elemC/'>"
                << "        <value>C</value>"
                << "      </from>"
                << "      <to name='elemE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                // invalid elemC/
                << "    <map>"
                << "      <from name='elemC/@'>"
                << "        <value>C</value>"
                << "      </from>"
                << "      <to name='elemE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                // invalid /elemC, errors without message
                << "    <map>"
                << "      <from name='/elemC'>"
                << "        <value>C</value>"
                << "      </from>"
                << "      <to name='elemE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                // invalid elemE/, errors without message
                << "    <map>"
                << "      <from name='elemC/elemD'>"
                << "        <value>D</value>"
                << "      </from>"
                << "      <to name='elemE/'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                // invalid elemE/, errors without message
                << "    <map>"
                << "      <from name='elemC/elemD'>"
                << "        <value>D</value>"
                << "      </from>"
                << "      <to name='elemE/@'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                // invalid /elemE, errors without message
                << "    <map>"
                << "      <from name='elemC/elemD'>"
                << "        <value>D</value>"
                << "      </from>"
                << "      <to name='/elemE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  tinyxml2::XMLPrinter printerBefore;
  xmlDoc.Print(&printerBefore);

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_EQ(errors.size(), 16u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[0].Message().find("<from> has invalid name attribute"));
  EXPECT_EQ(errors[1].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[1].Message().find("<from> has invalid name attribute"));
  EXPECT_EQ(errors[2].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[2].Message().find("<to> has invalid name attribute"));
  EXPECT_EQ(errors[3].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[3].Message().find("<to> has invalid name attribute"));
  EXPECT_EQ(errors[4].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[4].Message().find("<to> has invalid name attribute"));
  EXPECT_EQ(errors[5].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[5].Message().find(
      "<map> element requires a <from> child element."));
  EXPECT_EQ(errors[6].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[6].Message().find(
      "<map> element requires a <to> child element."));
  EXPECT_EQ(errors[7].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[7].Message().find(
      "<from> element requires a non-empty name attribute."));
  EXPECT_EQ(errors[8].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[8].Message().find(
      "<from> element requires a non-empty name attribute."));
  EXPECT_EQ(errors[9].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[9].Message().find(
      "<to> element requires a non-empty name attribute."));
  EXPECT_EQ(errors[10].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[10].Message().find(
      "<from> element requires at least one <value> element"));
  EXPECT_EQ(errors[11].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[11].Message().find(
      "<to> element requires at least one <value> element"));
  EXPECT_EQ(errors[12].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[12].Message().find("from value must not be empty."));
  EXPECT_EQ(errors[13].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[13].Message().find("to value must not be empty."));
  EXPECT_EQ(errors[14].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[14].Message().find("from value must not be empty."));
  EXPECT_EQ(errors[15].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[15].Message().find("to value must not be empty."));
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();


  // Only invalid conversion statements.
  // Make sure the new document is the same as the original.
  tinyxml2::XMLPrinter printerAfter;
  xmlDoc.Print(&printerAfter);

  EXPECT_STREQ(printerBefore.CStr(), printerAfter.CStr());
  // Verify the xml
  tinyxml2::XMLElement *convertElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemA");
  ASSERT_NE(nullptr, convertElem->Attribute("attrA"));
  std::string attrValue = convertElem->Attribute("attrA");
  EXPECT_EQ("A", attrValue);
  convertElem = convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemB");
  ASSERT_NE(nullptr, convertElem->Attribute("attrB"));
  attrValue = convertElem->Attribute("attrB");
  EXPECT_EQ("B", attrValue);
  convertElem = convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemC");
  ASSERT_NE(nullptr, convertElem->Attribute("attrC"));
  attrValue = convertElem->Attribute("attrC");
  EXPECT_EQ("C", attrValue);
  convertElem = convertElem->FirstChildElement();
  ASSERT_NE(nullptr, convertElem);
  EXPECT_STREQ(convertElem->Name(), "elemD");
  ASSERT_NE(nullptr, convertElem->GetText());
  std::string textValue = convertElem->GetText();
  EXPECT_EQ("D", textValue);
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from elem to elem
TEST(Converter, MapElemElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem = childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test moving from elem to elem
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <map>"
                << "        <from name='elemD'>"
                << "          <value>D</value>"
                << "        </from>"
                << "        <to name='elemE'>"
                << "          <value>E</value>"
                << "        </to>"
                << "      </map>"
                // test with multiple from/to values
                << "      <map>"
                << "        <from name='elemD'>"
                << "          <value>d</value>"
                << "          <value>D</value>"
                << "        </from>"
                << "        <to name='elemF'>"
                << "          <value>f</value>"
                << "          <value>F</value>"
                << "        </to>"
                << "      </map>"
                // test with multiple 'from' values, and 1 'to'
                << "      <map>"
                << "        <from name='elemD'>"
                << "          <value>d</value>"
                << "          <value>D</value>"
                << "        </from>"
                << "        <to name='elemG'>"
                << "          <value>g</value>"
                << "        </to>"
                << "      </map>"
                // test with 'from' values that don't match
                << "      <map>"
                << "        <from name='elemD'>"
                << "          <value>e</value>"
                << "          <value>E</value>"
                << "        </from>"
                << "        <to name='elemH'>"
                << "          <value>h</value>"
                << "          <value>H</value>"
                << "        </to>"
                << "      </map>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  ASSERT_NE(nullptr, convertedElem->FirstChildElement("elemD"));
  std::string elemValue = convertedElem->FirstChildElement("elemD")->GetText();
  EXPECT_EQ(elemValue, "D");
  ASSERT_NE(nullptr, convertedElem->FirstChildElement("elemE"));
  elemValue = convertedElem->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "E");
  ASSERT_NE(nullptr, convertedElem->FirstChildElement("elemF"));
  elemValue = convertedElem->FirstChildElement("elemF")->GetText();
  EXPECT_EQ(elemValue, "F");
  ASSERT_NE(nullptr, convertedElem->FirstChildElement("elemG"));
  elemValue = convertedElem->FirstChildElement("elemG")->GetText();
  EXPECT_EQ(elemValue, "g");
  EXPECT_EQ(nullptr, convertedElem->FirstChildElement("elemH"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from elem to attr
TEST(Converter, MapElemAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from elem to attr
  tinyxml2::XMLDocument xmlDoc2;
  xmlDoc2.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <map>"
                << "      <from name='elemC/elemD'>"
                << "        <value>D</value>"
                << "      </from>"
                << "      <to name='@attrE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc2;
  convertXmlDoc2.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors,  &xmlDoc2, &convertXmlDoc2, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc2.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  // check for new attribute
  ASSERT_NE(nullptr, convertedElem->Attribute("attrE"));
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "E");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_TRUE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from attr to attr
TEST(Converter, MapAttrAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to attr
  tinyxml2::XMLDocument xmlDoc3;
  xmlDoc3.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <map>"
                << "      <from name='@attrB'>"
                << "        <value>B</value>"
                << "      </from>"
                << "      <to name='@attrE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc3;
  convertXmlDoc3.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc3, &convertXmlDoc3, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc3.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  // check for new attribute
  ASSERT_NE(nullptr, convertedElem->Attribute("attrE"));
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "E");
  // check that original attribute still exists
  ASSERT_NE(nullptr, convertedElem->Attribute("attrB"));
  attrValue = convertedElem->Attribute("attrB");
  EXPECT_EQ(attrValue, "B");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_TRUE(convertedElem->Attribute("attrC"));
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from attr to elem
TEST(Converter, MapAttrElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to elem
  tinyxml2::XMLDocument xmlDoc4;
  xmlDoc4.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <map>"
                << "      <from name='@attrB'>"
                << "        <value>B</value>"
                << "      </from>"
                << "      <to name='elemE'>"
                << "        <value>E</value>"
                << "      </to>"
                << "    </map>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc4;
  convertXmlDoc4.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc4, &convertXmlDoc4, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc4.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  ASSERT_NE(nullptr, convertedElem->FirstChildElement("elemE"));
  std::string elemValue = convertedElem->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "E");
  // check that original attribute still exists
  ASSERT_NE(nullptr, convertedElem->Attribute("attrB"));
  std::string attrValue = convertedElem->Attribute("attrB");
  EXPECT_EQ(attrValue, "B");
  EXPECT_NE(nullptr, convertedElem->FirstChildElement("elemC"));
  convertedElem = convertedElem->FirstChildElement("elemC");
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_TRUE(convertedElem->Attribute("attrC"));
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from elem to elem across multiple levels
TEST(Converter, MapElemElemMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from elem to elem across multiple levels
  tinyxml2::XMLDocument xmlDoc5;
  xmlDoc5.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <map>"
                << "    <from name='elemB/elemC/elemD'>"
                << "      <value>D</value>"
                << "    </from>"
                << "    <to name='elemCC/elemDD/elemE'>"
                << "      <value>E</value>"
                << "    </to>"
                << "  </map>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc5;
  convertXmlDoc5.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc5, &convertXmlDoc5, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc5.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  tinyxml2::XMLElement *convertedElem2 =
    convertedElem->FirstChildElement("elemCC");
  ASSERT_NE(nullptr, convertedElem2);
  convertedElem2 = convertedElem2->FirstChildElement("elemDD");
  ASSERT_NE(nullptr, convertedElem2);
  ASSERT_NE(nullptr, convertedElem2->FirstChildElement("elemE"));
  std::string elemValue = convertedElem2->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "E");
  convertedElem = convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_TRUE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from attr to attr across multiple levels
TEST(Converter, MapAttrAttrMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to attr across multiple levels
  tinyxml2::XMLDocument xmlDoc6;
  xmlDoc6.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <map>"
                << "    <from name='elemB/elemC/@attrC'>"
                << "      <value>C</value>"
                << "    </from>"
                << "    <to name='elemCC/elemDD/@attrDD'>"
                << "      <value>DD</value>"
                << "    </to>"
                << "  </map>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc6;
  convertXmlDoc6.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc6, &convertXmlDoc6, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc6.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  tinyxml2::XMLElement *convertedElem2 =
    convertedElem->FirstChildElement("elemCC");
  ASSERT_NE(nullptr, convertedElem2);
  convertedElem2 = convertedElem2->FirstChildElement("elemDD");
  ASSERT_NE(nullptr, convertedElem2);
  std::string attrValue = convertedElem2->Attribute("attrDD");
  EXPECT_EQ(attrValue, "DD");
  convertedElem = convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_TRUE(convertedElem->Attribute("attrC"));
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from elem to attr across multiple levels
TEST(Converter, MapElemAttrMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from elem to attr across multiple levels
  tinyxml2::XMLDocument xmlDoc7;
  xmlDoc7.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <map>"
                << "    <from name='elemB/elemC/elemD'>"
                << "      <value>D</value>"
                << "    </from>"
                << "    <to name='elemCC/elemDD/@attrDD'>"
                << "      <value>DD</value>"
                << "    </to>"
                << "  </map>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc7;
  convertXmlDoc7.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc7, &convertXmlDoc7, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc7.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  tinyxml2::XMLElement *convertedElem2 =
    convertedElem->FirstChildElement("elemCC");
  ASSERT_NE(nullptr, convertedElem2);
  convertedElem2 = convertedElem2->FirstChildElement("elemDD");
  ASSERT_NE(nullptr, convertedElem2);
  std::string attrValue = convertedElem2->Attribute("attrDD");
  EXPECT_EQ(attrValue, "DD");
  convertedElem = convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_TRUE(convertedElem->FirstChildElement("elemD"));
}

////////////////////////////////////////////////////
/// Ensure that Converter::Map function is working
/// Test moving from attr to elem across multiple levels
TEST(Converter, MapAttrElemMultipleLevels)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to elem across multiple levels
  tinyxml2::XMLDocument xmlDoc8;
  xmlDoc8.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <map>"
                << "    <from name='elemB/elemC/@attrC'>"
                << "      <value>C</value>"
                << "    </from>"
                << "    <to name='elemCC/elemDD/elemE'>"
                << "      <value>E</value>"
                << "    </to>"
                << "  </map>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc8;
  convertXmlDoc8.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc8, &convertXmlDoc8, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc8.FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  tinyxml2::XMLElement *convertedElem2 =
    convertedElem->FirstChildElement("elemCC");
  ASSERT_NE(nullptr, convertedElem2);
  convertedElem2 = convertedElem2->FirstChildElement("elemDD");
  ASSERT_NE(nullptr, convertedElem2);
  EXPECT_NE(nullptr, convertedElem2->FirstChildElement("elemE"));
  std::string elemValue = convertedElem2->FirstChildElement("elemE")->GetText();
  EXPECT_EQ(elemValue, "E");
  convertedElem =  convertedElem->FirstChildElement("elemB");
  ASSERT_NE(nullptr, convertedElem);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  EXPECT_TRUE(convertedElem->Attribute("attrC"));
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
TEST(Converter, RenameElemElem)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Verify the xml
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());
  tinyxml2::XMLElement *childElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemA");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemB");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemC");
  childElem =  childElem->FirstChildElement();
  ASSERT_NE(nullptr, childElem);
  EXPECT_STREQ(childElem->Name(), "elemD");

  // Test moving from elem to elem
  // Set up a convert file
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <rename>"
                << "        <from element='elemD'/>"
                << "        <to element='elemE'/>"
                << "      </rename>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  tinyxml2::XMLElement *elemB = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, elemB);
  EXPECT_STREQ(elemB->Name(), "elemB");
  tinyxml2::XMLElement *elemC = elemB->FirstChildElement("elemC");
  ASSERT_NE(nullptr, elemC);
  tinyxml2::XMLElement *elemE = elemC->FirstChildElement();
  ASSERT_NE(nullptr, elemE);
  EXPECT_STREQ(elemE->Name(), "elemE");
  std::string elemValue = elemE->GetText();
  ASSERT_EQ(elemValue, "D");
}

////////////////////////////////////////////////////
/// Ensure that Converter::Rename renames every matching sibling element,
/// not only the first one, and keeps the value of each element.
TEST(Converter, RenameElemElemRepeated)
{
  std::stringstream stream;
  stream << "<elemA>"
         << "  <elemD>D1</elemD>"
         << "  <elemX>X</elemX>"
         << "  <elemD>D2</elemD>"
         << "  <elemD>D3</elemD>"
         << "</elemA>";
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(stream.str().c_str());

  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <rename>"
                << "    <from element='elemD'/>"
                << "    <to element='elemE'/>"
                << "  </rename>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  sdf::ParserConfig parserConfig;
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());

  tinyxml2::XMLElement *elemA = xmlDoc.FirstChildElement("elemA");
  ASSERT_NE(nullptr, elemA);
  EXPECT_EQ(nullptr, elemA->FirstChildElement("elemD"));

  // Each element is renamed in place, so the original order is kept.
  const std::array<const char *, 4> names = {
    "elemE", "elemX", "elemE", "elemE"};
  const std::array<const char *, 4> texts = {"D1", "X", "D2", "D3"};
  tinyxml2::XMLElement *elem = elemA->FirstChildElement();
  for (size_t i = 0; i < names.size(); ++i)
  {
    ASSERT_NE(nullptr, elem);
    EXPECT_STREQ(names[i], elem->Name());
    EXPECT_STREQ(texts[i], elem->GetText());
    elem = elem->NextSiblingElement();
  }
  EXPECT_EQ(nullptr, elem);
}

////////////////////////////////////////////////////
/// Same as above, but the value comes from an attribute of each element.
TEST(Converter, RenameElemAttrRepeated)
{
  std::stringstream stream;
  stream << "<elemA>"
         << "  <elemD attrD='D1'/>"
         << "  <elemD/>"
         << "  <elemD attrD='D3'/>"
         << "</elemA>";
  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(stream.str().c_str());

  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <rename>"
                << "    <from element='elemD' attribute='attrD'/>"
                << "    <to element='elemE'/>"
                << "  </rename>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.Parse(convertStream.str().c_str());

  sdf::ParserConfig parserConfig;
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  EXPECT_TRUE(errors.empty());

  tinyxml2::XMLElement *elemA = xmlDoc.FirstChildElement("elemA");
  ASSERT_NE(nullptr, elemA);

  // The element without the attribute has no value, so it is left as is.
  tinyxml2::XMLElement *elem = elemA->FirstChildElement();
  ASSERT_NE(nullptr, elem);
  EXPECT_STREQ("elemE", elem->Name());
  EXPECT_STREQ("D1", elem->GetText());
  elem = elem->NextSiblingElement();
  ASSERT_NE(nullptr, elem);
  EXPECT_STREQ("elemD", elem->Name());
  elem = elem->NextSiblingElement();
  ASSERT_NE(nullptr, elem);
  EXPECT_STREQ("elemE", elem->Name());
  EXPECT_STREQ("D3", elem->GetText());
  EXPECT_EQ(nullptr, elem->NextSiblingElement());
}

////////////////////////////////////////////////////
TEST(Converter, RenameAttrAttr)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test moving from attr to attr
  tinyxml2::XMLDocument xmlDoc3;
  xmlDoc3.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <rename>"
                << "        <from attribute='attrC'/>"
                << "        <to element='elemE' attribute='attrE'/>"
                << "      </rename>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc3;
  convertXmlDoc3.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc3, &convertXmlDoc3, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc3.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  convertedElem = convertedElem->FirstChildElement("elemE");
  std::string attrValue = convertedElem->Attribute("attrE");
  EXPECT_EQ(attrValue, "C");
}

////////////////////////////////////////////////////
TEST(Converter, RenameNoFrom)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test failing to move since there is nothing specified in the "from" element
  tinyxml2::XMLDocument xmlDoc3;
  xmlDoc3.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <rename>"
                << "        <from/>"
                << "        <to element='elemE' attribute='attrE'/>"
                << "      </rename>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc3;
  convertXmlDoc3.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc3, &convertXmlDoc3, parserConfig);
  EXPECT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc3.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
TEST(Converter, RenameNoTo)
{
  // Set up an xml string for testing
  std::string xmlString = getXmlString();

  // Test failing to move since there is nothing specified in the "to" element
  tinyxml2::XMLDocument xmlDoc3;
  xmlDoc3.Parse(xmlString.c_str());
  std::stringstream convertStream;
  convertStream << "<convert name='elemA'>"
                << "  <convert name='elemB'>"
                << "    <convert name='elemC'>"
                << "      <rename>"
                << "        <from attribute='attrC'/>"
                << "        <to attribute='attrE'/>"
                << "      </rename>"
                << "    </convert>"
                << "  </convert>"
                << "</convert>";
  tinyxml2::XMLDocument convertXmlDoc3;
  convertXmlDoc3.Parse(convertStream.str().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc3, &convertXmlDoc3, parserConfig);
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
      errors[0].Message().find("No 'to' element name specified"));
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLElement *convertedElem =  xmlDoc3.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "elemA");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemB");
  convertedElem =  convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemC");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, convertedElem);
  EXPECT_STREQ(convertedElem->Name(), "elemD");
}

////////////////////////////////////////////////////
TEST(Converter, GazeboToSDF)
{
  std::stringstream stream;
  stream << "<gazebo version='1.2'>"
         << "</gazebo>";
  std::string xmlString = stream.str();

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  EXPECT_FALSE(sdf::Converter::Convert(errors, &xmlDoc, "1.3", parserConfig));
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos,
            errors[0].Message().find("<sdf> element does not exist."));
}

////////////////////////////////////////////////////
TEST(Converter, NullDoc)
{
  tinyxml2::XMLDocument xmlDoc;
  tinyxml2::XMLDocument convertXmlDoc;

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  ASSERT_THROW(sdf::Converter::Convert(errors, nullptr, &convertXmlDoc,
               parserConfig), sdf::AssertionInternalError);
  ASSERT_TRUE(errors.empty());
  ASSERT_THROW(sdf::Converter::Convert(errors, &xmlDoc, nullptr, parserConfig),
               sdf::AssertionInternalError);
  ASSERT_TRUE(errors.empty());
  ASSERT_THROW(sdf::Converter::Convert(errors, nullptr, "1.4", parserConfig),
               sdf::AssertionInternalError);
  ASSERT_TRUE(errors.empty());
}

////////////////////////////////////////////////////
TEST(Converter, NoVersion)
{
  std::string xmlString("<sdf></sdf>");

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  ASSERT_FALSE(sdf::Converter::Convert(errors, &xmlDoc, "1.3", parserConfig));
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].Code(), sdf::ErrorCode::CONVERSION_ERROR);
  EXPECT_NE(std::string::npos, errors[0].Message().find(
      "Unable to determine original SDF version"));
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();
}

////////////////////////////////////////////////////
TEST(Converter, SameVersion)
{
  std::string xmlString("<sdf version='1.3'></sdf>");

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  tinyxml2::XMLPrinter printerBefore;
  xmlDoc.Print(&printerBefore);

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  ASSERT_TRUE(sdf::Converter::Convert(errors, &xmlDoc, "1.3", parserConfig));
  ASSERT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  tinyxml2::XMLPrinter printerAfter;
  xmlDoc.Print(&printerAfter);

  // Expect xmlDoc to be unchanged after conversion
  EXPECT_STREQ(printerBefore.CStr(), printerAfter.CStr());
}

////////////////////////////////////////////////////
TEST(Converter, NewerVersion)
{
  std::string xmlString("<sdf version='1.5'></sdf>");

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  ASSERT_TRUE(sdf::Converter::Convert(errors, &xmlDoc, "1.6", parserConfig));
  ASSERT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();
}

////////////////////////////////////////////////////
TEST(Converter, MuchNewerVersion)
{
  std::string xmlString("<sdf version='1.3'></sdf>");

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  ASSERT_TRUE(sdf::Converter::Convert(errors, &xmlDoc, "1.6", parserConfig));
  ASSERT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();
}

static std::string ConvertDoc_15_16()
{
  return sdf::testing::SourceFile("sdf", "1.6", "1_5.convert");
}
static std::string ConvertDoc_16_17()
{
  return sdf::testing::SourceFile("sdf", "1.7", "1_6.convert");
}

/////////////////////////////////////////////////
/// Test conversion of imu in 1.5 to 1.6
TEST(Converter, IMU_15_to_16)
{
  // The imu noise in 1.5 format
  std::string xmlString = R"(
<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <model name="box_old_imu_noise">
      <link name="link">
        <sensor name='imu_sensor' type='imu'>
          <imu>
            <noise>
              <type>gaussian</type>
              <rate>
                <mean>0</mean>
                <stddev>0.0002</stddev>
                <bias_mean>7.5e-06</bias_mean>
                <bias_stddev>8e-07</bias_stddev>
              </rate>
              <accel>
                <mean>0</mean>
                <stddev>0.017</stddev>
                <bias_mean>0.1</bias_mean>
                <bias_stddev>0.001</bias_stddev>
              </accel>
            </noise>
          </imu>
        </sensor>
      </link>
    </model>
  </world>
</sdf>)";

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Convert
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.LoadFile(ConvertDoc_15_16().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // Check some basic elements
  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "sdf");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "world");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "model");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "link");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "sensor");

  // Get the imu
  tinyxml2::XMLElement *imuElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(imuElem->Name(), "imu");

  // Get the angular_velocity
  tinyxml2::XMLElement *angVelElem = imuElem->FirstChildElement();
  EXPECT_STREQ(angVelElem->Name(), "angular_velocity");

  // Get the linear_acceleration
  tinyxml2::XMLElement *linAccElem = angVelElem->NextSiblingElement();
  EXPECT_STREQ(linAccElem->Name(), "linear_acceleration");

  std::array<char, 3> axis = {'x', 'y', 'z'};

  tinyxml2::XMLElement *angVelAxisElem = angVelElem->FirstChildElement();
  tinyxml2::XMLElement *linAccAxisElem = linAccElem->FirstChildElement();

  // Iterate over <x>, <y>, and <z> elements under <angular_velocity> and
  // <linear_acceleration>
  for (auto const &a : axis)
  {
    EXPECT_EQ(angVelAxisElem->Value()[0], a);
    EXPECT_EQ(linAccAxisElem->Value()[0], a);

    auto *angVelAxisNoiseElem = angVelAxisElem->FirstChildElement();
    auto *linAccAxisNoiseElem = linAccAxisElem->FirstChildElement();

    EXPECT_STREQ(angVelAxisNoiseElem->Name(), "noise");
    EXPECT_STREQ(linAccAxisNoiseElem->Name(), "noise");

    EXPECT_STREQ(angVelAxisNoiseElem->Attribute("type"), "gaussian");
    EXPECT_STREQ(linAccAxisNoiseElem->Attribute("type"), "gaussian");

    EXPECT_STREQ(angVelAxisNoiseElem->FirstChildElement("mean")->GetText(),
                 "0");
    EXPECT_STREQ(linAccAxisNoiseElem->FirstChildElement("mean")->GetText(),
                 "0");

    EXPECT_STREQ(angVelAxisNoiseElem->FirstChildElement("stddev")->GetText(),
                 "0.0002");
    EXPECT_STREQ(linAccAxisNoiseElem->FirstChildElement("stddev")->GetText(),
                 "0.017");

    EXPECT_STREQ(angVelAxisNoiseElem->FirstChildElement("bias_mean")->GetText(),
                 "7.5e-06");
    EXPECT_STREQ(linAccAxisNoiseElem->FirstChildElement("bias_mean")->GetText(),
                 "0.1");

    EXPECT_STREQ(angVelAxisNoiseElem->FirstChildElement(
          "bias_stddev")->GetText(), "8e-07");
    EXPECT_STREQ(linAccAxisNoiseElem->FirstChildElement(
          "bias_stddev")->GetText(), "0.001");

    angVelAxisElem = angVelAxisElem->NextSiblingElement();
    linAccAxisElem = linAccAxisElem->NextSiblingElement();
  }
}

/////////////////////////////////////////////////
/// Test conversion of gravity, magnetic_field in 1.5 to 1.6
TEST(Converter, World_15_to_16)
{
  // The gravity and magnetic_field in 1.5 format
  std::string xmlString = R"(
<?xml version="1.0" ?>
<sdf version="1.5">
  <world name="default">
    <physics type="ode">
      <gravity>1 0 -9.8</gravity>
      <magnetic_field>1 2 3</magnetic_field>
    </physics>
  </world>
</sdf>)";

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Convert
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.LoadFile(ConvertDoc_15_16().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // Check some basic elements
  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "sdf");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "world");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "physics");

  // gravity and magnetic_field should have been moved from physics to world
  EXPECT_EQ(nullptr, convertedElem->FirstChildElement("gravity"));
  EXPECT_EQ(nullptr, convertedElem->FirstChildElement("magnetic_field"));

  // Get the gravity
  auto *gravityElem = convertedElem->NextSiblingElement("gravity");
  ASSERT_NE(nullptr, gravityElem);
  EXPECT_STREQ(gravityElem->GetText(), "1 0 -9.8");

  // Get the magnetic_field
  tinyxml2::XMLElement *magneticFieldElem =
    convertedElem->NextSiblingElement("magnetic_field");
  ASSERT_NE(nullptr, magneticFieldElem);
  EXPECT_STREQ(magneticFieldElem->GetText(), "1 2 3");
}

/////////////////////////////////////////////////
/// Test conversion of pose attributes in 1.6 to 1.7
TEST(Converter, Pose_16_to_17)
{
  // A world file with pose elements in 1.5 format
  std::string xmlString = R"(
<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="default">
    <model name="model">
      <pose frame="world">0 0 0 0 0 0</pose>
      <link name="parent"/>
      <link name="child">
        <pose frame="joint">0 0 0 0 0 0</pose>
      </link>
      <joint name="joint" type="fixed">
        <parent>parent</parent>
        <child>child</child>
        <pose frame="parent">0 0 0 0 0 0</pose>
      </joint>
    </model>
  </world>
</sdf>)";

  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Convert
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.LoadFile(ConvertDoc_16_17().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);
  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_TRUE(errors.empty());
  // Check nothing has been printed
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // Check some basic elements
  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "sdf");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "world");
  convertedElem = convertedElem->FirstChildElement();
  EXPECT_STREQ(convertedElem->Name(), "model");

  tinyxml2::XMLElement *modelPoseElem = convertedElem->FirstChildElement();
  ASSERT_NE(nullptr, modelPoseElem);
  EXPECT_STREQ("pose", modelPoseElem->Name());
  // frame attribute should have been moved to relative_to
  EXPECT_EQ(nullptr, modelPoseElem->Attribute("frame"));
  EXPECT_NE(nullptr, modelPoseElem->Attribute("relative_to"));
  EXPECT_STREQ("world", modelPoseElem->Attribute("relative_to"));

  tinyxml2::XMLElement *parentLinkElem = modelPoseElem->NextSiblingElement();
  ASSERT_NE(nullptr, parentLinkElem);
  EXPECT_STREQ("link", parentLinkElem->Name());
  EXPECT_EQ(nullptr, parentLinkElem->FirstChildElement());

  tinyxml2::XMLElement *childLinkElem = parentLinkElem->NextSiblingElement();
  ASSERT_NE(nullptr, childLinkElem);
  EXPECT_STREQ("link", childLinkElem->Name());
  tinyxml2::XMLElement *childLinkPoseElem = childLinkElem->FirstChildElement();
  ASSERT_NE(nullptr, childLinkPoseElem);
  EXPECT_STREQ("pose", childLinkPoseElem->Name());
  // frame attribute should have been moved to relative_to
  EXPECT_EQ(nullptr, childLinkPoseElem->Attribute("frame"));
  EXPECT_NE(nullptr, childLinkPoseElem->Attribute("relative_to"));
  EXPECT_STREQ("joint", childLinkPoseElem->Attribute("relative_to"));

  tinyxml2::XMLElement *jointLinkElem = childLinkElem->NextSiblingElement();
  ASSERT_NE(nullptr, jointLinkElem);
  EXPECT_STREQ("joint", jointLinkElem->Name());
  tinyxml2::XMLElement *jointLinkPoseElem =
    jointLinkElem->FirstChildElement("pose");
  ASSERT_NE(nullptr, jointLinkPoseElem);
  EXPECT_STREQ("pose", jointLinkPoseElem->Name());
  // frame attribute should have been moved to relative_to
  EXPECT_EQ(nullptr, jointLinkPoseElem->Attribute("frame"));
  EXPECT_NE(nullptr, jointLinkPoseElem->Attribute("relative_to"));
  EXPECT_STREQ("parent", jointLinkPoseElem->Attribute("relative_to"));
}

static std::string ConvertDoc_17_18()
{
  return sdf::testing::SourceFile("sdf", "1.8", "1_7.convert");
}

/////////////////////////////////////////////////
/// Test conversion unflattened world in 1.7 to 1.8
TEST(Converter, World_17_to_18)
{
  // for ElementToString
  using namespace sdf;

  // ------- The flattened world in 1.7 format
  std::string xmlString = R"(
  <?xml version="1.0" ?>
  <sdf version='1.7'>
    <world name="default">
      <model name='include_links'>
        <frame name='A::__model__' attached_to='A::B::C'>
          <pose relative_to='__model__'>1 0 0 0 0 0</pose>
        </frame>
        <frame name='A::B::__model__' attached_to='A::B::C'>
          <pose relative_to='A::__model__'>0 1 0 0 0 0</pose>
        </frame>
        <link name='A::B::C'>
          <pose relative_to='A::B::__model__'>0 0 1 0 0 0</pose>
        </link>
      </model>
    </world>
  </sdf>)";


  tinyxml2::XMLDocument xmlDoc;
  xmlDoc.Parse(xmlString.c_str());

  // Convert
  tinyxml2::XMLDocument convertXmlDoc;
  convertXmlDoc.LoadFile(ConvertDoc_17_18().c_str());

  std::stringstream buffer;
  sdf::testing::RedirectConsoleStream redir(
      sdf::Console::Instance()->GetMsgStream(), &buffer);

  #ifdef _WIN32
    sdf::Console::Instance()->SetQuiet(false);
    sdf::testing::ScopeExit revertSetQuiet(
      []
      {
        sdf::Console::Instance()->SetQuiet(true);
      });
  #endif

  sdf::ParserConfig parserConfig;
  parserConfig.SetWarningsPolicy(sdf::EnforcementPolicy::ERR);

  sdf::Errors errors;
  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_TRUE(errors.empty());

  // Compare converted xml with expected
  std::string convertedXmlStr = ElementToString(errors, xmlDoc.RootElement());
  ASSERT_TRUE(errors.empty());
  ASSERT_FALSE(convertedXmlStr.empty());

  std::string expectedXmlStr = R"(
  <sdf version="1.7">
      <world name="default">
          <model name="include_links">
              <model name="A" canonical_link="B::C">
                  <pose relative_to="__model__">1 0 0 0 0 0</pose>
                  <model name="B" canonical_link="C">
                      <pose relative_to="__model__">0 1 0 0 0 0</pose>
                      <link name="C">
                          <pose relative_to="__model__">0 0 1 0 0 0</pose>
                      </link>
                  </model>
              </model>
          </model>
      </world>
  </sdf>)";

  tinyxml2::XMLDocument expectedXmlDoc;
  expectedXmlDoc.Parse(expectedXmlStr.c_str());

  EXPECT_EQ(ElementToString(errors, expectedXmlDoc.RootElement()),
            convertedXmlStr);
  ASSERT_TRUE(errors.empty());

    // Check some basic elements
  tinyxml2::XMLElement *convertedElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "sdf");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "world");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "include_links");

  // Check unnested elements
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "A");
  EXPECT_STREQ(convertedElem->Attribute("canonical_link"), "B::C");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "pose");
  EXPECT_STREQ(convertedElem->Attribute("relative_to"), "__model__");

  convertedElem = convertedElem->NextSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("canonical_link"), "C");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "pose");
  EXPECT_STREQ(convertedElem->Attribute("relative_to"), "__model__");
  convertedElem = convertedElem->NextSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "link");
  EXPECT_STREQ(convertedElem->Attribute("name"), "C");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "pose");
  EXPECT_STREQ(convertedElem->Attribute("relative_to"), "__model__");


  // ------- Another flattened world in 1.7 format
  xmlString = R"(
  <?xml version="1.0" ?>
  <sdf version='1.7'>
    <world name="default">
      <model name="ParentModel">
        <frame name="ChildModel::__model__" attached_to="ChildModel::L1">
          <pose relative_to="__model__">1 0 1 0 0 0</pose>
        </frame>
        <frame name="ChildModel::NewFrame" attached_to="ChildModel::L1">
          <pose relative_to="ChildModel::Something">1 0 1 0 0 0</pose>
        </frame>
        <link name="ChildModel::L1">
          <pose relative_to="ChildModel::__model__">0 1 0 0 0 0</pose>
          <visual name="v1">
            <geometry>
              <sphere>
                <radius>0.1</radius>
              </sphere>
            </geometry>
          </visual>
          <sensor name="s1">
            <camera name="c1" type="camera">
              <pose relative_to="ChildModel::__model__">0 0 1 0 0 0</pose>
            </camera>
          </sensor>
        </link>
        <link name="ChildModel::L2">
          <pose relative_to="ChildModel::__model__">0 0 0 0 0 0</pose>
        </link>
        <joint name="ChildModel::J1" type="revolute">
          <parent>ChildModel::L1</parent>
          <child>ChildModel::L2</child>
        </joint>
        <joint name="ChildModel::J2" type="revolute">
          <pose relative_to="ChildModel::__model__">0 0 0 0 0 0</pose>
          <parent>ChildModel::L1</parent>
          <child>ChildModel::L2</child>
          <axis>
            <xyz expressed_in="ChildModel::NewFrame">0 0 1</xyz>
          </axis>
          <axis2>
            <xyz expressed_in="ChildModel::NewFrame">0 0 1</xyz>
          </axis2>
          <sensor name="camera" type="camera">
            <pose relative_to="ChildModel::NewFrame">1 0 0 0 0 0</pose>
            <camera name="c2">
              <pose relative_to="ChildModel::NewFrame">0 0 1 0 0 0</pose>
            </camera>
          </sensor>
        </joint>
        <gripper name="gripper">
          <gripper_link>ChildModel::L1</gripper_link>
          <palm_link>ChildModel::L2</palm_link>
        </gripper>
        <gripper name="ChildModel::gripper2">
          <gripper_link>ChildModel::L1</gripper_link>
          <palm_link>ChildModel::L2</palm_link>
        </gripper>
      </model>
    </world>
  </sdf>)";

  xmlDoc.Clear();
  xmlDoc.Parse(xmlString.c_str());

  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_TRUE(errors.empty());

  // Compare converted xml with expected
  convertedXmlStr = ElementToString(errors, xmlDoc.RootElement());
  ASSERT_TRUE(errors.empty());
  ASSERT_FALSE(convertedXmlStr.empty());

  expectedXmlStr = R"(
  <?xml version="1.0" ?>
  <sdf version="1.7">
      <world name="default">
          <model name="ParentModel">
              <model name="ChildModel" canonical_link="L1">
                  <pose relative_to="__model__">1 0 1 0 0 0</pose>
                  <frame name="NewFrame" attached_to="L1">
                      <pose relative_to="Something">1 0 1 0 0 0</pose>
                  </frame>
                  <link name="L1">
                      <pose relative_to="__model__">0 1 0 0 0 0</pose>
                      <visual name="v1">
                          <geometry>
                              <sphere>
                                  <radius>0.1</radius>
                              </sphere>
                          </geometry>
                      </visual>
                      <sensor name="s1">
                          <camera name="c1" type="camera">
                              <pose relative_to="__model__">0 0 1 0 0 0</pose>
                          </camera>
                      </sensor>
                  </link>
                  <link name="L2">
                      <pose relative_to="__model__">0 0 0 0 0 0</pose>
                  </link>
                  <joint name="J1" type="revolute">
                      <parent>L1</parent>
                      <child>L2</child>
                  </joint>
                  <joint name="J2" type="revolute">
                      <pose relative_to="__model__">0 0 0 0 0 0</pose>
                      <parent>L1</parent>
                      <child>L2</child>
                      <axis>
                          <xyz expressed_in="NewFrame">0 0 1</xyz>
                      </axis>
                      <axis2>
                          <xyz expressed_in="NewFrame">0 0 1</xyz>
                      </axis2>
                      <sensor name="camera" type="camera">
                          <pose relative_to="NewFrame">1 0 0 0 0 0</pose>
                          <camera name="c2">
                              <pose relative_to="NewFrame">0 0 1 0 0 0</pose>
                          </camera>
                      </sensor>
                  </joint>
                  <gripper name="gripper">
                      <gripper_link>L1</gripper_link>
                      <palm_link>L2</palm_link>
                  </gripper>
                  <gripper name="gripper2">
                      <gripper_link>L1</gripper_link>
                      <palm_link>L2</palm_link>
                  </gripper>
              </model>
          </model>
      </world>
  </sdf>)";

  expectedXmlDoc.Clear();
  expectedXmlDoc.Parse(expectedXmlStr.c_str());

  EXPECT_EQ(ElementToString(errors, expectedXmlDoc.RootElement()),
            convertedXmlStr);
  ASSERT_TRUE(errors.empty());


  // ------- Another flattened world in 1.7 format
  xmlString = R"(
<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="default">
    <model name="ParentModel">
      <link name="ChildModel::L1"/>
      <model name="A::B"/>
      <model name="C">
        <link name="D::E"/>
        <link name="F::G::H">
          <visual name="v1">
            <pose relative_to="F::G::__model__">1 0 0 0 0 0</pose>
            <geometry>
              <sphere>
                <radius>0.1</radius>
              </sphere>
            </geometry>
          </visual>
        </link>
      </model>
    </model>
  </world>
</sdf>)";

  xmlDoc.Clear();
  xmlDoc.Parse(xmlString.c_str());


  sdf::Converter::Convert(errors, &xmlDoc, &convertXmlDoc, parserConfig);
  ASSERT_TRUE(errors.empty());

  // Check nothing has been printed during Convert calls
  EXPECT_TRUE(buffer.str().empty()) << buffer.str();

  // Compare converted xml with expected
  convertedXmlStr = ElementToString(errors, xmlDoc.RootElement());
  ASSERT_TRUE(errors.empty());
  ASSERT_FALSE(convertedXmlStr.empty());

  expectedXmlStr = R"(
<sdf version="1.7">
    <world name="default">
        <model name="ParentModel">
            <model name="C">
                <model name="D">
                    <link name="E"/>
                </model>
                <model name="F">
                    <model name="G">
                        <link name="H">
                            <visual name="v1">
                                <pose relative_to="__model__">1 0 0 0 0 0</pose>
                                <geometry>
                                    <sphere>
                                        <radius>0.1</radius>
                                    </sphere>
                                </geometry>
                            </visual>
                        </link>
                    </model>
                </model>
            </model>
            <model name="ChildModel">
                <link name="L1"/>
            </model>
            <model name="A">
                <model name="B"/>
            </model>
        </model>
    </world>
</sdf>)";

  expectedXmlDoc.Clear();
  expectedXmlDoc.Parse(expectedXmlStr.c_str());

  EXPECT_EQ(ElementToString(errors, expectedXmlDoc.RootElement()),
            convertedXmlStr);
  ASSERT_TRUE(errors.empty());

  // Check some basic elements
  convertedElem =  xmlDoc.FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "sdf");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "world");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "ParentModel");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);

  // Check unnested elements
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "C");
  convertedElem = convertedElem->NextSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "ChildModel");
  EXPECT_STREQ(convertedElem->FirstChildElement()->Name(), "link");
  EXPECT_STREQ(convertedElem->FirstChildElement()->Attribute("name"), "L1");
  convertedElem = convertedElem->NextSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "A");
  EXPECT_STREQ(convertedElem->FirstChildElement()->Name(), "model");
  EXPECT_STREQ(convertedElem->FirstChildElement()->Attribute("name"), "B");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->PreviousSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  convertedElem = convertedElem->PreviousSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "C");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "D");
  EXPECT_STREQ(convertedElem->FirstChildElement()->Name(), "link");
  EXPECT_STREQ(convertedElem->FirstChildElement()->Attribute("name"), "E");
  convertedElem = convertedElem->NextSiblingElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "F");
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "model");
  EXPECT_STREQ(convertedElem->Attribute("name"), "G");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "link");
  EXPECT_STREQ(convertedElem->Attribute("name"), "H");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "visual");
  EXPECT_STREQ(convertedElem->Attribute("name"), "v1");
  EXPECT_EQ(convertedElem->NextSiblingElement(), nullptr);
  convertedElem = convertedElem->FirstChildElement();
  ASSERT_NE(convertedElem, nullptr);
  EXPECT_STREQ(convertedElem->Name(), "pose");
  EXPECT_STREQ(convertedElem->Attribute("relative_to"), "__model__");
  EXPECT_STREQ(convertedElem->NextSiblingElement()->Name(), "geometry");
}
