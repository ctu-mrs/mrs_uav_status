#include <gtest/gtest.h>

#include <mrs_uav_status/errorgraph_data.hpp>

using mrs_uav_status::errorgraphToData;
using mrs_uav_status::status::ErrorRootData;
using element_msg_t = mrs_msgs::msg::ErrorgraphGraphElement;
using error_msg_t   = mrs_msgs::msg::ErrorgraphError;

namespace
{

/* helpers //{ */

mrs_msgs::msg::ErrorgraphNodeID nodeId(const std::string &node, const std::string &component) {
  mrs_msgs::msg::ErrorgraphNodeID id;
  id.node      = node;
  id.component = component;
  return id;
}

error_msg_t generalError(const std::string &description) {
  error_msg_t error;
  error.type        = error_msg_t::TYPE_GENERAL;
  error.description = description;
  return error;
}

error_msg_t nodeWait(const std::string &node, const std::string &component) {
  error_msg_t error;
  error.type            = error_msg_t::TYPE_WAITING_FOR_NODE;
  error.waited_for_node = nodeId(node, component);
  return error;
}

error_msg_t topicWait(const std::string &topic) {
  error_msg_t error;
  error.type             = error_msg_t::TYPE_WAITING_FOR_TOPIC;
  error.waited_for_topic = topic;
  return error;
}

element_msg_t node(const uint32_t id, const std::string &name, const std::vector<error_msg_t> &errors, const std::vector<uint32_t> &waiting_for,
                   const bool error_root, const bool not_reporting = false) {
  element_msg_t element;
  element.id            = id;
  element.type          = element_msg_t::TYPE_NODE;
  element.source_node   = nodeId(name, "main");
  element.errors        = errors;
  element.waiting_for   = waiting_for;
  element.error_root    = error_root;
  element.not_reporting = not_reporting;
  return element;
}

element_msg_t topic(const uint32_t id, const std::string &name, const mrs_msgs::msg::ErrorgraphNodeID &expected_publisher, const bool error_root) {
  element_msg_t element;
  element.id                 = id;
  element.type               = element_msg_t::TYPE_TOPIC;
  element.topic_name         = name;
  element.expected_publisher = expected_publisher;
  element.error_root         = error_root;
  return element;
}

mrs_msgs::msg::Errorgraph graph(const std::vector<element_msg_t> &elements) {
  mrs_msgs::msg::Errorgraph msg;
  msg.elements = elements;
  return msg;
}

//}

} // namespace

TEST(ErrorgraphData, NodeErrors) {
  const auto data = errorgraphToData(graph({node(1, "a", {generalError("x"), nodeWait("b", "main"), topicWait("/t")}, {}, true)}));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].kind, ErrorRootData::Kind::error);
  EXPECT_EQ(data.roots[0].source, "a.main");
  EXPECT_EQ(data.roots[0].errors, (std::vector<std::string>{"x", "waiting for b.main"}));
}

TEST(ErrorgraphData, UnknownErrorTypeShowsDescription) {
  // as DiagnosticsManager, which prints the description of any error that is not a wait
  auto error      = generalError("x");
  error.type      = 200;
  const auto data = errorgraphToData(graph({node(1, "a", {error}, {}, true)}));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].errors, (std::vector<std::string>{"x"}));
}

TEST(ErrorgraphData, NotRespondingNode) {
  const auto data = errorgraphToData(graph({node(1, "a", {}, {}, true, true)}));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].kind, ErrorRootData::Kind::not_responding);
  EXPECT_EQ(data.roots[0].source, "a.main");
}

TEST(ErrorgraphData, NotRespondingNodeWithErrors) {
  // both: it stopped reporting, and its last report had an error
  const auto data = errorgraphToData(graph({node(1, "a", {generalError("x")}, {}, true, true)}));

  ASSERT_EQ(data.roots.size(), 2u);
  EXPECT_EQ(data.roots[0].kind, ErrorRootData::Kind::not_responding);
  EXPECT_EQ(data.roots[1].kind, ErrorRootData::Kind::error);
  EXPECT_EQ(data.roots[1].errors, (std::vector<std::string>{"x"}));
}

TEST(ErrorgraphData, MissingTopic) {
  const auto data = errorgraphToData(graph({
      node(1, "a", {topicWait("/t")}, {3}, false),
      node(2, "b", {topicWait("/t")}, {3}, false),
      topic(3, "/t", nodeId("p", "main"), true),
  }));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].kind, ErrorRootData::Kind::missing_topic);
  EXPECT_EQ(data.roots[0].source, "/t");
  EXPECT_EQ(data.roots[0].expected_publisher, "p.main");
  EXPECT_EQ(data.roots[0].waiting, (std::vector<std::string>{"a.main", "b.main"}));
}

TEST(ErrorgraphData, MissingTopicUnknownPublisher) {
  const auto data = errorgraphToData(graph({node(1, "a", {topicWait("/t")}, {2}, false), topic(2, "/t", mrs_msgs::msg::ErrorgraphNodeID(), true)}));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].expected_publisher, "");
}

TEST(ErrorgraphData, NotRespondingWaiterIsListedOnce) {
  // its waits are stale: it is listed once as not responding, and no topic is reported as missing
  const auto data = errorgraphToData(graph({
      node(1, "a", {topicWait("/a"), topicWait("/b")}, {2, 3}, false, true),
      topic(2, "/a", mrs_msgs::msg::ErrorgraphNodeID(), true),
      topic(3, "/b", mrs_msgs::msg::ErrorgraphNodeID(), true),
  }));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].kind, ErrorRootData::Kind::not_responding);
  EXPECT_EQ(data.roots[0].source, "a.main");
}

TEST(ErrorgraphData, NonRootsAreIgnored) {
  const auto data = errorgraphToData(graph({node(1, "a", {generalError("x")}, {}, false), node(2, "b", {}, {}, false, true)}));

  EXPECT_TRUE(data.roots.empty());
}

TEST(ErrorgraphData, UnknownIdIsSkipped) {
  // a waiting_for id that is not in the message (the topic root is still reported by its waiters)
  const auto data = errorgraphToData(graph({node(1, "a", {topicWait("/t")}, {999, 2}, false), topic(2, "/t", mrs_msgs::msg::ErrorgraphNodeID(), true)}));

  ASSERT_EQ(data.roots.size(), 1u);
  EXPECT_EQ(data.roots[0].waiting, (std::vector<std::string>{"a.main"}));
}

TEST(ErrorgraphData, Empty) {
  EXPECT_TRUE(errorgraphToData(mrs_msgs::msg::Errorgraph{}).roots.empty());
}

TEST(ErrorgraphData, OrderIsKept) {
  const auto data = errorgraphToData(graph({node(1, "b", {generalError("y")}, {}, true), node(2, "a", {generalError("x")}, {}, true)}));

  ASSERT_EQ(data.roots.size(), 2u);
  EXPECT_EQ(data.roots[0].source, "b.main");
  EXPECT_EQ(data.roots[1].source, "a.main");
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
