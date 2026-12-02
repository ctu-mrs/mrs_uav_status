#pragma once

/* includes //{ */

#include <algorithm>
#include <string>
#include <vector>

#include <mrs_msgs/msg/errorgraph.hpp>

#include <mrs_uav_status/status/data_types.hpp>

//}

namespace mrs_uav_status
{

/* errorgraphToData() //{ */

// The error roots of the graph DiagnosticsManager publishes, with the content of the lines it renders into
// GeneralRobotInfo.errors: a node root that stopped reporting is not_responding, its errors (descriptions and waits for
// nodes; waits for topics are left out, the topic's own root says more) an error; a topic root is a missing_topic listing
// the nodes waiting for it, a waiting node that stopped reporting is not_responding instead (its wait is stale). Each
// not_responding source is listed once, ids missing from the message are skipped, the message's order is kept.
inline status::ErrorgraphData errorgraphToData(const mrs_msgs::msg::Errorgraph &msg) {

  using element_t = mrs_msgs::msg::ErrorgraphGraphElement;
  using error_t   = mrs_msgs::msg::ErrorgraphError;

  const auto name = [](const mrs_msgs::msg::ErrorgraphNodeID &id) { return id.node + "." + id.component; };

  status::ErrorgraphData data;

  const auto add_not_responding = [&data](const std::string &source) {
    const bool listed = std::any_of(data.roots.begin(), data.roots.end(),
                                    [&source](const auto &root) { return root.kind == status::ErrorRootData::Kind::not_responding && root.source == source; });
    if (!listed) {
      status::ErrorRootData root;
      root.kind   = status::ErrorRootData::Kind::not_responding;
      root.source = source;
      data.roots.push_back(root);
    }
  };

  for (const auto &element : msg.elements) {
    if (!element.error_root) {
      continue;
    }

    if (element.type == element_t::TYPE_NODE) {
      if (element.not_reporting) {
        add_not_responding(name(element.source_node));
      }

      std::vector<std::string> errors;
      for (const auto &error : element.errors) {
        if (error.type == error_t::TYPE_WAITING_FOR_NODE) {
          errors.push_back("waiting for " + name(error.waited_for_node));
        } else if (error.type != error_t::TYPE_WAITING_FOR_TOPIC) {
          errors.push_back(error.description);
        }
      }
      if (!errors.empty()) {
        status::ErrorRootData root;
        root.kind   = status::ErrorRootData::Kind::error;
        root.source = name(element.source_node);
        root.errors = errors;
        data.roots.push_back(root);
      }
      continue;
    }

    status::ErrorRootData topic;
    topic.kind   = status::ErrorRootData::Kind::missing_topic;
    topic.source = element.topic_name;
    if (!element.expected_publisher.node.empty() || !element.expected_publisher.component.empty()) {
      topic.expected_publisher = name(element.expected_publisher);
    }

    for (const auto &waiter : msg.elements) {
      if (std::find(waiter.waiting_for.begin(), waiter.waiting_for.end(), element.id) == waiter.waiting_for.end()) {
        continue;
      }
      if (waiter.not_reporting) {
        add_not_responding(name(waiter.source_node));
      } else {
        if (std::find(topic.waiting.begin(), topic.waiting.end(), name(waiter.source_node)) == topic.waiting.end()) {
          topic.waiting.push_back(name(waiter.source_node));
        }
      }
    }

    if (!topic.waiting.empty()) {
      data.roots.push_back(topic);
    }
  }

  return data;
}

//}

} // namespace mrs_uav_status
