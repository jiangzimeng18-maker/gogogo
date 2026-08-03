#ifndef RESTAURANT_3D_CLEAN_ARM_SEQUENCE_HPP
#define RESTAURANT_3D_CLEAN_ARM_SEQUENCE_HPP

#include <XmlRpcValue.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "restaurant_3d_clean/trash_drop_region.hpp"

namespace restaurant_arm_sequence {

using ArmPoint = restaurant_trash_drop::ArmPoint;

enum class Action {
  kMove,
  kPath,
  kClaw,
  kServo,
  kWait,
  kSequence
};

struct Step {
  std::string name;
  Action action = Action::kWait;
  std::vector<ArmPoint> points;
  std::map<std::string, ArmPoint> targets;
  bool task_frame = false;
  int servo_id = 0;
  int angle = 0;
  int speed = 0;
  double seconds = 0.0;
  double settle_s = -1.0;
  double step_mm = -1.0;
  double period_s = -1.0;
  std::string sequence;
};

using SequenceMap = std::map<std::string, std::vector<Step> >;
using BindingMap = std::map<std::string, std::string>;

inline bool number(const XmlRpc::XmlRpcValue& value, double& result) {
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    result = static_cast<int>(value);
    return std::isfinite(result);
  }
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    result = static_cast<double>(value);
    return std::isfinite(result);
  }
  return false;
}

inline bool integer(const XmlRpc::XmlRpcValue& value, int& result) {
  if (value.getType() != XmlRpc::XmlRpcValue::TypeInt) {
    return false;
  }
  result = static_cast<int>(value);
  return true;
}

inline bool optionalNonNegative(
    const XmlRpc::XmlRpcValue& value, const std::string& field,
    double& result, std::string& error) {
  if (!value.hasMember(field)) {
    return true;
  }
  if (!number(value[field], result) || result < 0.0) {
    error = field + " 必须是有限非负数";
    return false;
  }
  return true;
}

inline bool parsePoint(
    const XmlRpc::XmlRpcValue& value, const std::string& parameter,
    ArmPoint& point, std::string& error) {
  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !value.hasMember("x") || !value.hasMember("y") ||
      !value.hasMember("z") || !number(value["x"], point.x) ||
      !number(value["y"], point.y) || !number(value["z"], point.z)) {
    error = parameter + " 必须包含有限数字 x/y/z";
    return false;
  }
  return true;
}

inline bool parseStep(
    const XmlRpc::XmlRpcValue& value, const std::string& parameter,
    std::size_t index, Step& step, std::string& error) {
  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    error = parameter + " 必须是 YAML mapping";
    return false;
  }

  if (value.hasMember("name")) {
    if (value["name"].getType() != XmlRpc::XmlRpcValue::TypeString) {
      error = parameter + "/name 如果填写，必须是字符串";
      return false;
    }
    step.name = static_cast<std::string>(value["name"]);
  }
  if (step.name.empty()) {
    step.name = "步骤 " + std::to_string(index + 1);
  }

  if (!value.hasMember("action") ||
      value["action"].getType() != XmlRpc::XmlRpcValue::TypeString) {
    error = parameter + "/action 缺失或不是字符串";
    return false;
  }
  const std::string action = static_cast<std::string>(value["action"]);

  if (action == "move" || action == "path") {
    step.action = action == "move" ? Action::kMove : Action::kPath;
    if (value.hasMember("frame")) {
      if (value["frame"].getType() != XmlRpc::XmlRpcValue::TypeString) {
        error = parameter + "/frame 必须是 robot 或 task";
        return false;
      }
      const std::string frame = static_cast<std::string>(value["frame"]);
      if (frame != "robot" && frame != "task") {
        error = parameter + "/frame 必须是 robot 或 task";
        return false;
      }
      step.task_frame = frame == "task";
    }
    if (!optionalNonNegative(value, "settle_s", step.settle_s, error)) {
      error = parameter + "/" + error;
      return false;
    }
    if (step.action == Action::kMove) {
      const bool has_targets = value.hasMember("targets");
      const bool has_direct_point = value.hasMember("x") ||
                                    value.hasMember("y") ||
                                    value.hasMember("z");
      if (has_targets) {
        if (has_direct_point) {
          error = parameter + "/move 不能同时填写 x/y/z 和 targets";
          return false;
        }
        if (value["targets"].getType() !=
                XmlRpc::XmlRpcValue::TypeStruct ||
            value["targets"].size() == 0) {
          error = parameter + "/targets 必须是非空的“选择键 -> XYZ”mapping";
          return false;
        }
        for (auto iterator = value["targets"].begin();
             iterator != value["targets"].end(); ++iterator) {
          const std::string selector = iterator->first;
          ArmPoint target{};
          if (selector.empty() ||
              !parsePoint(iterator->second,
                          parameter + "/targets/" + selector,
                          target, error)) {
            if (selector.empty()) {
              error = parameter + "/targets 的选择键不得为空";
            }
            return false;
          }
          step.targets[selector] = target;
        }
        return true;
      }
      ArmPoint point{};
      if (!parsePoint(value, parameter, point, error)) {
        return false;
      }
      step.points.push_back(point);
      return true;
    }

    if (!value.hasMember("points") ||
        value["points"].getType() != XmlRpc::XmlRpcValue::TypeArray ||
        value["points"].size() == 0) {
      error = parameter + "/points 必须是非空 XYZ 列表";
      return false;
    }
    for (int point_index = 0; point_index < value["points"].size();
         ++point_index) {
      ArmPoint point{};
      if (!parsePoint(
              value["points"][point_index],
              parameter + "/points[" + std::to_string(point_index) + "]",
              point, error)) {
        return false;
      }
      step.points.push_back(point);
    }
    if (value.hasMember("step_mm")) {
      if (!number(value["step_mm"], step.step_mm) || step.step_mm <= 0.0) {
        error = parameter + "/step_mm 必须是有限正数";
        return false;
      }
    }
    if (value.hasMember("period_s")) {
      if (!number(value["period_s"], step.period_s) || step.period_s <= 0.0) {
        error = parameter + "/period_s 必须是有限正数";
        return false;
      }
    }
    return true;
  }

  if (action == "claw") {
    step.action = Action::kClaw;
    if (!value.hasMember("angle") || !integer(value["angle"], step.angle) ||
        step.angle < -600 || step.angle > 600) {
      error = parameter + "/angle 必须是夹爪实际范围 [-600,600] 内的整数";
      return false;
    }
    if (!value.hasMember("speed") || !integer(value["speed"], step.speed) ||
        step.speed < 1 || step.speed > 1000) {
      error = parameter + "/speed 必须是协议范围 [1,1000] 内的整数";
      return false;
    }
    if (!optionalNonNegative(value, "settle_s", step.settle_s, error)) {
      error = parameter + "/" + error;
      return false;
    }
    return true;
  }

  if (action == "servo") {
    step.action = Action::kServo;
    if (!value.hasMember("id") || !integer(value["id"], step.servo_id) ||
        step.servo_id < 1 || step.servo_id > 6) {
      error = parameter + "/id 必须是实际舵机编号 [1,6] 内的整数";
      return false;
    }
    if (!value.hasMember("angle") || !integer(value["angle"], step.angle) ||
        step.angle < std::numeric_limits<std::int16_t>::min() ||
        step.angle > std::numeric_limits<std::int16_t>::max()) {
      error = parameter + "/angle 必须是 int16 范围内的整数";
      return false;
    }
    if (!value.hasMember("speed") || !integer(value["speed"], step.speed) ||
        step.speed < 1 || step.speed > 1000) {
      error = parameter + "/speed 必须是协议范围 [1,1000] 内的整数";
      return false;
    }
    if (!optionalNonNegative(value, "settle_s", step.settle_s, error)) {
      error = parameter + "/" + error;
      return false;
    }
    return true;
  }

  if (action == "wait") {
    step.action = Action::kWait;
    if (!value.hasMember("seconds") ||
        !number(value["seconds"], step.seconds) || step.seconds < 0.0) {
      error = parameter + "/seconds 必须是有限非负数";
      return false;
    }
    return true;
  }

  if (action == "sequence") {
    step.action = Action::kSequence;
    if (!value.hasMember("sequence") ||
        value["sequence"].getType() != XmlRpc::XmlRpcValue::TypeString) {
      error = parameter + "/sequence 必须是非空字符串";
      return false;
    }
    step.sequence = static_cast<std::string>(value["sequence"]);
    if (step.sequence.empty()) {
      error = parameter + "/sequence 不得为空";
      return false;
    }
    return true;
  }

  error = parameter +
          "/action 只能是 move、path、claw、servo、wait 或 sequence";
  return false;
}

inline bool parseSequences(
    const XmlRpc::XmlRpcValue& value, SequenceMap& sequences,
    std::string& error) {
  sequences.clear();
  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    error = "arm_sequences 必须是“任意名称 -> 动作列表”的 YAML mapping";
    return false;
  }
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    const std::string name = iterator->first;
    const XmlRpc::XmlRpcValue& raw_steps = iterator->second;
    if (name.empty() ||
        raw_steps.getType() != XmlRpc::XmlRpcValue::TypeArray) {
      error = "arm_sequences/" + name + " 必须是动作列表";
      return false;
    }
    std::vector<Step> steps;
    steps.reserve(raw_steps.size());
    for (int index = 0; index < raw_steps.size(); ++index) {
      Step step;
      if (!parseStep(
              raw_steps[index],
              "arm_sequences/" + name + "[" + std::to_string(index) + "]",
              static_cast<std::size_t>(index), step, error)) {
        return false;
      }
      steps.push_back(step);
    }
    sequences[name] = steps;
  }
  return true;
}

inline bool parseBindings(
    const XmlRpc::XmlRpcValue& value, BindingMap& bindings,
    std::string& error) {
  bindings.clear();
  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    error = "arm_bindings 必须是“用途 -> 任意动作表名称”的 YAML mapping";
    return false;
  }
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    if (iterator->second.getType() != XmlRpc::XmlRpcValue::TypeString) {
      error = "arm_bindings/" + iterator->first + " 必须是字符串";
      return false;
    }
    const std::string sequence = static_cast<std::string>(iterator->second);
    if (sequence.empty()) {
      error = "arm_bindings/" + iterator->first + " 不得为空";
      return false;
    }
    bindings[iterator->first] = sequence;
  }
  return true;
}

inline bool expandSequenceImpl(
    const std::string& name, const SequenceMap& sequences,
    std::set<std::string>& stack, std::vector<Step>& expanded,
    std::string& error) {
  const auto found = sequences.find(name);
  if (found == sequences.end()) {
    error = "动作表不存在：" + name;
    return false;
  }
  if (!stack.insert(name).second) {
    error = "动作表 sequence 引用形成循环：" + name;
    return false;
  }
  for (const Step& step : found->second) {
    if (step.action == Action::kSequence) {
      if (!expandSequenceImpl(
              step.sequence, sequences, stack, expanded, error)) {
        return false;
      }
    } else {
      expanded.push_back(step);
    }
  }
  stack.erase(name);
  return true;
}

inline bool expandSequence(
    const std::string& name, const SequenceMap& sequences,
    std::vector<Step>& expanded, std::string& error) {
  expanded.clear();
  std::set<std::string> stack;
  return expandSequenceImpl(name, sequences, stack, expanded, error);
}

inline bool boundSequence(
    const std::string& binding, const BindingMap& bindings,
    const SequenceMap& sequences, std::vector<Step>& expanded,
    std::string& sequence_name, std::string& error,
    const std::string& selector = std::string()) {
  const auto found = bindings.find(binding);
  if (found == bindings.end()) {
    error = "arm_bindings 缺少当前流程需要的用途：" + binding;
    return false;
  }
  sequence_name = found->second;
  if (!expandSequence(sequence_name, sequences, expanded, error)) {
    return false;
  }
  for (std::size_t index = 0; index < expanded.size(); ++index) {
    Step& step = expanded[index];
    if (step.targets.empty()) {
      continue;
    }
    if (selector.empty()) {
      error = "动作表 " + sequence_name + " 的步骤 " +
              std::to_string(index + 1) + "（" + step.name +
              "）使用 targets，但当前流程没有提供选择键";
      return false;
    }
    const auto target = step.targets.find(selector);
    if (target == step.targets.end()) {
      std::ostringstream options;
      for (auto iterator = step.targets.begin();
           iterator != step.targets.end(); ++iterator) {
        if (iterator != step.targets.begin()) {
          options << ",";
        }
        options << iterator->first;
      }
      error = "动作表 " + sequence_name + " 的步骤 " +
              std::to_string(index + 1) + "（" + step.name +
              "）没有 targets/" + selector + "；可用键=" + options.str();
      return false;
    }
    step.points.clear();
    step.points.push_back(target->second);
  }
  return true;
}

inline const char* actionName(Action action) {
  switch (action) {
    case Action::kMove:
      return "move";
    case Action::kPath:
      return "path";
    case Action::kClaw:
      return "claw";
    case Action::kServo:
      return "servo";
    case Action::kWait:
      return "wait";
    case Action::kSequence:
      return "sequence";
  }
  return "unknown";
}

}  // namespace restaurant_arm_sequence

#endif
