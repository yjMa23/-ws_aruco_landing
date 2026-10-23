// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../contact_process_noise_envelope_offline/continuous_envelope.hpp"
#include "../contact_singer_process_noise_calibration_offline/process_noise_source.hpp"
#include "source_identity.hpp"

namespace aruco_precision_landing_cpp::selected_qualified_source
{
namespace source = singer_source;
namespace pe = process_noise_envelope;
namespace op = observed_prediction_offline;

/** @brief 原H0均值帧与独立派生的离线资格Packet；不覆盖原Producer输出语义。 */
struct Frame
{
  std::string episode;
  source::Frame raw;
  op::Packet packet;
};

/**
 * @brief 因果执行冻结g=.005 Producer，并在已认证模拟统计/运动合同下派生H≤1。
 * @note 调用进程须先逐SHA认证原输入和资格证据；本类不读取GT/profile/评价或文件。
 * 仅供显式offline joint。没有runtime、像素或执行资格，不改变原模型和H0输出。
 */
class Producer
{
public:
  /** @brief 绑定单episode原身份；非法身份由原Producer抛invalid_argument。 */
  Producer(std::string episode, unsigned seed, std::uint64_t epoch)
  : producer_(std::move(episode), seed, epoch) {}

  /**
   * @brief 消费当前对齐观测，保留原21/201均值和支持，再核全200个5ms cell。
   * @param input 原NED/FRD/m/rad/s观测和连续身份；不能包含GT或未来信息。
   * @return 原Frame保持H0；新Packet只在valid/age0/support/全域通过时派生四通道H1。
   * @throws runtime_error 原身份/时钟错误、原Producer数值错误；不消费非法身份历史。
   * @note 更新单episode估计历史，无控制、owner或plant副作用；H0保留全部20端点。
   */
  Frame next(const source::Input & input)
  {
    Frame out; out.episode = input.episode; out.raw = producer_.next(input);
    auto & packet = out.packet; auto & origin = packet.origin;
    origin.epoch = input.epoch; origin.sequence = input.sequence;
    origin.origin_time = origin.publish_time = origin.receive_time = input.origin;
    origin.observation_time = input.origin - out.raw.age;
    origin.valid = out.raw.valid; origin.supported = out.raw.supported;
    origin.artifact_sha = kArtifact; origin.qualification_sha = kQualification;
    const auto envelope = pe::build(out.raw);
    packet.accepted = envelope.conditional_domain_pass;
    packet.trusted_horizon = packet.accepted ? 1. : 0.;
    packet.reason = packet.accepted ? "ACCEPTED_OFFLINE_SELECTED_JOINT_CONTINUOUS" : envelope.reason;
    if (packet.accepted) {packet.dense = envelope.anchors;}
    for (int j = 0; j < 20; ++j) {
      packet.endpoints[j] = {double(j + 1) * .05, pe::kBounds[(j + 1) * 10].p,
        packet.accepted ? "ROBUST_GAP_NECESSARY_SET_EMPTY" : packet.reason};
    }
    return out;
  }

private:
  singer_process_noise_calibration_offline::Producer producer_;
};
}  // namespace aruco_precision_landing_cpp::selected_qualified_source
