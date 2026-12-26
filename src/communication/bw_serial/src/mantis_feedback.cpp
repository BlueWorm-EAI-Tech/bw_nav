#include "bw_serial/mantis_comm_node.hpp"
#include "bw_serial/v3_frame_codec.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iterator>
#include <sstream>

namespace bw_serial
{
    bool MantisCommNode::decode_mantis_feedback(const std::vector<uint8_t> &frame)
    {
        if (this->protocol_version_ == MantisProtocolVersion::V1)
        {
            if (frame.size() != MANTIS_FEEDBACK_SIZE)
            {
                RCLCPP_WARN(this->get_logger(), "Invalid v1 feedback frame size: %zu", frame.size());
                return false;
            }
            const auto feedback_v1 = deserialize<MantisFeedback_t>(frame.data());
            uint16_t calculated_crc = 0;
            this->mamtis_feedback_.frame_header = feedback_v1.frame_header;
            this->mamtis_feedback_.frame_length = feedback_v1.frame_length;
            this->mamtis_feedback_.wave_hand_switch = feedback_v1.wave_hand_switch;
            this->mamtis_feedback_.res2 = feedback_v1.res2;
            this->mamtis_feedback_.res3 = feedback_v1.res3;
            this->mamtis_feedback_.pelvis_height = feedback_v1.pelvis_height;
            this->mamtis_feedback_.left_shoulder_pitch_cur = feedback_v1.left_shoulder_pitch_cur;
            this->mamtis_feedback_.left_shoulder_roll_cur = feedback_v1.left_shoulder_roll_cur;
            this->mamtis_feedback_.left_shoulder_yaw_cur = feedback_v1.left_shoulder_yaw_cur;
            this->mamtis_feedback_.left_elbow_pitch_cur = feedback_v1.left_elbow_pitch_cur;
            this->mamtis_feedback_.left_wrist_roll_cur = feedback_v1.left_wrist_roll_cur;
            this->mamtis_feedback_.left_wrist_pitch_cur = feedback_v1.left_wrist_pitch_cur;
            this->mamtis_feedback_.left_wrist_yaw_cur = feedback_v1.left_wrist_yaw_cur;
            this->mamtis_feedback_.left_gripper_cur = feedback_v1.left_gripper_cur;
            this->mamtis_feedback_.right_shoulder_pitch_cur = feedback_v1.right_shoulder_pitch_cur;
            this->mamtis_feedback_.right_shoulder_roll_cur = feedback_v1.right_shoulder_roll_cur;
            this->mamtis_feedback_.right_shoulder_yaw_cur = feedback_v1.right_shoulder_yaw_cur;
            this->mamtis_feedback_.right_elbow_pitch_cur = feedback_v1.right_elbow_pitch_cur;
            this->mamtis_feedback_.right_wrist_roll_cur = feedback_v1.right_wrist_roll_cur;
            this->mamtis_feedback_.right_wrist_pitch_cur = feedback_v1.right_wrist_pitch_cur;
            this->mamtis_feedback_.right_wrist_yaw_cur = feedback_v1.right_wrist_yaw_cur;
            this->mamtis_feedback_.right_gripper_cur = feedback_v1.right_gripper_cur;
            this->mamtis_feedback_.head_pitch_cur = feedback_v1.head_pitch_cur;
            this->mamtis_feedback_.head_yaw_cur = feedback_v1.head_yaw_cur;
            this->mamtis_feedback_.left_force_feedback = feedback_v1.left_force_feedback;
            this->mamtis_feedback_.right_force_feedback = feedback_v1.right_force_feedback;
            this->mamtis_feedback_.frame_tail = feedback_v1.frame_tail;
            this->mamtis_feedback_.crc16 = feedback_v1.crc16;
            crc16_update(&calculated_crc, frame.data(), frame.size() - 2);
            if (calculated_crc != feedback_v1.crc16)
            {
                RCLCPP_WARN(this->get_logger(), "V1 CRC check failed: calculated=0x%04X, received=0x%04X",
                            calculated_crc, feedback_v1.crc16);
                return false;
            }
            return true;
        }

        if (this->protocol_version_ == MantisProtocolVersion::V2)
        {
            if (frame.size() != MANTIS_FEEDBACK_V2_SIZE)
            {
                RCLCPP_WARN(this->get_logger(), "Invalid v2 feedback frame size: %zu", frame.size());
                return false;
            }
            const auto feedback_v2 = deserialize<MantisFeedbackV2_t>(frame.data());
            if (feedback_v2.frame_header != MANTIS_FEEDBACK_V2_HEADER ||
                feedback_v2.frame_length != static_cast<uint8_t>(MANTIS_FEEDBACK_V2_SIZE) ||
                feedback_v2.packet1_tail != MANTIS_FEEDBACK_V2_PACKET1_TAIL ||
                feedback_v2.packet2_header != MANTIS_FEEDBACK_V2_PACKET2_HEADER ||
                feedback_v2.packet2_tail != MANTIS_FEEDBACK_V2_PACKET2_TAIL ||
                feedback_v2.packet3_header != MANTIS_FEEDBACK_V2_PACKET3_HEADER ||
                feedback_v2.packet3_tail != MANTIS_FEEDBACK_V2_PACKET3_TAIL ||
                feedback_v2.packet4_header != MANTIS_FEEDBACK_V2_PACKET4_HEADER ||
                feedback_v2.frame_tail != MANTIS_FEEDBACK_V2_TAIL)
            {
                RCLCPP_WARN(this->get_logger(), "Invalid v2 feedback frame markers");
                return false;
            }

            this->mantis_feedback_v2_ = feedback_v2;
            return true;
        }

        if (this->is_v3_auto_detection_pending() &&
            frame.size() == MANTIS_FEEDBACK_V3_CHASSIS_WIRE_SIZE &&
            frame[2] == MANTIS_FEEDBACK_V3_CHASSIS_TYPE)
        {
            if (!decode_v3_chassis_feedback_frame(frame, &this->mantis_feedback_v3_chassis_))
                return false;

            this->log_rx_v3_chassis_frame(this->mantis_feedback_v3_chassis_);
            this->v3_hardware_shape_.store(V3HardwareShape::CHASSIS_ONLY);
            this->switch_to_v3_chassis_mode();
            this->configure_v3_chassis_joint_state_names();
            this->publish_available_arms(0U);
            RCLCPP_INFO(
                this->get_logger(),
                "V3 hardware shape detected: chassis-only (switching to 0x21/0x22 payloads)");
        }

        if (this->is_v3_chassis_protocol())
        {
            if (!decode_v3_chassis_feedback_frame(frame, &this->mantis_feedback_v3_chassis_))
            {
                return false;
            }

            this->log_rx_v3_chassis_frame(this->mantis_feedback_v3_chassis_);

            const uint8_t status = this->mantis_feedback_v3_chassis_.status_flags;
            const bool feedback_status_changed =
                !this->has_logged_v3_feedback_status_ ||
                status != this->last_logged_v3_status_flags_;
            if (feedback_status_changed)
            {
                this->has_logged_v3_feedback_status_ = true;
                this->last_logged_v3_status_flags_ = status;
                RCLCPP_INFO(
                    this->get_logger(),
                    "V3 chassis feedback status changed: flags=0x%02X "
                    "(power=%u chassis=%u pelvis=%u wheels=0x%02X)",
                    status,
                    (status >> 0U) & 0x01U,
                    (status >> 1U) & 0x01U,
                    (status >> 2U) & 0x01U,
                    (status >> 3U) & 0x0FU);
            }
            return true;
        }

        if (frame.size() != MANTIS_FEEDBACK_V3_WIRE_SIZE)
        {
            // RCLCPP_WARN_THROTTLE(
            //     this->get_logger(),
            //     *this->get_clock(),
            //     5000,
            //     "Invalid v3 feedback frame size: %zu",
            //     frame.size());
            return false;
        }

        if (!decode_v3_feedback_frame(frame, &this->mantis_feedback_v3_))
        {
            // RCLCPP_WARN_THROTTLE(
            //     this->get_logger(),
            //     *this->get_clock(),
            //     5000,
            //     "Invalid v3 feedback wire frame");
            return false;
        }

        logger_mantis_feedback_v3(this->mantis_feedback_v3_);
        this->log_rx_v3_frame(this->mantis_feedback_v3_);

        if (this->auto_detect_hardware_shape_ &&
            this->v3_hardware_shape_.load() == V3HardwareShape::UNKNOWN)
        {
            this->v3_hardware_shape_.store(V3HardwareShape::FULL_BODY);
            this->publish_available_arms(0x03U);
            RCLCPP_INFO(
                this->get_logger(),
                "V3 hardware shape detected: full-body (keeping 0x01/0x02 payloads)");
        }

        const bool feedback_status_changed =
            !this->has_logged_v3_feedback_status_ ||
            this->mantis_feedback_v3_.status_flags != this->last_logged_v3_status_flags_ ||
            this->mantis_feedback_v3_.left_arm_status_flags !=
                this->last_logged_v3_left_arm_status_flags_ ||
            this->mantis_feedback_v3_.right_arm_status_flags !=
                this->last_logged_v3_right_arm_status_flags_ ||
            this->mantis_feedback_v3_.chassis_status_flags !=
                this->last_logged_v3_chassis_status_flags_;
        if (feedback_status_changed)
        {
            this->has_logged_v3_feedback_status_ = true;
            this->last_logged_v3_status_flags_ = this->mantis_feedback_v3_.status_flags;
            this->last_logged_v3_left_arm_status_flags_ =
                this->mantis_feedback_v3_.left_arm_status_flags;
            this->last_logged_v3_right_arm_status_flags_ =
                this->mantis_feedback_v3_.right_arm_status_flags;
            this->last_logged_v3_chassis_status_flags_ =
                this->mantis_feedback_v3_.chassis_status_flags;
            RCLCPP_INFO(
                this->get_logger(),
                "V3 feedback status changed: system=0x%02X (power=%u left=%u right=%u chassis=%u) "
                "left_motors=0x%02X right_motors=0x%02X chassis_motors=0x%02X",
                this->mantis_feedback_v3_.status_flags,
                (this->mantis_feedback_v3_.status_flags >> 0U) & 0x01U,
                (this->mantis_feedback_v3_.status_flags >> 1U) & 0x01U,
                (this->mantis_feedback_v3_.status_flags >> 2U) & 0x01U,
                (this->mantis_feedback_v3_.status_flags >> 3U) & 0x01U,
                this->mantis_feedback_v3_.left_arm_status_flags,
                this->mantis_feedback_v3_.right_arm_status_flags,
                this->mantis_feedback_v3_.chassis_status_flags);
        }
        return true;
    }

    void MantisCommNode::async_receive_message()
    {
        auto port = serial_driver_->port();

        // 设置接收回调函数
        port->async_receive(
            [this](const std::vector<uint8_t> &data, const size_t &size)
            {
                if (size > 0 && size <= data.size() && rclcpp::ok(this->get_node_base_interface()->get_context()))
                {
                    this->v3_rx_callback_count_.fetch_add(1U, std::memory_order_relaxed);
                    this->v3_rx_byte_count_.fetch_add(size, std::memory_order_relaxed);
                    // 处理接收到的数据
                    // RCLCPP_INFO(this->get_logger(), "Received %zu bytes from serial port", size);
                    this->receive_data_buffer.insert(
                        receive_data_buffer.end(), data.begin(), data.begin() + size);
                    if (this->protocol_version_ == MantisProtocolVersion::V3 ||
                        this->is_v3_chassis_protocol())
                    {
                        const bool auto_detect_pending = this->is_v3_auto_detection_pending();
                        const uint8_t expected_frame_type = this->is_v3_chassis_protocol()
                            ? MANTIS_FEEDBACK_V3_CHASSIS_TYPE
                            : MANTIS_FEEDBACK_V3_TYPE;
                        const uint16_t expected_payload_length = this->is_v3_chassis_protocol()
                            ? MANTIS_FEEDBACK_V3_CHASSIS_PAYLOAD_LENGTH
                            : MANTIS_FEEDBACK_V3_PAYLOAD_LENGTH;
                        while (receive_data_buffer.size() >= 2)
                        {
                            const uint8_t header_pattern[2] = {
                                MANTIS_V3_FRAME_HEADER_BYTE_0,
                                MANTIS_V3_FRAME_HEADER_BYTE_1};
                            auto it = std::search(
                                receive_data_buffer.begin(),
                                receive_data_buffer.end(),
                                std::begin(header_pattern),
                                std::end(header_pattern));
                            if (it == receive_data_buffer.end())
                            {
                                if (!receive_data_buffer.empty() &&
                                    receive_data_buffer.back() == MANTIS_V3_FRAME_HEADER_BYTE_0)
                                {
                                    receive_data_buffer.erase(
                                        receive_data_buffer.begin(),
                                        receive_data_buffer.end() - 1);
                                }
                                else
                                {
                                    receive_data_buffer.clear();
                                }
                                break;
                            }

                            if (it != receive_data_buffer.begin())
                            {
                                receive_data_buffer.erase(receive_data_buffer.begin(), it);
                            }

                            if (receive_data_buffer.size() < MANTIS_V3_WIRE_PREFIX_SIZE)
                            {
                                break;
                            }

                            const uint8_t frame_type = receive_data_buffer[2];
                            const auto payload_length =
                                static_cast<size_t>(receive_data_buffer[3]) |
                                (static_cast<size_t>(receive_data_buffer[4]) << 8U);
                            const bool expected_frame =
                                auto_detect_pending
                                    ? ((frame_type == MANTIS_FEEDBACK_V3_TYPE &&
                                       payload_length == MANTIS_FEEDBACK_V3_PAYLOAD_LENGTH) ||
                                       (frame_type == MANTIS_FEEDBACK_V3_CHASSIS_TYPE &&
                                        payload_length == MANTIS_FEEDBACK_V3_CHASSIS_PAYLOAD_LENGTH))
                                    : (frame_type == expected_frame_type &&
                                       payload_length == expected_payload_length);
                            if (!expected_frame)
                            {
                                this->serial_rx_reject_count_.fetch_add(1U, std::memory_order_relaxed);
                                if (this->serial_frame_log_due(this->last_serial_rx_log_time_))
                                {
                                    const uint64_t rejected = this->serial_rx_reject_count_.load(
                                        std::memory_order_relaxed);
                                    if (auto_detect_pending)
                                    {
                                        RCLCPP_WARN(
                                            this->get_logger(),
                                            "RX v3 frame rejected (%llu total): type=0x%02X len=%u, "
                                            "expected type=0x02/248 or 0x22/37 during shape probing",
                                            static_cast<unsigned long long>(rejected),
                                            static_cast<unsigned>(frame_type),
                                            static_cast<unsigned>(payload_length));
                                    }
                                    else
                                    {
                                        RCLCPP_WARN(
                                            this->get_logger(),
                                            "RX v3 frame rejected (%llu total): type=0x%02X len=%u, "
                                            "expected type=0x%02X len=%u",
                                            static_cast<unsigned long long>(rejected),
                                            static_cast<unsigned>(frame_type),
                                            static_cast<unsigned>(payload_length),
                                            static_cast<unsigned>(expected_frame_type),
                                            static_cast<unsigned>(expected_payload_length));
                                    }
                                }
                                receive_data_buffer.erase(receive_data_buffer.begin());
                                continue;
                            }

                            const size_t frame_size = MANTIS_V3_WIRE_PREFIX_SIZE +
                                payload_length + MANTIS_V3_WIRE_CRC_SIZE;
                            if (receive_data_buffer.size() < frame_size)
                            {
                                break;
                            }

                            std::vector<uint8_t> frame(
                                receive_data_buffer.begin(),
                                receive_data_buffer.begin() + frame_size);
                            if (this->decode_mantis_feedback(frame))
                            {
                                this->v3_rx_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                                this->update_latest_pelvis_feedback();
                                if (this->should_publish_v3_ros_feedback())
                                {
                                    this->publish_joint_states_fdb();
                                    this->publish_force_fdb();
                                    this->publish_wave_hand_switch();
                                }
                                receive_data_buffer.erase(
                                    receive_data_buffer.begin(),
                                    receive_data_buffer.begin() + frame_size);
                            }
                            else
                            {
                                receive_data_buffer.erase(receive_data_buffer.begin());
                            }
                        }
                    }
                    else
                    {
                        const size_t feedback_frame_size = this->protocol_version_ == MantisProtocolVersion::V1
                                                               ? MANTIS_FEEDBACK_SIZE
                                                               : MANTIS_FEEDBACK_V2_SIZE;
                        const uint8_t feedback_header = this->protocol_version_ == MantisProtocolVersion::V1
                                                            ? MANTIS_FEEDBACK_HEADER
                                                            : MANTIS_FEEDBACK_V2_HEADER;
                        const uint8_t feedback_tail = this->protocol_version_ == MantisProtocolVersion::V1
                                                          ? MANTIS_FEEDBACK_TAIL
                                                          : MANTIS_FEEDBACK_V2_TAIL;

                        while (receive_data_buffer.size() >= feedback_frame_size)
                        { // 为一帧长度
#if 0                 // 打印十六进制原始数据
                    std::stringstream ss;
                    ss << std::hex << std::setfill('0');
                    for (size_t i = 0; i < receive_data_buffer.size(); ++i)
                    {
                        ss << " 0x" << std::setw(2) << static_cast<int>(receive_data_buffer[i]);
                    }
                    RCLCPP_INFO(this->get_logger(), "Received %ld bytes:%s",  receive_data_buffer.size(), ss.str().c_str());
#endif
                            // 查找帧头
                            auto it = std::find(receive_data_buffer.begin(), receive_data_buffer.end(), feedback_header);
                            if (it == receive_data_buffer.end() || std::distance(it, receive_data_buffer.end()) < static_cast<int>(feedback_frame_size))
                            {
                                // 没有帧头或剩余数据不足一帧，等待下次
                                break;
                            }
                            // 检查帧尾 - V1和V2协议的帧尾位置不同
                            // V1协议: frame_tail在倒数第1字节，CRC16在倒数第2-1字节
                            // V2协议: frame_tail在倒数第1字节
                            const int tail_offset = (this->protocol_version_ == MantisProtocolVersion::V1) ? 3 : 1;
                            if (*(it + feedback_frame_size - tail_offset) == feedback_tail)
                            {
                                // 提取并处理一帧数据
                                std::vector<uint8_t> frame(it, it + feedback_frame_size);
                                if (!this->decode_mantis_feedback(frame))
                                {
                                    receive_data_buffer.erase(receive_data_buffer.begin(), it + feedback_frame_size);
                                    continue;
                                }
                                this->publish_joint_states_fdb();
                                this->publish_force_fdb(); // 添加力反馈发布
                                this->publish_wave_hand_switch();
                                // 移除已处理数据
                                receive_data_buffer.erase(receive_data_buffer.begin(), it + feedback_frame_size);
                            }
                            else
                            {
                                // 帧头后不是合法帧，丢弃该帧头，继续查找
                                receive_data_buffer.erase(receive_data_buffer.begin(), it + 1);
                            }
                        }
                    }
                }
                // SerialPort::async_receive_handler schedules the next read.
                // Re-entering async_receive here replaces the executing callback
                // and starts a second read on the same buffer.
            });
    }

    bool MantisCommNode::should_publish_v3_ros_feedback()
    {
        const auto now = std::chrono::steady_clock::now();
        const double period_sec = 1.0 / this->v3_feedback_publish_frequency_hz_;
        if (this->last_v3_feedback_publish_time_.time_since_epoch().count() != 0 &&
            std::chrono::duration<double>(
                now - this->last_v3_feedback_publish_time_).count() < period_sec)
        {
            return false;
        }
        this->last_v3_feedback_publish_time_ = now;
        return true;
    }

    void MantisCommNode::publish_available_arms(uint8_t mask)
    {
        if (!this->available_arms_pub_)
            return;
        std_msgs::msg::UInt8 message;
        message.data = static_cast<uint8_t>(mask & 0x03U);
        this->available_arms_pub_->publish(message);
    }

    void MantisCommNode::publish_joint_states_fdb()
    {
        this->update_latest_pelvis_feedback();

        if (this->protocol_version_ == MantisProtocolVersion::V2) {
            // ===== V2 协议：数据填入 joint_state_fdb_V2 =====
            this->joint_state_fdb_V2.header.stamp = this->now();
            this->joint_state_fdb_V2.header.frame_id = "mantis";

            this->joint_state_fdb_V2.position = {
                this->mantis_feedback_v2_.pelvis_height,
                this->mantis_feedback_v2_.left_joint_pos_0,
                this->mantis_feedback_v2_.left_joint_pos_1,
                this->mantis_feedback_v2_.left_joint_pos_2,
                this->mantis_feedback_v2_.left_joint_pos_3,
                this->mantis_feedback_v2_.left_joint_pos_4,
                this->mantis_feedback_v2_.left_joint_pos_5,
                this->mantis_feedback_v2_.left_joint_pos_6,
                this->mantis_feedback_v2_.left_joint_pos_7,
                this->mantis_feedback_v2_.right_joint_pos_0,
                this->mantis_feedback_v2_.right_joint_pos_1,
                this->mantis_feedback_v2_.right_joint_pos_2,
                this->mantis_feedback_v2_.right_joint_pos_3,
                this->mantis_feedback_v2_.right_joint_pos_4,
                this->mantis_feedback_v2_.right_joint_pos_5,
                this->mantis_feedback_v2_.right_joint_pos_6,
                this->mantis_feedback_v2_.right_joint_pos_7,
                this->mantis_feedback_v2_.head_pitch_pos,
                this->mantis_feedback_v2_.head_yaw_pos,
                this->mantis_feedback_v2_.wheel_front_left_enc,
                this->mantis_feedback_v2_.wheel_front_right_enc,
                this->mantis_feedback_v2_.wheel_middle_enc,
                this->mantis_feedback_v2_.robot_heading
            };

            this->joint_state_fdb_V2.velocity = {
                this->mantis_feedback_v2_.pelvis_max_velocity,
                this->mantis_feedback_v2_.left_joint_vel_0,
                this->mantis_feedback_v2_.left_joint_vel_1,
                this->mantis_feedback_v2_.left_joint_vel_2,
                this->mantis_feedback_v2_.left_joint_vel_3,
                this->mantis_feedback_v2_.left_joint_vel_4,
                this->mantis_feedback_v2_.left_joint_vel_5,
                this->mantis_feedback_v2_.left_joint_vel_6,
                this->mantis_feedback_v2_.left_joint_vel_7,
                this->mantis_feedback_v2_.right_joint_vel_0,
                this->mantis_feedback_v2_.right_joint_vel_1,
                this->mantis_feedback_v2_.right_joint_vel_2,
                this->mantis_feedback_v2_.right_joint_vel_3,
                this->mantis_feedback_v2_.right_joint_vel_4,
                this->mantis_feedback_v2_.right_joint_vel_5,
                this->mantis_feedback_v2_.right_joint_vel_6,
                this->mantis_feedback_v2_.right_joint_vel_7,
                0.0f,  // head_pitch_vel
                0.0f,  // head_yaw_vel
                this->mantis_feedback_v2_.wheel_front_left_vel,
                this->mantis_feedback_v2_.wheel_front_right_vel,
                this->mantis_feedback_v2_.wheel_middle_vel,
                this->mantis_feedback_v2_.robot_heading_vel
            };

            this->joint_state_fdb_V2.effort = {
                0.0f,
                this->mantis_feedback_v2_.left_joint_torque_0,
                this->mantis_feedback_v2_.left_joint_torque_1,
                this->mantis_feedback_v2_.left_joint_torque_2,
                this->mantis_feedback_v2_.left_joint_torque_3,
                this->mantis_feedback_v2_.left_joint_torque_4,
                this->mantis_feedback_v2_.left_joint_torque_5,
                this->mantis_feedback_v2_.left_joint_torque_6,
                this->mantis_feedback_v2_.left_joint_torque_7,
                this->mantis_feedback_v2_.right_joint_torque_0,
                this->mantis_feedback_v2_.right_joint_torque_1,
                this->mantis_feedback_v2_.right_joint_torque_2,
                this->mantis_feedback_v2_.right_joint_torque_3,
                this->mantis_feedback_v2_.right_joint_torque_4,
                this->mantis_feedback_v2_.right_joint_torque_5,
                this->mantis_feedback_v2_.right_joint_torque_6,
                this->mantis_feedback_v2_.right_joint_torque_7,
                0.0f, 0.0f,
                0.0f, 0.0f, 0.0f, 0.0f
            };

            joint_states_fdb_pub_V2_->publish(joint_state_fdb_V2);

        } else if (this->is_v3_chassis_protocol()) {
            this->joint_state_fdb_V3.header.stamp = this->now();
            this->joint_state_fdb_V3.header.frame_id = "mantis_chassis";
            this->joint_state_fdb_V3.position = {
                this->mantis_feedback_v3_chassis_.pelvis_height,
                this->mantis_feedback_v3_chassis_.odom_x,
                this->mantis_feedback_v3_chassis_.odom_y,
                0.0F,
                this->mantis_feedback_v3_chassis_.robot_heading};
            this->joint_state_fdb_V3.velocity = {
                this->mantis_feedback_v3_chassis_.pelvis_velocity,
                this->mantis_feedback_v3_chassis_.chassis_vx,
                this->mantis_feedback_v3_chassis_.chassis_vy,
                this->mantis_feedback_v3_chassis_.chassis_omega,
                this->mantis_feedback_v3_chassis_.robot_heading_vel};
            this->joint_state_fdb_V3.effort.assign(5U, 0.0F);
            joint_states_fdb_pub_V3_->publish(joint_state_fdb_V3);

        } else if (this->protocol_version_ == MantisProtocolVersion::V3) {
            this->joint_state_fdb_V3.header.stamp = this->now();
            this->joint_state_fdb_V3.header.frame_id = "mantis";

            this->joint_state_fdb_V3.position = {
                this->mantis_feedback_v3_.pelvis_height,
                this->mantis_feedback_v3_.left_joint_pos_0,
                this->mantis_feedback_v3_.left_joint_pos_1,
                this->mantis_feedback_v3_.left_joint_pos_2,
                this->mantis_feedback_v3_.left_joint_pos_3,
                this->mantis_feedback_v3_.left_joint_pos_4,
                this->mantis_feedback_v3_.left_joint_pos_5,
                this->mantis_feedback_v3_.left_joint_pos_6,
                this->mantis_feedback_v3_.left_joint_pos_7,
                this->mantis_feedback_v3_.right_joint_pos_0,
                this->mantis_feedback_v3_.right_joint_pos_1,
                this->mantis_feedback_v3_.right_joint_pos_2,
                this->mantis_feedback_v3_.right_joint_pos_3,
                this->mantis_feedback_v3_.right_joint_pos_4,
                this->mantis_feedback_v3_.right_joint_pos_5,
                this->mantis_feedback_v3_.right_joint_pos_6,
                this->mantis_feedback_v3_.right_joint_pos_7,
                this->mantis_feedback_v3_.waist_pos,
                this->mantis_feedback_v3_.head_pitch_pos,
                this->mantis_feedback_v3_.head_yaw_pos,
                this->mantis_feedback_v3_.odom_x,
                this->mantis_feedback_v3_.odom_y,
                this->mantis_feedback_v3_.robot_heading
            };

            this->joint_state_fdb_V3.velocity = {
                this->mantis_feedback_v3_.pelvis_velocity,
                this->mantis_feedback_v3_.left_joint_vel_0,
                this->mantis_feedback_v3_.left_joint_vel_1,
                this->mantis_feedback_v3_.left_joint_vel_2,
                this->mantis_feedback_v3_.left_joint_vel_3,
                this->mantis_feedback_v3_.left_joint_vel_4,
                this->mantis_feedback_v3_.left_joint_vel_5,
                this->mantis_feedback_v3_.left_joint_vel_6,
                this->mantis_feedback_v3_.left_joint_vel_7,
                this->mantis_feedback_v3_.right_joint_vel_0,
                this->mantis_feedback_v3_.right_joint_vel_1,
                this->mantis_feedback_v3_.right_joint_vel_2,
                this->mantis_feedback_v3_.right_joint_vel_3,
                this->mantis_feedback_v3_.right_joint_vel_4,
                this->mantis_feedback_v3_.right_joint_vel_5,
                this->mantis_feedback_v3_.right_joint_vel_6,
                this->mantis_feedback_v3_.right_joint_vel_7,
                this->mantis_feedback_v3_.waist_vel,
                0.0f,
                0.0f,
                this->mantis_feedback_v3_.chassis_vx,
                this->mantis_feedback_v3_.chassis_vy,
                this->mantis_feedback_v3_.robot_heading_vel
            };

            this->joint_state_fdb_V3.effort = {
                0.0f,
                this->mantis_feedback_v3_.left_joint_torque_0,
                this->mantis_feedback_v3_.left_joint_torque_1,
                this->mantis_feedback_v3_.left_joint_torque_2,
                this->mantis_feedback_v3_.left_joint_torque_3,
                this->mantis_feedback_v3_.left_joint_torque_4,
                this->mantis_feedback_v3_.left_joint_torque_5,
                this->mantis_feedback_v3_.left_joint_torque_6,
                this->mantis_feedback_v3_.left_joint_torque_7,
                this->mantis_feedback_v3_.right_joint_torque_0,
                this->mantis_feedback_v3_.right_joint_torque_1,
                this->mantis_feedback_v3_.right_joint_torque_2,
                this->mantis_feedback_v3_.right_joint_torque_3,
                this->mantis_feedback_v3_.right_joint_torque_4,
                this->mantis_feedback_v3_.right_joint_torque_5,
                this->mantis_feedback_v3_.right_joint_torque_6,
                this->mantis_feedback_v3_.right_joint_torque_7,
                0.0f,
                0.0f,
                0.0f,
                0.0f,
                0.0f,
                0.0f
            };

            joint_states_fdb_pub_V3_->publish(joint_state_fdb_V3);

        } else {
            // ===== V1 协议 =====
            this->joint_state_fdb_.header.stamp = this->now();
            this->joint_state_fdb_.header.frame_id = "mantis";
            this->joint_state_fdb_.position = {
                mamtis_feedback_.pelvis_height,
                mamtis_feedback_.left_shoulder_pitch_cur,
                mamtis_feedback_.left_shoulder_yaw_cur,
                mamtis_feedback_.left_shoulder_roll_cur,
                mamtis_feedback_.left_elbow_pitch_cur,
                mamtis_feedback_.left_wrist_roll_cur,
                mamtis_feedback_.left_wrist_pitch_cur,
                mamtis_feedback_.left_wrist_yaw_cur,
                mamtis_feedback_.left_gripper_cur,
                mamtis_feedback_.right_shoulder_pitch_cur,
                mamtis_feedback_.right_shoulder_yaw_cur,
                mamtis_feedback_.right_shoulder_roll_cur,
                mamtis_feedback_.right_elbow_pitch_cur,
                mamtis_feedback_.right_wrist_roll_cur,
                mamtis_feedback_.right_wrist_pitch_cur,
                mamtis_feedback_.right_wrist_yaw_cur,
                mamtis_feedback_.right_gripper_cur,
                mamtis_feedback_.head_pitch_cur,
                mamtis_feedback_.head_yaw_cur
            };
            joint_states_fdb_pub_->publish(joint_state_fdb_);
        }
    }

    void MantisCommNode::publish_force_fdb()
    {
        if (this->protocol_version_ == MantisProtocolVersion::V2)
        {
            force_fdb.effort = {
                this->mantis_feedback_v2_.left_joint_torque_7,
                this->mantis_feedback_v2_.right_joint_torque_7};
        }
        else if (this->protocol_version_ == MantisProtocolVersion::V3)
        {
            force_fdb.effort = {
                this->mantis_feedback_v3_.left_joint_torque_7,
                this->mantis_feedback_v3_.right_joint_torque_7};
        }
        else if (this->is_v3_chassis_protocol())
        {
            force_fdb.effort = {0.0F, 0.0F};
        }
        else
        {
            force_fdb.effort = {
                this->mamtis_feedback_.left_force_feedback,
                this->mamtis_feedback_.right_force_feedback};
        }
        force_fdb_pub_->publish(force_fdb); // 修正：应该发布force_fdb而不是joint_state_fdb_
    }

    void MantisCommNode::publish_wave_hand_switch()
    {
        // TODO: 摆手开关暂时屏蔽，避免干扰主流程
        return;

        // auto current_time = this->now();

        // // 检查是否在禁止发布期间（发布1后的13秒内）
        // if (wave_hand_block_until_time_.nanoseconds() > 0 && current_time < wave_hand_block_until_time_)
        // {
        //     // 在禁止期间，不发布任何摆手控制话题
        //     return;
        // }

        // // 判断逻辑：大于0.5为1，否则为0
        // bool should_enable = mamtis_feedback_.wave_hand_switch > 0.5;

        // std_msgs::msg::Bool wave_hand_msg;
        // wave_hand_msg.data = should_enable;

        // wave_hand_switch_pub_->publish(wave_hand_msg);

        // // 增加日志输出，但进行频率控制
        // static int wave_hand_log_counter = 0;
        // wave_hand_log_counter++;
        // if (wave_hand_log_counter >= 30)
        // {
        //     // RCLCPP_INFO(this->get_logger(), "Wave hand switch: %s (raw value: %.2f)",
        //     //             wave_hand_msg.data ? "ON" : "OFF", mamtis_feedback_.wave_hand_switch);
        //     wave_hand_log_counter = 0;
        // }

        // // 如果发布了1（启用），则设置13秒的禁止发布期
        // if (should_enable)
        // {
        //     wave_hand_block_until_time_ = current_time + rclcpp::Duration::from_nanoseconds(8000000000LL); // 13秒
        //     RCLCPP_INFO(this->get_logger(), "Wave hand activated, blocking further publications for 13 seconds");
        // }
    }
}  // namespace bw_serial
