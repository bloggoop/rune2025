#include "information_package/information_node.hpp"


namespace rm
{
InformationNode::InformationNode(const rclcpp::NodeOptions & options)
: Node("information_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Information Node start...");
  RCLCPP_INFO(this->get_logger(), "Update Params...");
  declareParams();
  checkParams();
  RCLCPP_INFO(this->get_logger(), "Update Params successfull");

  rclcpp::PublisherOptions send_options;
  pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu_stm32", 10, send_options);

  rclcpp::SubscriptionOptions receive_options;
  receive_options.callback_group = receive_serial_group_;
  receive_serial_data_ = this->create_subscription<drivers_interfaces::msg::SerialData>(
    "/driver/serial/receive", rclcpp::SensorDataQoS(),
    std::bind(&InformationNode::receiveCallback, this, std::placeholders::_1), receive_options);

  // TF2
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf2_static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  // Gimbal Frame To Camera Frame
  {
    geometry_msgs::msg::TransformStamped gimbal2camera;
    gimbal2camera.header.stamp    = rclcpp::Time(0);
    gimbal2camera.header.frame_id = "gimbal_frame";
    gimbal2camera.child_frame_id  = "camera_frame";

    auto& tf = gimbal2camera.transform;
    tf.translation.x = this->get_parameter("gimbal2camera/translation/x").as_double();
    tf.translation.y = this->get_parameter("gimbal2camera/translation/y").as_double();
    tf.translation.z = this->get_parameter("gimbal2camera/translation/z").as_double();
    tf.rotation.x    = this->get_parameter("gimbal2camera/rotation/x").as_double();
    tf.rotation.y    = this->get_parameter("gimbal2camera/rotation/y").as_double();
    tf.rotation.z    = this->get_parameter("gimbal2camera/rotation/z").as_double();
    tf.rotation.w    = this->get_parameter("gimbal2camera/rotation/w").as_double();

    tf2_static_broadcaster_->sendTransform(gimbal2camera);
  }

  // Gimbal Frame To Video Transmitter Frame
  {
    geometry_msgs::msg::TransformStamped gimbal2VT;
    gimbal2VT.header.stamp    = rclcpp::Time(0);
    gimbal2VT.header.frame_id = "gimbal_frame";
    gimbal2VT.child_frame_id  = "VT_frame";

    auto& tf = gimbal2VT.transform;
    tf.translation.x = this->get_parameter("gimbal2VT/translation/x").as_double();
    tf.translation.y = this->get_parameter("gimbal2VT/translation/y").as_double();
    tf.translation.z = this->get_parameter("gimbal2VT/translation/z").as_double();
    tf.rotation.x    = this->get_parameter("gimbal2VT/rotation/x").as_double();
    tf.rotation.y    = this->get_parameter("gimbal2VT/rotation/y").as_double();
    tf.rotation.z    = this->get_parameter("gimbal2VT/rotation/z").as_double();
    tf.rotation.w    = this->get_parameter("gimbal2VT/rotation/w").as_double();
    tf2_static_broadcaster_->sendTransform(gimbal2VT);
  }

  reco_param_client_ =
    std::make_shared<rclcpp::AsyncParametersClient>(this, "recognition_package");
  fc_param_client_ =
    std::make_shared<rclcpp::AsyncParametersClient>(this, "fire_control_package");
  rune_reco_param_client_ =
    std::make_shared<rclcpp::AsyncParametersClient>(this, "/rune/recognition_node");
  rune_fc_param_client_ =
    std::make_shared<rclcpp::AsyncParametersClient>(this, "/rune/prediction_node");
  camera_param_client_ =
    std::make_shared<rclcpp::AsyncParametersClient>(this, "hk_camera");
  debug_dt_ =
    this->create_publisher<std_msgs::msg::Float64>("/debug/serial_dt", rclcpp::SensorDataQoS());
}

void InformationNode::receiveCallback(
  const drivers_interfaces::msg::SerialData::ConstSharedPtr & serial_data)
{
  if (serial_data->data.empty()) return;

  if (serial_data->cmd == 1)
  {
    UploadCMD_1 receive_packet;
    if (serial_data->data.size() != sizeof(receive_packet))
    {
      RCLCPP_ERROR(
        this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(1)",
        serial_data->data.size(), sizeof(receive_packet));
      return;
    }
    std::copy(
      serial_data->data.begin(), serial_data->data.end(),
              reinterpret_cast<uint8_t *>(&receive_packet));

    // TF2 Publish
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = (rclcpp::Time)serial_data->header.stamp
    - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1.0e-3);
    t.header.frame_id = "odom_frame";
    t.child_frame_id = "gimbal_frame";
    tf2::Quaternion q(
      receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
    //      pub_imu_->publish(imu_msg);
    q.normalize();
    t.transform.rotation = tf2::toMsg(q);
    tf2_broadcaster_->sendTransform(t);

    // Chnage Fire Control Params
    const std::string autoaim_mode = autoaim_mode_map_.at(receive_packet.autoaim_status);
    const bool enemy_sentry_invincible = receive_packet.IsEnemySentryInvincible == 1U ? true : false;
    const bool allow_attack_outpost = receive_packet.AllowToAttackOutpost == 1U ? true : false;
    // RCLCPP_INFO(this->get_logger(), "IsEnemySentryInvincible: %d", enemy_sentry_invincible);
    if (autoaim_mode != autoaim_status_last)
    {
      const auto lightbar_color = receive_packet.my_team == RED_TEAM ? "Blue" : "Red";
      setRecoColorAsync(rclcpp::Parameter("lightbar_color", lightbar_color));
      setRuneRecoColorAsync(rclcpp::Parameter("lightbar_color", lightbar_color));
      setFCParamAsync(rclcpp::Parameter("autoaim_mode", autoaim_mode));
      setRuneFCParamAsync(rclcpp::Parameter("autoaim_mode", autoaim_mode));
      const int reco_status = (autoaim_mode == "autoaim" || autoaim_mode == "normal") ? 1 : 0;
      if (reco_status != reco_status_last)
      {
        setRecoStatusAsync(rclcpp::Parameter("NodeStatus", reco_status));
        setRuneRecoStatusAsync(rclcpp::Parameter("NodeStatus", reco_status == 1 ? 0 : 1));
        autoaim_expo_ = this->get_parameter("autoaim_expo").as_double();
        autoaim_gain_ = this->get_parameter("autoaim_gain").as_double();
        rune_hometest_expo_ = this->get_parameter("rune_hometest_expo").as_double();
        rune_hometest_gain_ = this->get_parameter("rune_hometest_gain").as_double();
        rune_competition_expo_ = this->get_parameter("rune_competition_expo").as_double();
        rune_competition_gain_ = this->get_parameter("rune_competition_gain").as_double();
#if RuneCompetitionMode
          setCameraExpoParamAsync(
            rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo_ : rune_competition_expo_));
          setCameraGainParamAsync(rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain_ : rune_competition_gain_));
#else
          setCameraExpoParamAsync(
            rclcpp::Parameter("exposure_time", reco_status == 1 ? autoaim_expo_ : rune_hometest_expo_));
          setCameraGainParamAsync(rclcpp::Parameter("gain", reco_status == 1 ? autoaim_gain_ : rune_hometest_gain_));
#endif
        reco_status_last = reco_status;
      }
      autoaim_status_last = autoaim_mode;
    }

    if (enemy_sentry_invincible != sentry_invincible_last)
    {
      setFCSentryParamAsync(rclcpp::Parameter("enemy_sentry_invincible", enemy_sentry_invincible));
      sentry_invincible_last = enemy_sentry_invincible;
    }

    if (allow_attack_outpost_last != allow_attack_outpost)
    {
      setFCOutpostParamAsync(rclcpp::Parameter("allow_attack_outpost", allow_attack_outpost));
      allow_attack_outpost_last = allow_attack_outpost;
    }

    // RCLCPP_INFO(this->get_logger(), "Autoaim mode: %d", receive_packet.autoaim_status);

    std_msgs::msg::Float64 dt;
    dt.data = receive_packet.INSTimeCost;
    debug_dt_->publish(dt);
  }
  else if (serial_data->cmd == 2)
  {
    UploadCMD_2 receive_packet;
    if (serial_data->data.size() != sizeof(receive_packet))
    {
      RCLCPP_ERROR(
        this->get_logger(), "data size(%ld) != packet size(%ld), protocol may not match CMD(1)",
        serial_data->data.size(), sizeof(receive_packet));
      return;
    }
    std::copy(
      serial_data->data.begin(), serial_data->data.end(),
              reinterpret_cast<uint8_t *>(&receive_packet));

    {
      // TF2 Publish
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = (rclcpp::Time)serial_data->header.stamp
      - rclcpp::Duration::from_seconds(receive_packet.INSTimeCost * 1.0e-3);
      t.header.frame_id = "odom_frame";
      t.child_frame_id = "gimbal_frame";
      tf2::Quaternion q(
        receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, receive_packet.q_w);
      q.normalize();
      t.transform.rotation = tf2::toMsg(q);
      tf2_broadcaster_->sendTransform(t);

      std_msgs::msg::Float64 dt;
      dt.data = receive_packet.INSTimeCost;
      debug_dt_->publish(dt);
    }

    {
      sensor_msgs::msg::Imu imu_msg;

      std_msgs::msg::Float64 _dt;
      _dt.data = receive_packet.INSTimeCost;
      debug_dt_->publish(_dt);

      imu_msg.header.frame_id = "IMU";
      imu_msg.header.stamp = (rclcpp::Time)serial_data->header.stamp -
        rclcpp::Duration::from_nanoseconds(receive_packet.INSTimeCost * 1000000.0);
      tf2::Quaternion q(
        receive_packet.q_x, receive_packet.q_y, receive_packet.q_z, -receive_packet.q_w);
      q.normalize();

      imu_msg.orientation = tf2::toMsg(q);
      imu_msg.linear_acceleration.x = receive_packet.accel[0];
      imu_msg.linear_acceleration.y = receive_packet.accel[1];
      imu_msg.linear_acceleration.z = receive_packet.accel[2];
      imu_msg.angular_velocity.x = receive_packet.gyro[0];
      imu_msg.angular_velocity.y = receive_packet.gyro[1];
      imu_msg.angular_velocity.z = receive_packet.gyro[2];

      pub_imu_->publish(imu_msg);
    }
  }
}

void InformationNode::setRecoColorAsync(const rclcpp::Parameter & param)
{
  if (!reco_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (
    !set_reco_color_future_.valid() ||
      set_reco_color_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting detect_color to %s...", param.as_string().c_str());
    set_reco_color_future_ = reco_param_client_->set_parameters(
      {param}, 
      [this, param](const ResultFuturePtr & results)
      {
        for (const auto& result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(
          get_logger(), "Successfully set detect_color to %s!", param.as_string().c_str());
        initial_set_param_ = true;
      });
  }
}

void InformationNode::setRuneRecoColorAsync(const rclcpp::Parameter & param)
{
  if (!rune_reco_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (!set_rune_reco_color_future_.valid() ||
      set_rune_reco_color_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting rune-detect_color to %s...", param.as_string().c_str());
    set_rune_reco_color_future_ = rune_reco_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter(rune): %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(
          get_logger(), "Successfully set rune-detect_color to %s!", param.as_string().c_str());
        initial_set_param_ = true;
      });
  }
}

void InformationNode::setRecoStatusAsync(const rclcpp::Parameter& param)
{
  if (!reco_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (
    !set_reco_status_future_.valid() ||
      set_reco_status_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting recognition status to %ld...", param.as_int());
    set_reco_status_future_ = reco_param_client_->set_parameters(
      {param}, 
      [this, param](const ResultFuturePtr & results)
      {
        for (const auto& result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set recognition status to %ld!", param.as_int());
        initial_set_param_ = true;
      });
  }
}

void InformationNode::setRuneRecoStatusAsync(const rclcpp::Parameter & param)
{
  if (!rune_reco_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (!set_rune_reco_status_future_.valid() ||
      set_rune_reco_status_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting rune-recognition status to %ld...", param.as_int());
    set_rune_reco_status_future_ = rune_reco_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(
          get_logger(), "Successfully set rune-recognition status to %ld!", param.as_int());
        initial_set_param_ = true;
      });
  }
}

void InformationNode::setFCParamAsync(const rclcpp::Parameter & param)
{
  if (!fc_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }
  if (
    !set_fc_param_future_.valid() ||
      set_fc_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting autoaim_mode to %s...", param.as_string().c_str());
    set_fc_param_future_ =
      fc_param_client_->set_parameters({param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(
          get_logger(), "Successfully set autoaim_mode to %s!", param.as_string().c_str());
      });
  }
}

void InformationNode::setRuneFCParamAsync(const rclcpp::Parameter & param)
{
  if (!rune_fc_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }
  if (!set_rune_fc_param_future_.valid() ||
      set_rune_fc_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting rune-autoaim_mode to %s...", param.as_string().c_str());
    set_rune_fc_param_future_ = rune_fc_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(
          get_logger(), "Successfully set rune-autoaim_mode to %s!", param.as_string().c_str());
      });
  }
}

void InformationNode::setCameraExpoParamAsync(const rclcpp::Parameter & param)
{
  if (!camera_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }
  if (!set_camera_expo_param_future_.valid() ||
      set_camera_expo_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting camera-expo to %lf...", param.as_double());
    set_camera_expo_param_future_ =
      camera_param_client_->set_parameters({param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set camera-expo to %lf!", param.as_double());
      });
  }
}

void InformationNode::setCameraGainParamAsync(const rclcpp::Parameter & param)
{
  if (!camera_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }
  if (!set_camera_gain_param_future_.valid() ||
      set_camera_gain_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting camera-gain to %lf...", param.as_double());
    set_camera_gain_param_future_ =
      camera_param_client_->set_parameters({param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set camera-gain to %lf!", param.as_double());
      });
  }
}

void InformationNode::setFCOutpostParamAsync(const rclcpp::Parameter & param)
{
  if (!fc_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }
  if (
    !set_fc_param_future_outpost_.valid() ||
      set_fc_param_future_outpost_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting attack outpost status to %d...", param.as_bool());
    set_fc_param_future_outpost_ = fc_param_client_->set_parameters(
      {param},
      [this, param](const ResultFuturePtr & results)
      {
        for (const auto& result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set attack outpost status to %d!", param.as_bool());
      });
  }
}

void InformationNode::setFCSentryParamAsync(const rclcpp::Parameter & param)
{
  if (!fc_param_client_->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }
  if (
    !set_fc_param_future_sentry_.valid() ||
      set_fc_param_future_sentry_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
  {
    RCLCPP_INFO(get_logger(), "Setting attack sentry status to %d...", param.as_bool());
    set_fc_param_future_sentry_ = fc_param_client_->set_parameters(
      {param},
      [this, param](const ResultFuturePtr & results)
      {
        for (const auto& result : results.get())
        {
          if (!result.successful)
          {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set attack sentry status to %d!", param.as_bool());
      });
  }
}

}

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm::InformationNode)
