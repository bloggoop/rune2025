#include "recognition/recognition_node.hpp"

namespace rune
{
void RecognitionNode::DeclareParams()
{
  try
  {
    const auto enemy_color_str = this->declare_parameter("lightbar_color", "Blue");
    rune_color_                = enemy_color_str == "Blue" ? LightColor::RED : LightColor::BLUE;

    /* debug params */
    debug_ = this->declare_parameter<bool>("debug", debug_);
    debug_params_->raw_img_ =
      this->declare_parameter<bool>("debug_raw_img", debug_params_->raw_img_);
    debug_params_->bin_img_ =
      this->declare_parameter<bool>("debug_bin_img", debug_params_->bin_img_);
    debug_params_->con_img_ =
      this->declare_parameter<bool>("debug_con_img", debug_params_->con_img_);
    debug_params_->rec_img_ =
      this->declare_parameter<bool>("debug_rec_img", debug_params_->rec_img_);
    debug_params_->record_rec_img_ =
      this->declare_parameter<bool>("record_rec_img", debug_params_->record_rec_img_);
    debug_params_->show_pnp =
      this->declare_parameter<bool>("debug_show_pnp", debug_params_->show_pnp);

    /* rune params */
    rune_params_->BinaryThres_Blue =
      this->declare_parameter<double>("BinaryThres_Blue", rune_params_->BinaryThres_Blue);
    rune_params_->BinartThres_Red =
      this->declare_parameter<double>("BinaryThres_Red", rune_params_->BinartThres_Red);
    rune_params_->BinaryThres =
      this->declare_parameter<double>("BinaryThres", rune_params_->BinaryThres);
    rune_params_->MinWaterfallLightCount = 
      this->declare_parameter<int>("MinWaterfallLightCount", rune_params_->MinWaterfallLightCount);
    rune_params_->RuneRadius =
      this->declare_parameter<double>("RuneRadius", rune_params_->RuneRadius);
    rune_params_->RHeight  = this->declare_parameter<double>("RHeight", rune_params_->RHeight);
    rune_params_->RMinArea = this->declare_parameter<double>("RMinArea", rune_params_->RMinArea);
    rune_params_->RMaxArea = this->declare_parameter<double>("RMaxArea", rune_params_->RMaxArea);
    rune_params_->RMinROF  = this->declare_parameter<double>("RMinROF", rune_params_->RMinROF);
    rune_params_->RMaxROF  = this->declare_parameter<double>("RMaxROF", rune_params_->RMaxROF);
    rune_params_->RMinAspectRatio =
      this->declare_parameter<double>("RMinAspectRatio", rune_params_->RMinAspectRatio);
    rune_params_->RMaxAspectRatio =
      this->declare_parameter<double>("RMaxAspectRatio", rune_params_->RMaxAspectRatio);
    rune_params_->TMinArea = this->declare_parameter<double>("TMinArea", rune_params_->TMinArea);
    rune_params_->TMaxArea = this->declare_parameter<double>("TMaxArea", rune_params_->TMaxArea);
    rune_params_->TMinAspectRatio =
      this->declare_parameter<double>("TMinAspectRatio", rune_params_->TMinAspectRatio);
    rune_params_->TMaxAspectRatio =
      this->declare_parameter<double>("TMaxAspectRatio", rune_params_->TMaxAspectRatio);
    rune_params_->TMinROF   = this->declare_parameter<double>("TMinROF", rune_params_->TMinROF);
    rune_params_->TMaxROF   = this->declare_parameter<double>("TMaxROF", rune_params_->TMaxROF);
    rune_params_->TWidth    = this->declare_parameter<double>("TWidth", rune_params_->TWidth);
    rune_params_->TLength   = this->declare_parameter<double>("TLength", rune_params_->TLength);
    rune_params_->MoonWidth = this->declare_parameter<double>("MoonWidth", rune_params_->MoonWidth);
    rune_params_->MoonHeight =
      this->declare_parameter<double>("MoonHeight", rune_params_->MoonHeight);
    rune_params_->Moon2RDist =
      this->declare_parameter<double>("Moon2RDist", rune_params_->Moon2RDist);
    rune_params_->MoonMinArea =
      this->declare_parameter<double>("MoonMinArea", rune_params_->MoonMinArea);
    rune_params_->MoonMaxArea =
      this->declare_parameter<double>("MoonMaxArea", rune_params_->MoonMaxArea);
    rune_params_->MoonMinAspectRatio =
      this->declare_parameter<double>("MoonMinAspectRatio", rune_params_->MoonMinAspectRatio);
    rune_params_->MoonMaxAspectRatio =
      this->declare_parameter<double>("MoonMaxAspectRatio", rune_params_->MoonMaxAspectRatio);
    rune_params_->MoonMinROF =
      this->declare_parameter<double>("MoonMinROF", rune_params_->MoonMinROF);
    rune_params_->MoonMaxROF =
      this->declare_parameter<double>("MoonMaxROF", rune_params_->MoonMaxROF);
    rune_params_->FanbladeCenter2Ttop =
      this->declare_parameter<double>("FanbladeCenter2Ttop", rune_params_->FanbladeCenter2Ttop);
    rune_params_->FanbladeCenter2Moontop = this->declare_parameter<double>(
      "FanbladeCenter2Moontop", rune_params_->FanbladeCenter2Moontop);
    rune_params_->FanBladeMinAspectRatio = this->declare_parameter<double>(
      "FanBladeMinAspectRatio", rune_params_->FanBladeMinAspectRatio);
    rune_params_->FanBladeMaxAspectRatio = this->declare_parameter<double>(
      "FanBladeMaxAspectRatio", rune_params_->FanBladeMaxAspectRatio);
    rune_params_->FanBlade2RRatio =
      this->declare_parameter<double>("FanBlade2RRatio", rune_params_->FanBlade2RRatio);
    rune_params_->FanBladeCenter_Moon_T_1 = this->declare_parameter<double>(
      "FanBladeCenter_Moon_T_1", rune_params_->FanBladeCenter_Moon_T_1);
    rune_params_->FanBladeCenter_Moon_T_2 = this->declare_parameter<double>(
      "FanBladeCenter_Moon_T_2", rune_params_->FanBladeCenter_Moon_T_2);

    /* ros topic name */
    ros_topic_name_->SubImgTopicName =
      this->declare_parameter("SubImgTopicName", ros_topic_name_->SubImgTopicName);
    ros_topic_name_->SubCameraInfoName =
      this->declare_parameter("SubCameraInfoName", ros_topic_name_->SubCameraInfoName);
    ros_topic_name_->PubFanBladeTopicName =
      this->declare_parameter("PubFanBladeTopicName", ros_topic_name_->PubFanBladeTopicName);
    ros_topic_name_->PubImgTopicName_debug_raw = this->declare_parameter(
      "PubImgTopicName_debug_raw", ros_topic_name_->PubImgTopicName_debug_raw);
    ros_topic_name_->PubImgTopicName_debug_bin = this->declare_parameter(
      "PubImgTopicName_debug_bin", ros_topic_name_->PubImgTopicName_debug_bin);
    ros_topic_name_->PubImgTopicName_debug_con = this->declare_parameter(
      "PubImgTopicName_debug_con", ros_topic_name_->PubImgTopicName_debug_con);
    ros_topic_name_->PubImgTopicName_debug_rec = this->declare_parameter(
      "PubImgTopicName_debug_rec", ros_topic_name_->PubImgTopicName_debug_rec);
  } catch (const std::exception & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Rune-DeclareParams Error: %s", e.what());
  }
}

void RecognitionNode::UpdateParams()
{
  try
  {
    const auto enemy_color_str = this->get_parameter("lightbar_color").as_string();
    // RCLCPP_INFO(this->get_logger(), "enemy_color_str: %s", enemy_color_str.c_str());
    rune_color_ = enemy_color_str == "Blue" ? LightColor::RED : LightColor::BLUE;

    /* debug params */
    debug_                         = this->get_parameter("debug").as_bool();
    debug_params_->raw_img_        = this->get_parameter("debug_raw_img").as_bool();
    debug_params_->bin_img_        = this->get_parameter("debug_bin_img").as_bool();
    debug_params_->con_img_        = this->get_parameter("debug_con_img").as_bool();
    debug_params_->rec_img_        = this->get_parameter("debug_rec_img").as_bool();
    debug_params_->record_rec_img_ = this->get_parameter("record_rec_img").as_bool();
    debug_params_->show_pnp        = this->get_parameter("debug_show_pnp").as_bool();

    /* rune params */
    rune_params_->BinaryThres_Blue    = this->get_parameter("BinaryThres_Blue").as_double();
    rune_params_->BinartThres_Red     = this->get_parameter("BinaryThres_Red").as_double();
    rune_params_->BinaryThres         = this->get_parameter("BinaryThres").as_double();
    rune_params_->MinWaterfallLightCount = this->get_parameter("MinWaterfallLightCount").as_int();
    rune_params_->RuneRadius          = this->get_parameter("RuneRadius").as_double();
    rune_params_->RHeight             = this->get_parameter("RHeight").as_double();
    rune_params_->RMinArea            = this->get_parameter("RMinArea").as_double();
    rune_params_->RMaxArea            = this->get_parameter("RMaxArea").as_double();
    rune_params_->RMinROF             = this->get_parameter("RMinROF").as_double();
    rune_params_->RMaxROF             = this->get_parameter("RMaxROF").as_double();
    rune_params_->RMinAspectRatio     = this->get_parameter("RMinAspectRatio").as_double();
    rune_params_->RMaxAspectRatio     = this->get_parameter("RMaxAspectRatio").as_double();
    rune_params_->TMinArea            = this->get_parameter("TMinArea").as_double();
    rune_params_->TMaxArea            = this->get_parameter("TMaxArea").as_double();
    rune_params_->TMinAspectRatio     = this->get_parameter("TMinAspectRatio").as_double();
    rune_params_->TMaxAspectRatio     = this->get_parameter("TMaxAspectRatio").as_double();
    rune_params_->TMinROF             = this->get_parameter("TMinROF").as_double();
    rune_params_->TMaxROF             = this->get_parameter("TMaxROF").as_double();
    rune_params_->TWidth              = this->get_parameter("TWidth").as_double();
    rune_params_->TLength             = this->get_parameter("TLength").as_double();
    rune_params_->MoonWidth           = this->get_parameter("MoonWidth").as_double();
    rune_params_->MoonHeight          = this->get_parameter("MoonHeight").as_double();
    rune_params_->Moon2RDist          = this->get_parameter("Moon2RDist").as_double();
    rune_params_->MoonMinArea         = this->get_parameter("MoonMinArea").as_double();
    rune_params_->MoonMaxArea         = this->get_parameter("MoonMaxArea").as_double();
    rune_params_->MoonMinAspectRatio  = this->get_parameter("MoonMinAspectRatio").as_double();
    rune_params_->MoonMaxAspectRatio  = this->get_parameter("MoonMaxAspectRatio").as_double();
    rune_params_->MoonMinROF          = this->get_parameter("MoonMinROF").as_double();
    rune_params_->MoonMaxROF          = this->get_parameter("MoonMaxROF").as_double();
    rune_params_->FanbladeCenter2Ttop = this->get_parameter("FanbladeCenter2Ttop").as_double();
    rune_params_->FanbladeCenter2Moontop =
      this->get_parameter("FanbladeCenter2Moontop").as_double();
    rune_params_->FanBladeMinAspectRatio =
      this->get_parameter("FanBladeMinAspectRatio").as_double();
    rune_params_->FanBladeMaxAspectRatio =
      this->get_parameter("FanBladeMaxAspectRatio").as_double();
    rune_params_->FanBlade2RRatio = this->get_parameter("FanBlade2RRatio").as_double();
    rune_params_->FanBladeCenter_Moon_T_1 =
      this->get_parameter("FanBladeCenter_Moon_T_1").as_double();
    rune_params_->FanBladeCenter_Moon_T_2 =
      this->get_parameter("FanBladeCenter_Moon_T_2").as_double();

    /* ros topic name */
    ros_topic_name_->SubImgTopicName      = this->get_parameter("SubImgTopicName").as_string();
    ros_topic_name_->SubCameraInfoName    = this->get_parameter("SubCameraInfoName").as_string();
    ros_topic_name_->PubFanBladeTopicName = this->get_parameter("PubFanBladeTopicName").as_string();
    ros_topic_name_->PubImgTopicName_debug_raw =
      this->get_parameter("PubImgTopicName_debug_raw").as_string();
    ros_topic_name_->PubImgTopicName_debug_bin =
      this->get_parameter("PubImgTopicName_debug_bin").as_string();
    ros_topic_name_->PubImgTopicName_debug_con =
      this->get_parameter("PubImgTopicName_debug_con").as_string();
    ros_topic_name_->PubImgTopicName_debug_rec =
      this->get_parameter("PubImgTopicName_debug_rec").as_string();
  } catch (const std::exception & e)
  {
    RCLCPP_ERROR(this->get_logger(), "Rune-UpdateParams Error: %s", e.what());
  }
}
}  // namespace rune
