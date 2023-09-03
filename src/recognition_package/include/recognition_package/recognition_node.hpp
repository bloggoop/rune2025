/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-26 21:08:05
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-04 01:17:33
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/include/recognition_package/recognition_node.hpp
 * @Description:
 *
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
 */

#ifndef DECOGNITION_NODE_HPP_
#define DECOGNITION_NODE_HPP_

// ROS
#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "autoaim_sys_interfaces/msg/armor.hpp"
#include "autoaim_sys_interfaces/msg/armors.hpp"

// OpenCV
#include <opencv2/opencv.hpp>

//
#include <ranges>
#include <charconv>

#include "NumClassifier.hpp"
#include "SolvePose.hpp"
#include "recognition_package/utools.hpp"

namespace rm
{
    constexpr double LIGHT_BAR_LENGTH = 55.0;   /**< 灯条长度 */
    constexpr double SMALL_ARMOR_WIDTH = 135.0; /**< 小装甲板宽度 */
    constexpr double BIG_ARMOR_WIDTH = 229.0;   /**< 大装甲板宽度 */
    // gcc-format off
    const std::array<cv::Point3f, 4> OBJECT_SMALL_ARMOR =
        {
            cv::Point3f(-SMALL_ARMOR_WIDTH / 2.0, -LIGHT_BAR_LENGTH / 2.0, 0.0),
            cv::Point3f( SMALL_ARMOR_WIDTH / 2.0, -LIGHT_BAR_LENGTH / 2.0, 0.0),
            cv::Point3f( SMALL_ARMOR_WIDTH / 2.0,  LIGHT_BAR_LENGTH / 2.0, 0.0),
            cv::Point3f(-SMALL_ARMOR_WIDTH / 2.0,  LIGHT_BAR_LENGTH / 2.0, 0.0)}; /**< 小装甲板3D点 */
    const std::array<cv::Point3f, 4> OBJECT_BIG_ARMOR =
        {
            cv::Point3f(-BIG_ARMOR_WIDTH / 2.0, -LIGHT_BAR_LENGTH / 2.0, 0.0),
            cv::Point3f( BIG_ARMOR_WIDTH / 2.0, -LIGHT_BAR_LENGTH / 2.0, 0.0),
            cv::Point3f( BIG_ARMOR_WIDTH / 2.0,  LIGHT_BAR_LENGTH / 2.0, 0.0),
            cv::Point3f(-BIG_ARMOR_WIDTH / 2.0,  LIGHT_BAR_LENGTH / 2.0, 0.0)}; /**< 大装甲板3D点 */
    // gcc-format on
    /**
     * @brief 状态
     */
    enum class Status
    {
        OK = 1,   /**< 正常*/
        ERROR = 0 /**< 错误*/
    };
    /**
     * @brief 物体颜色
     */
    enum class LightColor
    {
        UNKNOW = 0, /**< 未知颜色*/
        RED = 1,    /**< 红色*/
        BLUE = 2    /**< 蓝色*/
    };
    /**
     * @brief 装甲板尺寸
     */
    enum class ArmorSize
    {
        SMALL = 0, /**< 小装甲板*/
        BIG = 1    /**< 大装甲板*/
    };
    enum class ArmorLabel
    {
        NEGATIVE = 0, /**< 负样本*/
        ONE = 1,      /**< 一号装甲板*/
        TWO = 2,      /**< 二号装甲板*/
        THREE = 3,    /**< 三号装甲板*/
        FOUR = 4,     /**< 四号装甲板*/
        FIVE = 5,     /**< 五号装甲板*/
        OUTPOST = 6,  /**< 前哨站装甲板*/
        SENTRY = 7,   /**< 哨兵装甲板*/
        BASE = 8      /**< 基地装甲板*/
    };

    // /**
    //  * @brief 机器人类型
    //  */
    // enum RobotType
    // {
    //     UNKNOWN = 0,          /**< 未知单位类型 */
    //     HERO = 1,             /**< 英雄单位 */
    //     ENGINEER = 2,         /**< 工程单位 */
    //     ODW_STANDARD = 3,     /**< 全向轮步兵单位 */
    //     BALANCE_STANDARD = 4, /**< 平衡步兵单位 */
    //     SENTRY = 7,           /**< 哨兵单位 */
    //     OUTPOST = 6,          /**< 前哨站单位 */
    //     BASE = 8              /**< 基地单位 */
    // };
    /**
     * @brief 灯条
     */
    using LightBar = cv::RotatedRect;

    /**
     * @brief 灯条对
     */
    struct LightBarCouple
    {
        LightBar left_lightbar;  /**< 左灯条*/
        LightBar right_lightbar; /**< 右灯条*/
        /**
         * @brief 构造灯条对
         * @param left 左灯条
         * @param right 右灯条
         */
        LightBarCouple(const cv::RotatedRect &left, const cv::RotatedRect &right) : left_lightbar(left),
                                                                                    right_lightbar(right) {}
    };
    /**
     * @brief 装甲板
     */
    struct Armor
    {
        std::array<cv::Point2d, 4> angle_points;       /**< 装甲板四个角点*/
        cv::Point2d center_2d;                         /**< 装甲板2D中心点*/
        cv::Mat t_vec;                             /**< 装甲板3D中心点*/
        cv::Mat r_vec;                           /**< 装甲板3D旋转向量*/
        ArmorLabel armor_label = ArmorLabel::NEGATIVE; /**< 装甲板类型*/
        double label_confidencel = 0.0;                /**< 装甲板类型置信度*/
        ArmorSize armor_size = ArmorSize::SMALL;       /**< 装甲板尺寸*/
        rclcpp::Time time_stamp;                       /**< 时间戳 */
    };

    // struct Pose
    // {
    //     cv::Point3d translation; /**< 位置 */
    //     cv::Point3d rotation;    /**< 旋转 */
    // };
    // /**
    //  * @brief 机器人
    //  */
    // struct Robot
    // {
    //     std::vector<Armor> record_armors;          /**< 上一次装甲板 */
    //     std::vector<Armor> latest_armors;          /**< 装甲板 */
    //     RobotType robot_type = RobotType::UNKNOWN; /**< 机器人类型 */
    // };

    /**
     * @brief 识别
     *
     * 识别装甲板
     */
    class RecognitionNode : public rclcpp::Node
    {
        const std::string SUB_IMAGE_TOPIC = "/camera/image_raw";
        const std::string SUB_CAMERA_INFO_TOPIC = "/camera/camera_info";
        const std::string PUB_ARMORS_TOPIC = "/autoaim/armors";
        /**
         * @brief 单个灯条检测参数
         */
        struct LightbarDetect
        {
            double CONTOUR_H_W_RATIO_MIN = 2.5;  /**< 灯条长宽比最大值 */
            double CONTOUR_H_W_RATIO_MAX = 13.0; /**< 灯条长宽比最小值 */
            double CONTOUR_H_W_RATIO_MIN_LONG;   /**< 灯条长宽比最小值（长） */

            double CONTOUR_AREA_MIN = 15.0;       /**< 灯条面积最小值 */
            double CONTOUR_AREA_MAX = 15000.0;    /**< 灯条面积最大值 */
            double CONTOUR_FIT_DEGREE_MIN = 0.37; /**< 灯条拟合度最小值 */
            double LENGTH = 20;                   /**< 灯条长度最小值 */
        };

        /**
         * @brief 装甲板匹配参数
         */
        struct ArmorMatch
        {
            double ANGLE_DIFF_MAX = 8;                /**< 灯条角度差最大值 */
            double LENGTH_RATIO = 0.75;               /**< 灯条长度比例 */
            double MEAN_LENGTH_DIST_RATIO_MIN = 1.8;  /**< 灯条长度比例最小值 */
            double MEAN_LENGTH_DIST_RATIO_MAX = 5.7;  /**< 灯条长度比例最大值 */
            double MEAN_LENGTH_DIST_RATIO_MAX_LONG;   /**< 灯条长度比例最大值（长） */
            double ANGLE_DIFF_MAX_LONG;               /**< 灯条角度差最大值（长） */
            double LENGTH = 20;                       /**< 灯条长度最小值 */
            double BLUE_LENGTH_SCALE = 1.225 + 1 * 0; /**< 蓝色灯条长度比例 */
            double RED_LENGTH_SCALE = 1.15 + 1 * 0;   /**< 红色灯条长度比例 */
            double DNN_THRESHOLD = 0.6;               /**< DNN阈值 */
        };

        /**
         * @brief 自瞄参数
         */
        struct AutoAimParams
        {
            LightbarDetect lightbar_detect; /**< 灯条检测参数 */
            ArmorMatch armor_match;         /**< 装甲板匹配参数 */
        };

    public:
        RecognitionNode();
        ~RecognitionNode();

    private:
        cv::Mat src_img;                          /**< 原图 */
        std::array<cv::Mat, 3> channel_imgs;      /**< 通道图 */
        cv::Mat gray_img;                         /**< 灰度图 */
        cv::Mat binary_img;                       /**< 二值图 */
        Armor armor;                              /**< 装甲板 */
        int threshold_min_value = 100;            /**< 二值化阈值 */
        AutoAimParams autoaim_params;             /**< 自瞄参数 */
        LightColor enemy_color = LightColor::RED; /**< 敌方颜色 */

        // builtin_interfaces::msg::Time image_timestamp; /**< 时间戳 */
        struct CameraInfo
        {
            cv::Mat camera_matrix = cv::Mat::ones(3, 3, CV_64FC1);
            std::vector<double> dist_coeffs = {};
            int image_width = 1440;
            int image_height = 1280;
        } camera_info;

        NumClassifier num_classifier; /**< 数字分类器 */
        SolvePose solve;              /**< 姿态解算器 */

        /**
         * @brief 识别
         * @param src_img 原图
         * @param armors 装甲板
         * @return Status 状态
         */
        [[nodiscard("For safety")]] Status detect(const cv::Mat &src_img, std::vector<Armor> &armors);

        /**
         * @brief 预处理
         * @param src_img 原图
         * @param dst_img 目标图
         * @return Status 状态
         */
        [[nodiscard("For safety")]] Status pretreat(const cv::Mat &src_img, cv::Mat &dst_img);

        /**
         * @brief 查找灯条
         * @param src_img 原图
         * @param lightbars 目标灯条
         * @return Status 状态
         */
        [[nodiscard("For safety")]] Status findLightbar(const cv::Mat &binary_img, std::vector<LightBar> &lightbars);

        /**
         * @brief 匹配灯条对
         * @param lightbars 灯条
         * @param lightbar_couples 灯条对
         * @return Status 状态
         */
        [[nodiscard("For safety")]] Status matchLightbarCouple(const std::vector<LightBar> &lightbars, std::vector<LightBarCouple> &lightbar_couples);

        /**
         * @brief 匹配装甲板
         * @param lightbar_couples 灯条对
         * @param armors 装甲板
         * @return Status 状态
         */
        [[nodiscard("For safety")]] Status getArmor(const std::vector<LightBarCouple> &lightbar_couples, std::vector<Armor> &armors);

        // /**
        //  * @brief 匹配机器人
        //  * @param armors 装甲板
        //  * @param robots 机器人
        //  * @return Status 状态
        //  */
        // int getRobot(const std::vector<Armor> &armors, std::vector<Robot> &robots);

        /**
         * @brief 判断装甲板尺寸
         * @param armor 装甲板
         * @return ArmorSize 装甲板尺寸
         */
        ArmorSize judgeArmorSize(const std::array<cv::Point2f, 4> &angle_points) const;

        // /**
        //  * @brief 判断装甲板类型
        //  * @param armor 装甲板
        //  * @return ArmorLabel 装甲板类型
        //  */
        // const ArmorLabel judgeArmorLabel(const cv::Mat &src_img, const Armor &armor) const;

        // /**
        //  * @brief 判断装甲板类型
        //  * @param lightbar_couple 灯条对
        //  * @param armor_label 装甲板类型
        //  * @return ArmorLabel 装甲板类型
        //  */
        // ArmorType judgeArmorType(const std::array<cv::Point2d, 4> &angle_points, const ArmorLabel armor_label) const;
        /**
         * @brief 判断装甲板颜色
         * @param channel_imgs 通道图
         * @param lightbar 灯条
         * @return LightColor 装甲板颜色
         */
        LightColor judgeColor(const std::array<cv::Mat, 3> &channel_imgs, const cv::RotatedRect &lightbar) const;

        // /**
        //  * @brief 判断机器人类型
        //  * @param armors 装甲板
        //  * @return RobotType 机器人类型
        //  */
        // const RobotType judgeRobotType(const std::vector<Armor> &armors) const;

        void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg);
        void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr &camera_info_msg);

        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
        rclcpp::Publisher<autoaim_sys_interfaces::msg::Armors>::SharedPtr pub_armors_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
    };
}

#endif // DECOGNITION_NODE_HPP_