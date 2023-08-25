/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-25 16:08:28
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-08-25 17:36:36
 * @FilePath: /Sentry_AutoSystem/temp_src/src/Recognition.hpp
 * @Description: 识别
 *
 * Copyright (c) 2023 by Vergissmeinnicht, All Rights Reserved.
 */
#ifndef RECOGNITION_HPP
#define RECOGNITION_HPP

#include <opencv2/opencv.hpp>

namespace rm
{
    enum Status
    {
        OK = 0,   /**< 正常*/
        ERROR = 1 /**< 错误*/
    };
    /**
     * @brief 物体颜色
     */
    enum LightColor
    {
        UNKNOW = 0, /**< 未知颜色*/
        RED = 1,    /**< 红色*/
        BLUE = 2    /**< 蓝色*/
    };
    /**
     * @brief 装甲板尺寸
     */
    enum ArmorSize
    {
        SMALL = 0, /**< 小装甲板*/
        BIG = 1    /**< 大装甲板*/
    };
    enum ArmorLabel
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
    /**
     * @brief 机器人类型
     */
    enum RobotType
    {
        UNKNOWN = 0,          /**< 未知单位类型 */
        HERO = 1,             /**< 英雄单位 */
        ENGINEER = 2,         /**< 工程单位 */
        ODW_STANDARD = 3,     /**< 全向轮步兵单位 */
        BALANCE_STANDARD = 4, /**< 平衡步兵单位 */
        SENTRY = 7,           /**< 哨兵单位 */
        OUTPOST = 6,          /**< 前哨站单位 */
        BASE = 8              /**< 基地单位 */
    };
    /**
     * @brief 灯条
     */
    using LightBar = cv::RotatedRect;

    /**
     * @brief 灯条对
     */
    struct LightBarCouple
    {
        LightBar left_lightbar;                /**< 左灯条*/
        LightBar right_lightbar;               /**< 右灯条*/
        LightColor color = LightColor::UNKNOW; /**< 灯条对颜色*/
        /**
         * @brief 构造灯条对
         * @param left 左灯条
         * @param right 右灯条
         * @param light_color 灯条对颜色
         */
        LightBarCouple(const cv::RotatedRect &left, const cv::RotatedRect &right, const LightColor light_color) : left_lightbar(left),
                                                                                                                  right_lightbar(right),
                                                                                                                  color(light_color) {}
    };

    /**
     * @brief 装甲板
     */
    struct Armor
    {
        std::array<cv::Point2d, 4> angle_points;                                /**< 装甲板四个角点*/
        cv::Point2d center_2d;                                                  /**< 装甲板2D中心点*/
        cv::Point3d center_3d;                                                  /**< 装甲板3D中心点*/
        cv::Point3d rotation_3d;                                                /**< 装甲板3D旋转向量*/
        ArmorLabel armor_label = ArmorLabel::NEGATIVE;                          /**< 装甲板类型*/
        double label_confidencel = 0.0;                                         /**< 装甲板类型置信度*/
        std::chrono::time_point<std::chrono::high_resolution_clock> time_stamp; /**< 时间戳 */
    };

    /**
     * @brief 机器人
     */
    struct Robot
    {
        std::vector<Armor> record_armors;          /**< 上一次装甲板 */
        std::vector<Armor> latest_armors;          /**< 装甲板 */
        RobotType robot_type = RobotType::UNKNOWN; /**< 机器人类型 */
    };

    /**
     * @brief 识别
     *
     * 识别装甲板
     */
    class Recognition
    {
    private:
        cv::Mat src_img;                     /**< 原图 */
        std::array<cv::Mat, 3> channel_imgs; /**< 通道图 */
        cv::Mat gray_img;                    /**< 灰度图 */
        cv::Mat binary_img;                  /**< 二值图 */
        Armor armor;                         /**< 装甲板 */
        std::array<Robot, 8> robots = {};    /**< 机器人 */

        /**
         * @brief 预处理
         * @param src_img 原图
         * @param dst_img 目标图
         * @return Status 状态
         */
        int pretreat(cv::Mat &src_img, cv::Mat &dst_img);

        /**
         * @brief 二值化
         * @param src_img 原图
         * @param lightbars 目标灯条
         * @return Status 状态
         */
        int findLightbar(const cv::Mat &binary_img, std::vector<LightBar> &lightbars);

        /**
         * @brief 匹配灯条对
         * @param lightbars 灯条
         * @param lightbar_couples 灯条对
         * @return Status 状态
         */
        int matchLightbarCouple(const std::vector<LightBar> &lightbars, std::vector<LightBarCouple> &lightbar_couples);

        /**
         * @brief 匹配装甲板
         * @param lightbar_couples 灯条对
         * @param armors 装甲板
         * @return Status 状态
         */
        int getArmor(const std::vector<LightBarCouple> &lightbar_couples, std::vector<Armor> &armors);

        /**
         * @brief 匹配机器人
         * @param armors 装甲板
         * @param robots 机器人
         * @return Status 状态
         */
        int getRobot(const std::vector<Armor> &armors, std::vector<Robot> &robots);

        /**
         * @brief 判断装甲板尺寸
         * @param armor 装甲板
         * @return ArmorSize 装甲板尺寸
         */
        const ArmorSize judgeArmorSize(const Armor &armor) const;

        /**
         * @brief 判断装甲板类型
         * @param armor 装甲板
         * @return ArmorLabel 装甲板类型
         */
        const ArmorLabel judgeArmorLabel(const cv::Mat &src_img, const Armor &armor) const;

        /**
         * @brief 判断装甲板类型
         * @param armor 装甲板
         * @param armor_label 装甲板类型
         * @return ArmorLabel 装甲板类型
         */
        const ArmorSize judgeArmorSize(const Armor &armor, const ArmorLabel armor_label) const;
        /**
         * @brief 判断装甲板颜色
         * @param src_img 原图
         * @param lightbar 灯条
         * @return LightColor 装甲板颜色
         */
        const LightColor judgeColor(const cv::Mat &src_img, const cv::RotatedRect &lightbar) const;
        
        /**
         * @brief 判断机器人类型
         * @param armors 装甲板
         * @return RobotType 机器人类型
         */
        const RobotType judgeRobotType(const std::vector<Armor> &armors) const;
    public:
        Recognition(/* args */);
        ~Recognition();
    };
}

#endif