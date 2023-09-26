/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-28 18:13:02
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-09-26 21:40:45
 * @FilePath: /Sentry_AutoSystem/src/recognition_package/include/recognition_package/utools.hpp
 * @Description: Utools.
 * 
 * Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved. 
 */

#ifndef SRC_RECOGNITION_PACKAGE_INCLUDE_RECOGNITION_PACKAGE_UTOOLS_HPP_
#define SRC_RECOGNITION_PACKAGE_INCLUDE_RECOGNITION_PACKAGE_UTOOLS_HPP_

#include <opencv2/opencv.hpp>

/**
 * @brief 计算给定参数的平方值
 *
 * @tparam T 参数类型
 * @param t 给定参数
 * @return double 参数的平方值
 */
template <typename T>
inline double square(const T &t)
{
    return t * t;
}

/**
 * @brief 计算平面上两个点之间的欧几里德距离
 *
 * @tparam T 点的类型
 * @param t1 第一个点
 * @param t2 第二个点
 * @return double 两个点之间的欧几里德距离
 */
template <typename T>
inline double dist2D(const T &t1, const T &t2)
{
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y));
}

/**
 * @brief 计算三维空间中两个点之间的欧几里德距离
 *
 * @tparam T 点的类型
 * @param t1 第一个点
 * @param t2 第二个点
 * @return double 两个点之间的欧几里德距离
 */
template <typename T>
inline double dist3D(const T &t1, const T &t2)
{
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
}

/**
 * @brief 检查一个矩形是否在给定的图像大小范围内
 *
 * @tparam T 矩形的类型
 * @param t 要检查的矩形
 * @param size 图像大小
 * @return 矩形是否图像范围内
 */
template <typename T>
inline bool checkRectSafe(const T &t, const cv::Size &size)
{
    if (t.x < 0 || t.y < 0 ||
        t.width < 0 || t.width > size.width ||
        t.height < 0 || t.height > size.height ||
        t.x + t.width > size.width || t.y + t.height > size.height ||
        t.height > size.height)
        return false;

    return true;
}

/**
 * @brief 将一个矩形调整为在给定的图像大小范围内
 *
 * @tparam T 矩形的类型
 * @param t 要调整的矩形（输入参数），如果超出图像范围，会被调整为在图像内部
 * @param size 图像大小
 * @return true 调整后的矩形在图像范围内\\
 * @return false 调整后的矩形超出图像范围，调整为完全包含图像
 */
template <typename T>
inline bool makeRectSafe(T *t, const cv::Size &size)
{
    if (t->x < 0)
        t->x = 0;
    if (t->width > size.width)
        t->width = size.width;
    if (t->x + t->width > size.width)
        t->x = size.width - t->width;
    if (t->y < 0)
        t->y = 0;
    if (t->height > size.height)
        t->height = size.height;
    if (t->y + t->height > size.height)
        t->y = size.height - t->height;
    if (t->width <= 0 || t->height <= 0)
    {
        // 如果矩形的宽度或高度小于等于0，将矩形调整为完全包含图像
        t->x = 0;
        t->y = 0;
        t->width = size.width;
        t->height = size.height;
        return false;
    }
    return true;
}
#endif  // SRC_RECOGNITION_PACKAGE_INCLUDE_RECOGNITION_PACKAGE_UTOOLS_HPP_
