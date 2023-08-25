/*
 * @Author: Vergissmeinnicht zjz0@outlook.com
 * @Date: 2023-08-25 17:42:29
 * @LastEditors: Vergissmeinnicht zjz0@outlook.com
 * @LastEditTime: 2023-08-25 17:44:29
 * @FilePath: /Sentry_AutoSystem/temp_src/src/UTools/UTools.hpp
 * @Description: 
 * 
 * Copyright (c) 2023 by Vergissmeinnicht, All Rights Reserved. 
 */
#ifndef UTOOLS_HPP
#define UTOOLS_HPP

/**
 * @brief 计算给定参数的平方值
 *
 * @tparam T 参数类型
 * @param t 给定参数
 * @return double 参数的平方值
 */
template <typename T>
inline const double square(const T &t)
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
inline const double dist2D(const T &t1, const T &t2)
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
inline const double dist3D(const T &t1, const T &t2)
{
    return std::sqrt(square(t1.x - t2.x) + square(t1.y - t2.y) + square(t1.z - t2.z));
}

/**
 * @brief 计算两个时间点之间的时间差（毫秒）
 *
 * @param end 结束时间点
 * @param start 开始时间点
 * @return double 时间差（毫秒）
 */
inline const double getTimeDiff(const std::chrono::time_point<std::chrono::high_resolution_clock> &end, const std::chrono::time_point<std::chrono::high_resolution_clock> &start)
{
    return static_cast<std::chrono::duration<double, std::milli>>(end - start).count();
}

/**
 * @brief 获取从指定起始时间点到当前时间点的时间差（毫秒）
 *
 * @param _startTime 起始时间点
 * @return float 时间差（毫秒）
 */
inline const float getNowTime(const std::chrono::time_point<std::chrono::high_resolution_clock> &_startTime)
{
    return static_cast<std::chrono::duration<float, std::milli>>(std::chrono::high_resolution_clock::now() - _startTime).count();
}


#endif