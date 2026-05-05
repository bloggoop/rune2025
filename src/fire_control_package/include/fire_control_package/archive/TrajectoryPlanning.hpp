#ifndef FIRE_CONTROL_PACKAGE__TRAJECTORYPLANNING_HPP
#define FIRE_CONTROL_PACKAGE__TRAJECTORYPLANNING_HPP

#include "Eigen/Dense"
#include "fire_control_package/archive/Polynomial.hpp"
#include <rclcpp/rclcpp.hpp>
#include <vector>

class TP
{
private:
    Polynomial coeffs;
    double currentTime;
    double currentValue;
    double referenceValue;
    double planFrequency;
    double maxAccel;

public:
    TP(double _planFrequency);

    void PlanTrajectory(Eigen::Vector<double, 6> _state, double dt);
    double Update(double time);
    double GetValue();
    double GetVelocity(double time);
    double GetAcceleration(double time);
    void MaxAccel();
    double GetMaxAccel();
};

#endif
