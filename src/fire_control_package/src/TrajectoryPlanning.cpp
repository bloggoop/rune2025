#include "fire_control_package/TrajectoryPlanning.hpp"

TP::TP(double _planFrequency)
    : coeffs(0.0, 0), currentTime(0), currentValue(0), referenceValue(0), planFrequency(_planFrequency) {}

void TP::PlanTrajectory(Eigen::Vector<double, 6> _state, double dt)
{
    std::vector<std::pair<double, int>> coeff_deg;
    currentTime = 0.0;
    referenceValue = _state(1);

    double dt2 = dt * dt;
    double dt3 = dt2 * dt;
    double dt4 = dt3 * dt;
    double dt5 = dt4 * dt;

    Eigen::Matrix<double, 6, 1> Coeffs = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> Theta = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 6> M = Eigen::Matrix<double, 6, 6>::Zero();
    Theta << _state(0), _state(1), _state(2), _state(3), _state(4), _state(5);
    M << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
         1.0, dt, dt2, dt3, dt4, dt5,
         0.0, 1.0, 0.0, 0.0, 0.0, 0.0,
         0.0, 1.0, 2.0 * dt, 3.0 * dt2, 4.0 * dt3, 5.0 * dt4,
         0.0, 0.0, 2.0, 0.0, 0.0, 0.0,
         0.0, 0.0, 2.0, 6.0 * dt, 12.0 * dt2, 20.0 * dt3;

    Coeffs = M.inverse() * Theta;
    for (int i = 0; i < 6; i++)
    {
        coeff_deg.emplace_back(Coeffs(i), i);
    }
    coeffs = Polynomial(coeff_deg);
}

double TP::Update(double time)
{
    currentValue = coeffs.value(time);
    return currentValue;
}

double TP::GetValue()
{
    return coeffs.value(currentTime);
}

double TP::GetVelocity(double time)
{
    try
    {
        Polynomial derivative_poly = coeffs.derivative();
        return derivative_poly.value(time);
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error in TP::GetVelocity: " << e.what() << std::endl;
        return 0.0;
    }
}

double TP::GetAcceleration(double time)
{
    return coeffs.derivative().derivative().value(time);
}

void TP::MaxAccel()
{
    Polynomial Accel = coeffs.derivative().derivative();
    Polynomial dAccel = Accel.derivative();
    dAccel.findRoots();
    if (dAccel.roots.size() >= 2)
    {
        maxAccel = std::max(Accel.value(dAccel.roots[0]), Accel.value(dAccel.roots[1]));
    }
}

double TP::GetMaxAccel()
{
    return maxAccel;
}
