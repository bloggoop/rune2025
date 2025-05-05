#ifndef FIRE_CONTROL_PACKAGE__POLYNOMIAL_HPP
#define FIRE_CONTROL_PACKAGE__POLYNOMIAL_HPP

#include <vector>
#include <iostream>
#include <cmath>
#include <algorithm>

#define MAXIT 100
#define EPSS 1.0e-15
#define MT 10

class Polynomial
{
private:
    std::vector<std::pair<double, int>> Coeff_Deg;
    bool foundRoots;

public:
    std::vector<double> roots;
    Polynomial(std::vector<std::pair<double, int>> coeff_deg);
    Polynomial(double coeff, int deg);
    ~Polynomial() = default;

    template <typename T>
    double value(T x)
    {
        int size = Coeff_Deg.size();
        double result = Coeff_Deg[size - 1].first;
        for (int i = size - 2; i >= 0; i--)
        {
            result = result * x + Coeff_Deg[i].first;
        }
        return result;
    }

    Polynomial derivative() const;
    void laguer(double &x, int *its);
    Polynomial horner(double x);
    void findRoots();
};

#endif
