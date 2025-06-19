#include "fire_control_package/Polynomial.hpp"
#include <stdexcept>
#include <cmath>

Polynomial::Polynomial(std::vector<std::pair<double, int>> coeff_deg) : foundRoots(false)
{
    int last_deg = 0;
    std::sort(coeff_deg.begin(), coeff_deg.end(), [](const auto &a, const auto &b)
              { return a.second < b.second; });
    for (const auto &term : coeff_deg)
    {
        double coeff = term.first;
        int deg = term.second;
        for (int i = last_deg; i < deg; i++)
        {
            Coeff_Deg.push_back({0.0, i});
        }
        Coeff_Deg.push_back({coeff, deg});
        last_deg = deg + 1;
    }
}

Polynomial::Polynomial(double coeff, int deg) : foundRoots(false)
{
    for (int i = 0; i < deg; i++)
    {
        Coeff_Deg.push_back({0.0, i});
    }
    Coeff_Deg.push_back({coeff, deg});
}

Polynomial Polynomial::derivative() const
{
    std::vector<std::pair<double, int>> new_coeff_deg;

    if (Coeff_Deg.empty())
        return Polynomial(0.0, 0);

    for (const auto &coeff_deg : Coeff_Deg)
    {
        if (coeff_deg.second > 0)
        {
            double new_coeff = coeff_deg.first * coeff_deg.second;
            new_coeff_deg.emplace_back(new_coeff, coeff_deg.second - 1);
        }
    }
    return Polynomial(new_coeff_deg);
}

void Polynomial::laguer(double &x, int *its)
{
    int m = Coeff_Deg.back().second;
    int iter;
    double err, abx, abp, abm;
    double b, d, f, g, h, sq, gp, gm, g2, dx, x1;
    static double frac[] = {0.1, 0.5, 0.25, 0.75, 0.13, 0.38, 0.62, 0.88, 1.0};

    for (iter = 1; iter < MAXIT; iter++)
    {
        *its = iter;
        b = Coeff_Deg[m].first;
        err = std::abs(b);
        d = f = 0.0;
        abx = std::abs(x);
        for (int j = m - 1; j >= 0; j--)
        {
            f = x * f + d;
            d = x * d + b;
            b = x * b + Coeff_Deg[j].first;
            err = std::abs(b) + abx * err;
        }
        err *= EPSS;
        if (std::abs(b) <= err)
            return;
        g = d / b;
        g2 = g * g;
        h = g2 - 2.0 * (f / b);
        sq = std::sqrt(std::abs((m - 1) * (m * h - g2)));
        gp = g + sq;
        gm = g - sq;
        abp = std::abs(gp);
        abm = std::abs(gm);
        if (abp < abm)
            gp = gm;
        dx = (gp != 0.0) ? (double)m / gp : std::exp(std::log(1 + abx));
        x1 = x - dx;
        if (x == x1)
            return;
        if (iter % MT)
            x = x1;
        else
            x -= dx * frac[iter / MT];
    }
    roots.push_back(x);
    throw x;
}

Polynomial Polynomial::horner(double x)
{
    int degree = Coeff_Deg.back().second;
    std::vector<std::pair<double, int>> new_coeff_deg;
    double remainder = Coeff_Deg[degree].first;
    for (int i = degree - 1; i >= 0; i--)
    {
        new_coeff_deg.emplace_back(remainder, i);
        remainder = remainder * x + Coeff_Deg[i].first;
    }
    return Polynomial(new_coeff_deg);
}

void Polynomial::findRoots()
{
    Polynomial solver = *this;
    if (foundRoots)
        return;

    int degree = Coeff_Deg.back().second;
    if (degree == 0)
    {
        roots.push_back(0.0);
    }
    else if (degree == 1)
    {
        roots.push_back(-Coeff_Deg[0].first / Coeff_Deg[1].first);
    }
    else if(degree == 2)
    {
        double a = Coeff_Deg[2].first;
        double b = Coeff_Deg[1].first;
        double c = Coeff_Deg[0].first;
        double discriminant = b * b - 4 * a * c;
        if (discriminant > 0)
        {
            roots.push_back((-b + std::sqrt(discriminant)) / (2 * a));
            roots.push_back((-b - std::sqrt(discriminant)) / (2 * a));
        }
    }
    else
    {
        for (int i = 0; i < degree; i++)
        {
            int its = 0;
            double root = 1.0;
            solver.laguer(root, &its);
            roots.push_back(root);
            solver = solver.horner(root);
        }
    }
    foundRoots = true;
}
