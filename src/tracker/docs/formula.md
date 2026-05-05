

# 推导概述

使用 SymPy 进行符号计算，推导从球坐标系到笛卡尔坐标系的误差传播公式。

# Python 推导代码

```
import sympy as sp

r, theta ,phi = sp.symbols('r theta phi')
sigma_r2, sigma_theta2, sigma_phi2 = sp.symbols('sigma_r2, sigma_theta2, sigma_phi2')
x = r * sp.sin(theta) * sp.cos(phi)
y = r * sp.sin(theta) * sp.sin(phi)
z = r * sp.cos(theta)

variables = sp.Matrix([r, theta, phi])

function = sp.Matrix([x, y, z])

J = function.jacobian(variables)

print("J",J)

J_transpose = sp.transpose(J)

print("J_transpose",J_transpose)

SigmaM = sp.Matrix([[sigma_r2, 0, 0],
                    [0, sigma_theta2, 0],
                    [0, 0, sigma_phi2]])

sigmaP = J * SigmaM * J_transpose

print(sigmaP)
for row in sigmaP.tolist():
    print('sigmaP',row)
```