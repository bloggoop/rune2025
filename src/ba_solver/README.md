## BA优化


根据RoboMaster机器人制作规范，非平衡机器人在平地上，每块装甲板相对地面坐标系的姿态角应为Roll=0，Pitch=15°，Yaw=$\theta$，其中只有Yaw角度是未知的。可以根据这个特征求取装甲板的Yaw角度，参考上海交通大学2023年全国赛青工会上的展示。

我们使用BA优化的方式来求取Yaw角度，BA（光束法平差，Bundle Adjustment）优化是一种特殊的最小二乘问题，其通过最小化重投影误差来求取相机位姿。

假设装甲板Yaw角度为$\theta$，相机系下装甲板位姿为$(R^{camera}_{armor},t^{camera}_{armor})$，IMU系下相机姿态为$R^{imu}_{camera}$，相机内参为$K$，装甲板第$i$个角点在装甲板坐标系下为$P^{armor}_i$。

则易得$R^{camera}_{armor}$为$\theta$的一元函数值：
$$
R^{camera}_{armor} = {R^{imu}_{camera}}^T \cdot R^{imu}_{armor} = R^{camera}_{imu} \cdot R(Z,\theta) \cdot R(Y,15°) \cdot R(X,0) = f(\theta)
$$

装甲板角点在图像中的未归一化投影坐标为：
$$
P^{img}_i = K \cdot (R^{camera}_{armor} \cdot P^{armor}_i + t^{camera}_{armor})
$$

其中$t^{camera}_{armor}$可用PnP的结果。

设每个角点在图像中识别到的坐标为$P^{det}_i$，则有误差函数：
$$
e(\theta) = \sum^{n}_{i} \left\| P^{det}_i - \frac{P^{img}_i}{P^{img}_i.z} \right\|^2
$$

最小化该误差函数即可得到优化后的Yaw角度$\hat{\theta}$：
$$
\hat{\theta} = \argmin_{\theta} \space e(\theta)
$$

可以使用各类数值优化方法，例如最速下降、高斯牛顿等方法求解，但更推荐使用一些现成的优化库，例如G2O、Ceres实现该问题的求解。

在优化过程中相机节点发送的坐标系是基于ros坐标系的，而我们做重投影是基于opencv坐标系的，所以我们要在graph_optimizer.cpp这个代码里将惯性系下yaw角合成旋转矩阵并转换到相机系下后加基于ros的坐标系转换成基于opencv的坐标系再进行重投影。
- ceres-solver库 (Sophus库依赖)
   ```bash
   git clone https://github.com/ceres-solver/ceres-solver.git
   cd ceres-solver
  mkdir build && cd build
   cmake ..
   make -j
   sudo make install
   ```
- Sophus库 (G2O库依赖)
   ```bash
   git clone https://github.com/strasdat/Sophus
   cd Sophus
   mkdir build && cd build
   cmake ..
   make -j
   sudo make install
   ```
- G2O库 (优化装甲板Yaw角度)
    ```bash
    sudo apt install libeigen3-dev libspdlog-dev libsuitesparse-dev qtdeclarative5-dev qt5-qmake libqglviewer-dev-qt5
    git clone https://github.com/RainerKuemmerle/g2o
    cd g2o
    mkdir build && cd build
    cmake ..
    make -j
    sudo make install
    ```

cmake 要升级版本