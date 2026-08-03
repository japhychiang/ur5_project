2026-07-31 15:44:05,049 - utils.logger - INFO - 视觉服务初始化完成
2026-07-31 15:44:05,049 - utils.logger - INFO - TPC矩阵: 
[[-9.99915162e-01 -1.30257266e-02  7.28665593e-06 -3.88340000e-02]
 [ 1.30257143e-02 -9.99913081e-01  2.03999530e-03  2.12986000e-01]
 [-1.92863984e-05  2.03991714e-03  9.99997919e-01 -1.19210000e-01]
 [ 0.00000000e+00  0.00000000e+00  0.00000000e+00  1.00000000e+00]]
2026-07-31 15:44:05,050 - utils.logger - INFO - 坐标转换服务初始化完成
2026-07-31 15:44:05,051 - utils.logger - INFO - command:p,1,0,11.002,-88.692,79.962,-73.981,-94.013,142.773,-452.367,-194.417,479.289,-160.974,60.880,-5.519

2026-07-31 15:44:05,051 - utils.logger - INFO - TCP连接成功: 127.0.0.1:50000
2026-07-31 15:44:07,746 - utils.logger - INFO - response:1
2026-07-31 15:44:12,753 - utils.logger - INFO - 读取视觉结果文件: E:\center-refrac\1\position_00105.json，文件名: position_00105.json
2026-07-31 15:44:12,753 - utils.logger - INFO - 已将文件重命名为: E:\center-refrac\1\converted_position_00105.json
2026-07-31 15:44:14,791 - utils.logger - INFO - command:p,1,0,11.002,-88.692,79.962,-73.981,-94.013,142.773,-452.367,-194.417,479.289,-160.974,60.880,-5.519

2026-07-31 15:44:17,557 - utils.logger - INFO - response:1
2026-07-31 15:44:22,561 - utils.logger - INFO - 读取视觉结果文件: E:\center-refrac\1\position_00106.json，文件名: position_00106.json
2026-07-31 15:44:22,562 - utils.logger - INFO - 已将文件重命名为: E:\center-refrac\1\converted_position_00106.json
2026-07-31 15:44:23,585 - utils.logger - INFO - command:p,1,0,11.002,-88.692,79.962,-73.981,-94.013,142.773,-452.367,-194.417,479.289,-160.974,60.880,-5.519

2026-07-31 15:44:26,337 - utils.logger - INFO - response:1
2026-07-31 15:44:31,339 - utils.logger - INFO - 读取视觉结果文件: E:\center-refrac\1\position_00107.json，文件名: position_00107.json
2026-07-31 15:44:31,340 - utils.logger - INFO - 已将文件重命名为: E:\center-refrac\1\converted_position_00107.json
2026-07-31 15:44:31,341 - utils.logger - INFO - 点位1中心位姿计算完成:

[-0.07242514664525704, -0.007957398462958199, 0.37085891035893903, -0.7068613549717467, 0.004006591940809867, -0.01587337471164595, 0.707162646103278]
2026-07-31 15:44:31,341 - utils.logger - INFO - 点位2中心位姿计算完成:

[-0.07244023276884197, -0.007980525943838664, 0.3708499573346672, -0.7069414492888549, 0.004010563696811984, -0.01587926562771789, 0.7070824220551177]
2026-07-31 15:44:31,341 - utils.logger - INFO - 【阶段二中心拟合完成 - 拟合中心】: 
[-0.0724326897070495, -0.007968962203398431, 0.3708544338468031, 0.7069014032703097, -0.004008577825275528, 0.015876320195285412, -0.7071225352195634]
2026-07-31 15:44:31,342 - utils.logger - INFO - 阶段二中心拟合完成 - 法兰偏移: [37.88206603817308, 217.8889237386575, 101.71477047806937] mm, [-2.112332981676491, -0.4048157622597645, 89.2280940689991] deg





传入的点位有2个：

点位1中心位姿:

[-0.07242514664525704, -0.007957398462958199, 0.37085891035893903, -0.7068613549717467, 0.004006591940809867, -0.01587337471164595, 0.707162646103278]

点位2中心位姿:

[-0.07244023276884197, -0.007980525943838664, 0.3708499573346672, -0.7069414492888549, 0.004010563696811984, -0.01587926562771789, 0.7070824220551177]

通过一下函数计算出的中心位姿应该为？

```python
def least_squares_fit_pro(center_poses):
    """
    使用混合高精算法拟合综合装配基准中心（解耦空间直线投影与齐次四元数平均）
    
    参数：
        center_poses: 多个点位的中心位姿列表，每个元素为 [x, y, z, qw, qx, qy, qz]
    
    返回：
        dict: 包含与原程序完全一致的拟合结果字典
    """
    # 1. 严格输入检查
    n = len(center_poses)
    if n < 2:
        raise ValueError("至少需要2个中心位姿进行拟合")
    
    # 2. 提取数据
    poses = np.array(center_poses)
    positions = poses[:, :3]   # 提取 XYZ
    quats = poses[:, 3:7]     # 提取 qw, qx, qy, qz
    
    # 3. 计算全局均值点（作为更抗噪的空间理想中心）
    mean_point = np.mean(positions, axis=0)
    
    # 4. 计算中心化后的点集
    centered_points = positions - mean_point
    
    # 5. 健壮的空间直线主方向求解（采用奇异值分解 SVD，规避退化风险）
    # 当点完全重合时，SVD 仍能稳定返回正交基，配合后面的四元数平均实现完美容错
    _, _, Vt = np.linalg.svd(centered_points)
    direction_vector = Vt[0, :]
    direction_vector = direction_vector / np.linalg.norm(direction_vector)
    
    # 6. 将所有点投影到主方向上
    projections = []
    for point in positions:
        vector = point - mean_point
        projection_length = np.dot(vector, direction_vector)
        projected_point = mean_point + projection_length * direction_vector
        projections.append(projected_point)
    projections = np.array(projections)
    
    # 7. 姿态拟合：基于 4x4 矩阵的特征值四元数平均法 (Muller Method)
    # 不再抛弃原始姿态，而是计算这组四元数在旋转空间内的数学期望值
    M = np.zeros((4, 4))
    for q in quats:
        q_col = q.reshape(4, 1)
        M += q_col @ q_col.T
    
    eigenvalues, eigenvectors = np.linalg.eigh(M)
    best_quat = eigenvectors[:, np.argmax(eigenvalues)]
    best_quat = best_quat / np.linalg.norm(best_quat)  # 归一化齐次处理
    
    qw, qx, qy, qz = best_quat[0], best_quat[1], best_quat[2], best_quat[3]
    
    # 8. 计算拟合误差（与原程序定义完全一致：所有点到投影直线的平均欧氏距离）
    distances = []
    for point, proj in zip(positions, projections):
        dist = np.linalg.norm(point - proj)
        distances.append(dist)
    fit_error = np.mean(distances)
    
    # 9. 返回拟合结果（接口定义、键值对命名与原程序 100% 保持一致）
    return {
        'fitted_center': [mean_point[0], mean_point[1], mean_point[2], qw, qx, qy, qz],
        'fit_error': fit_error,                                    # 拟合误差（米）
        'centers': center_poses,                                   # 输入的原始数据
        'projections': [p.tolist() for p in projections],          # 投影线上的点列表
        'direction_vector': direction_vector.tolist()              # 拟合出的主方向
    }

```





**逻辑更改：**

新增优化需求如下：

主要功能：trigger_and_load中，在获取到json数据后，先进行坐标转换，具体为将获取到相机坐标系的数据后先转为机器人基坐标系的下的数据再进行后处理。因此在phase_one_alignment和phase_two_fitting中的业务逻辑也需要调整，将这部分重复内容调整出

我已经新增加了def HIKPose_to_homogenous_matrix(flange_pose,euler_style="zyx"):函数，用于将获取到的海康机器臂法兰位姿转换为齐次矩阵

以下是在trigger_and_load中的具体业务逻辑：

- 获取到json数据后，计算4孔/2孔中心点的位姿拟合计算变成一个中心点
- 其次，这个中心点是相机坐标系下，本次步骤需要将其转换为法兰坐标系的位姿
- 再次，将法兰坐标系下的位姿转换为机器人基坐标系的位姿，最后返回在机器人基坐标系的位姿数据

phase_two_fitting中需要调整的内容

- 遍历每个点位，计算各自的中心位姿可以删除
- 将获取到的数据直接进行 least_squares_fit_pro拟合，拟合后的数据就是机器人基坐标系的位姿，无需进行相对移动位姿计算，直接返回即可

phase_one_alignment中需要调整的内容

- 验证数据有效后，返回机器人基坐标系的位姿即可
- 返回的数据格式不能变，但是无用的数据可以删除

你先评估我需要更改的内容的合理性，本次先不更改代码，等我确认后再进行代码的变更

严禁自行扩展变更，仅仅合理范围内进行变更



需要确认的关键问题确认如下：

1.选择方案B

2.无需新增参数，内部兼容

3.已经修复，删除了t = np.array(x, y, z)

4.修改为兼容模式，保留delta_pose，同时增加机器人基坐标系下的位姿

5.实际应用中，需要拍摄空间不同点位，然后将空间的点位进行中心拟合，如果不变更为机器人基坐标系的位姿，将无法计算

6.建议同以上的4点。

先评估我需要更改的内容的合理性，本次先不更改代码，等我确认后再进行代码的变更

严禁自行扩展变更，仅仅合理范围内进行变更



需要二次确认的细节如下：

1.是的

2.采用方案B，计算flange_pose部分备注：适配UR5程序的法兰相对移动

3.采用方式1

4.HIKPose_to_homogenous_matrix 入参格式仍未对齐：入参是其他json文件，可以不用关联ur5程序

5.允许

先评估我需要更改的内容的合理性，本次先不更改代码，等我确认后再进行代码的变更

严禁自行扩展变更，仅仅合理范围内进行变更



针对法兰位姿的获取，我们来讨论一下：

1.法兰获取的位姿方式，机器人控制层是采用C++撰写的，视觉和坐标转换都是采用python撰写的，采用哪种方式可以更有效率的传递tcp位姿呢？

先评估内容或者方案，本次先不更改代码，等我确认后再进行代码的变更

严禁自行扩展变更，仅仅合理范围内进行变更





  def camera_to_base(self, vision_data, flange_pose_dict):中为什么有两个法兰位姿？flange_pose通过左乘T_base_flange就足够了吧？不理解为什么需要存在T_flange_from_cam, _, _ = get_transform_matrix(flange_pose)



阶段二没有中心拟合的计算过程，计算量是否非常大？。我建议trigger_and_load中应该采集完毕图像后就进行calculate_point_center_pose，直接返回拟合的相机坐标系的中心点，这样有利于数据的简化处理