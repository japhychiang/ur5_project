from scipy.spatial.transform import Rotation as R
pose_data = [0.0, 0.0, 0.0, 0.010377, -0.009907, 0.706184, 0.707883]


pose = get_transform_matrix(pose_data)
