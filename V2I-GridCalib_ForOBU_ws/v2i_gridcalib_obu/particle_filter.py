# -*- coding: utf-8 -*-
import numpy as np
from scipy.spatial.transform import Rotation

class ParticleFilter6DoF:
    """
    A 6-DoF particle filter for state estimation. It estimates the pose (translation + rotation)
    of the OBU camera relative to the RSU coordinate frame.
    一个用于状态估计的六自由度粒子滤波器。它估计OBU相机相对于RSU坐标系的位姿（平移+旋转）。
    """
    def __init__(self, num_particles, weights_params):
        self.N = num_particles
        self.particles = np.zeros((self.N, 7))  # [x, y, z, qx, qy, qz, qw]
        self.weights = np.ones(self.N) / self.N
        self.lambda1 = weights_params['lambda1'] # Weight for reprojection error
        self.lambda2 = weights_params['lambda2'] # Weight for epipolar error
        self.sigma = weights_params['sigma']     # Sigma for converting error to weight

    def initialize_particles_guided(self, priors):
        """
        Initializes particles in a guided manner instead of purely random.
        使用引导方式而非纯随机方式初始化粒子。
        priors: {'tx':(min,max), 'ty':(min,max), 'tz':(min,max), 
                 'yaw':(min,max), 'pitch':(min,max), 'roll':(min,max)}
        """
        for i in range(self.N):
            # Sample translation
            t = [np.random.uniform(*priors['t' + axis]) for axis in 'xyz']
            # Sample rotation (Euler angles in degrees)
            r_euler = [np.random.uniform(*priors[angle]) for angle in ['roll', 'pitch', 'yaw']]
            q = Rotation.from_euler('xyz', r_euler, degrees=True).as_quat()
            self.particles[i] = [*t, *q]
        self.weights.fill(1.0 / self.N)

    def update_weights(self, matches_2d_3d, matches_2d_2d, obu_cam_info, anchor_cam_info, T_rsu_anchor):
        """
        Updates the weight of each particle based on reprojection and epipolar errors.
        根据重投影误差和对极几何误差更新每个粒子的权重。
        """
        K_obu = np.array(obu_cam_info.k).reshape(3, 3)
        K_anchor = np.array(anchor_cam_info.k).reshape(3, 3)
        
        points_2d_obu_A, points_3d_rsu = matches_2d_3d
        points_2d_obu_B, points_2d_anchor = matches_2d_2d

        total_errors = np.zeros(self.N)

        for i in range(self.N):
            # Get particle pose T_rsu_obu
            t = self.particles[i, :3]
            q = self.particles[i, 3:]
            R = Rotation.from_quat(q).as_matrix()
            
            # --- 1. Calculate Reprojection Error ---
            # Project 3D points from RSU frame to OBU image plane
            points_3d_in_obu_frame = (R.T @ (points_3d_rsu - t).T).T
            projected_points = (K_obu @ points_3d_in_obu_frame.T).T
            # Normalize
            projected_points_2d = projected_points[:, :2] / projected_points[:, 2, np.newaxis]
            
            e_reprojection = np.mean(np.linalg.norm(points_2d_obu_A - projected_points_2d, axis=1))

            # --- 2. Calculate Epipolar Error ---
            # Pose of OBU camera relative to Anchor camera
            T_anchor_obu = np.linalg.inv(T_rsu_anchor) @ np.vstack([np.hstack([R, t.reshape(3,1)]), [0,0,0,1]])
            R_anchor_obu = T_anchor_obu[:3, :3]
            t_anchor_obu = T_anchor_obu[:3, 3]
            
            # Compute Fundamental Matrix F
            tx_skew_symmetric = np.array([[0, -t_anchor_obu[2], t_anchor_obu[1]],
                                          [t_anchor_obu[2], 0, -t_anchor_obu[0]],
                                          [-t_anchor_obu[1], t_anchor_obu[0], 0]])
            F = np.linalg.inv(K_anchor).T @ tx_skew_symmetric @ R_anchor_obu @ np.linalg.inv(K_obu)

            # Compute Sampson distance for all points
            p1 = np.hstack([points_2d_obu_B, np.ones((len(points_2d_obu_B), 1))])
            p2 = np.hstack([points_2d_anchor, np.ones((len(points_2d_anchor), 1))])
            
            numerator = np.sum(p2 * (F @ p1.T).T, axis=1)**2
            Fp1 = (F @ p1.T).T
            Fp2 = (F.T @ p2.T).T
            denominator = Fp1[:, 0]**2 + Fp1[:, 1]**2 + Fp2[:, 0]**2 + Fp2[:, 1]**2
            e_epipolar = np.mean(numerator / denominator)

            total_errors[i] = self.lambda1 * e_reprojection + self.lambda2 * e_epipolar

        # Convert total error to weights using a Gaussian kernel
        self.weights = np.exp(-total_errors / (2 * self.sigma**2))
        self.weights += 1e-9 # Avoid all weights being zero
        self.weights /= np.sum(self.weights)

    def resample(self):
        """
        Resamples the particles based on their weights.
        根据权重对粒子进行重采样。
        """
        indices = np.random.choice(np.arange(self.N), size=self.N, replace=True, p=self.weights)
        self.particles = self.particles[indices]
        self.weights.fill(1.0 / self.N)

    def get_mean_pose(self):
        """
        Computes the weighted average of the particle poses.
        计算粒子位姿的加权平均值。
        """
        # Weighted average for translation
        mean_t = np.average(self.particles[:, :3], weights=self.weights, axis=0)
        
        # Weighted average for rotation (quaternions) - more complex
        # A simple approach is to take the quaternion of the highest weighted particle
        best_particle_idx = np.argmax(self.weights)
        mean_q = self.particles[best_particle_idx, 3:]

        return mean_t, mean_q