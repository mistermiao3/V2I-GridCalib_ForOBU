# -*- coding: utf-8 -*-
import cv2
import numpy as np

class FeatureMatcher:
    """
    A class dedicated to feature extraction and matching.
    It uses ORB for feature detection and BFMatcher for matching.
    一个专用于特征提取和匹配的类。
    它使用ORB进行特征检测，使用BFMatcher进行匹配。
    """
    def __init__(self, n_features=1000, ratio_thresh=0.75):
        # Initialize the ORB detector and the Brute-Force Matcher.
        # 初始化ORB检测器和暴力匹配器。
        self.orb = cv2.ORB_create(nfeatures=n_features)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.ratio_thresh = ratio_thresh

    def match_2d_3d(self, obu_img_gray, raster_view_np):
        """
        Matches features between the OBU's 2D camera image and the RSU's rasterized view.
        在OBU的2D相机图像和RSU的光栅化视图之间匹配特征。
        
        Returns:
            A tuple of (list of 2D keypoints in OBU image, list of corresponding 3D points).
            返回一个元组 (OBU图像中的2D关键点列表, 对应的3D点列表)。
        """
        # Extract the intensity channel (channel 0) and normalize it to 8-bit for feature detection.
        # 提取强度通道（通道0）并将其归一化到8位以便于特征检测。
        intensity_view = (raster_view_np[:, :, 0] * 255).astype(np.uint8)

        # Detect and compute features for both images.
        # 为两张图像检测并计算特征。
        kp1, des1 = self.orb.detectAndCompute(obu_img_gray, None)
        kp2, des2 = self.orb.detectAndCompute(intensity_view, None)

        if des1 is None or des2 is None:
            return [], []

        # Use k-NN matching with Lowe's ratio test to find good matches.
        # 使用k-NN匹配和Lowe's ratio测试来寻找好的匹配。
        matches = self.bf.knnMatch(des1, des2, k=2)
        
        good_matches = []
        for m, n in matches:
            if m.distance < self.ratio_thresh * n.distance:
                good_matches.append(m)

        # Extract the 2D points from the OBU image and the corresponding 3D points from the raster view.
        # 从OBU图像中提取2D点，并从光栅化视图中提取对应的3D点。
        points_2d_obu = []
        points_3d_rsu = []
        for match in good_matches:
            # 2D point in OBU image
            # OBU图像中的2D点
            p2d = kp1[match.queryIdx].pt
            points_2d_obu.append(p2d)

            # Corresponding point in raster view
            # 光栅化视图中的对应点
            raster_pt_coords = kp2[match.trainIdx].pt
            u, v = int(raster_pt_coords[0]), int(raster_pt_coords[1])
            
            # Read the 3D coordinates from channels 1, 2, and 3
            # 从通道1, 2, 3中读取3D坐标
            p3d = raster_view_np[v, u, 1:] # [X, Y, Z]
            points_3d_rsu.append(p3d)
            
        return np.array(points_2d_obu, dtype=np.float32), np.array(points_3d_rsu, dtype=np.float32)

    def match_2d_2d(self, obu_img_gray, anchor_img_gray):
        """
        Matches features between the OBU's 2D camera image and the RSU's anchor camera image.
        在OBU的2D相机图像和RSU的锚点相机图像之间匹配特征。

        Returns:
            A tuple of (list of 2D keypoints in OBU image, list of 2D keypoints in anchor image).
            返回一个元组 (OBU图像中的2D关键点列表, 锚点相机图像中的2D关键点列表)。
        """
        kp1, des1 = self.orb.detectAndCompute(obu_img_gray, None)
        kp2, des2 = self.orb.detectAndCompute(anchor_img_gray, None)

        if des1 is None or des2 is None:
            return [], []

        matches = self.bf.knnMatch(des1, des2, k=2)

        good_matches = []
        for m, n in matches:
            if m.distance < self.ratio_thresh * n.distance:
                good_matches.append(m)

        points_2d_obu = np.array([kp1[m.queryIdx].pt for m in good_matches], dtype=np.float32)
        points_2d_anchor = np.array([kp2[m.trainIdx].pt for m in good_matches], dtype=np.float32)

        return points_2d_obu, points_2d_anchor