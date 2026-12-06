#pragma once

#include <opencv2/opencv.hpp>

namespace panorama {

    /*
        metrics for data collection and comparison of different detectors
        under varying circumstances
    */
    struct metrics 
    {
        // number of keypoints in each image
        int num_keypoints_img_1 = 0;
        int num_keypoints_img_2 = 0;

        // number of correspondences from Lowes ratio test
        int num_matches = 0;

        // ransac measurements
        int num_inliers = -1;
        int num_outliers = -1;
        double inlier_ratio = -1;

        // reprojection error (mean between all inliers)
        double reprojection_error = -1;

        // execution time of each pipeline stage (initialized to -1)
        double feat_detec_time_ms = -1;
        double feat_match_time_ms = -1;
        double estimate_homography_time_ms = -1;
        double img_warping_time_ms = -1;
        double total_time_ms = -1;
    };


    /*
        data structures --------------------------------------------------------
    */
    /*
        feature detection method
    */
    enum class feature_detector 
    {
        SIFT, ORB
    };

    /*
        detected features storage (size, angle, strength)
    */
    struct features 
    {
        std::vector<cv::KeyPoint> keypoints;
        cv::Mat descriptors;
    };



    /*
        helper methods --------------------------------------------------------
    */
    /*
        helper method to return detected features of a single image
    */
    features detect_features(
        cv::Mat& image,
        feature_detector method
    );

    /*
        return matched features between two images
    */
    std::vector<cv::DMatch> match_features(
        features& image_1_features,
        features& image_2_features,
        feature_detector method,
        float ratio_threshold = .75
    );

    /*
        return the ransac homography matrix.
        this maps points on image 2 in the first images coordinates.
    */
    cv::Mat estimate_homography(
        features& image_1_features,
        features& image_2_features,
        std::vector<cv::DMatch>& matches,
        metrics& metrics
    );


    
    /*
        full stitching method --------------------------------------------------------
    */
    /*
        
    */
    cv::Mat stitch(
        cv::Mat& image_1,
        cv::Mat& image_2,
        feature_detector detector,
        metrics& metrics
    );

} // namespace panorama

