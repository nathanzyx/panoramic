#include "stitcher.hpp"

#include <algorithm>
#include <random>
#include <cmath>

namespace panorama 
{
    /*
        detect_features
    */
    features detect_features(
        cv::Mat& image,
        feature_detector method
    ) 
    {
        cv::Mat image_grayscale;
        // convert from default cv import colors to grayscale
        cv::cvtColor(image, image_grayscale, cv::COLOR_BGR2GRAY);

        cv::Ptr<cv::Feature2D> detector;
        // get cv builtin feature detection algorithms
        switch (method) 
        {
            case feature_detector::SIFT: detector = cv::SIFT::create(2000); break;
            case feature_detector::ORB: detector = cv::ORB::create(2000); break;
            default: detector = cv::SIFT::create(); break;
        }

        features features;
        /*
            extract features and descriptors from the image
            detectAndCompute finds the keypoints in an image and computes their 
        */
        detector->detectAndCompute(image_grayscale, cv::noArray(), features.keypoints, features.descriptors);

        return features;
    }



    /*
        match_features

        return type: std::vector<cv::DMatch>:
            - a vector of matched references (indices) between the two images input feature 
            vectors which are sufficiently different from other closely matched features.

        cv::DMatch:
            - float distance: norm distance between 2 matched descriptors.
            - int imgIdx: index of the train image, not used here.
            - int queryIdx: index of the keypoint in the first image.
            - int trainIdx: index of the keypoint in the second image.

    */
    std::vector<cv::DMatch> match_features(
        features& features_1, // the first image's vector of keypoint features and <MAT DESCRIPTORS EXPLANATION>
        features& features_2, // the second image's vector of keypoint features and <MAT DESCRIPTORS EXPLANATION>
        feature_detector method, // method of feature detection (e.g. SIFT or ORB)
        float ratio_threshold // threshold in which the closest feature match must differ 
        // from the next closest to be kept as a matching feature between the two images.
    ) 
    {
        // vector of sufficient matches across the two images
        std::vector<cv::DMatch> kept_matches;

        // if either image has no descriptors; there is nothing to match, we return 0 matches.
        // ideally, this should never be the case.
        if (features_1.descriptors.empty() || features_2.descriptors.empty()) return kept_matches;

        /*
            perform feature matching

            SIFT: uses euclidean norm since it's descriptors (vector of gradients of pixels 
            surrounding the associated keypoint location) are vectors.
            (cv::NORM_L2 is more commonly used for SIFT)

            ORB: uses hamming norm since it's descriptors use binary values, so we instead
            count how many bits are different between the two.

            https://docs.opencv.org/4.13.0/d2/de8/group__core__array.html
        */
        cv::NormTypes matching_method = method == feature_detector::SIFT ? cv::NORM_L2 : method == feature_detector::ORB ? cv::NORM_HAMMING : cv::NORM_L2;
        /*
            init the brute force matcher

            we are using brute force matching because it is the simplest
            method to perform this. Processing overhead is increased because each 
            feature in one image is compared against each feature in the other image 
            (quadratic growth), even if some feature comparisons can be discarded beforehand.

            https://docs.opencv.org/3.4.20/d3/da1/classcv_1_1BFMatcher.html
        */
        cv::BFMatcher matcher(matching_method);
        /*
            find the nearest n neighbours. this is done so that when we detect which keypoints 
            best match, we can check the other closest value neighbours to ensure the chosen 
            match is sufficiently unique compared the next 1 or 2 closest keypoints.

            knnMatch does this for the two sets of descriptors, returning the set of n closest 
            matches for each feature.

            https://docs.opencv.org/3.4.20/dc/dc3/tutorial_py_matcher.html
        */
        std::vector<std::vector<cv::DMatch>> closest_matches;
        matcher.knnMatch(features_1.descriptors, features_2.descriptors, closest_matches, 2);
        /*
            only keep matches whose similarity is beyond a threshold of it's closest neighbours
        */
        for (auto& pair : closest_matches) 
        {
            // discard matches with 1 or 0 matches to prevent error on the next comparison step
            if (pair.size() < 2) continue;
            // pull the 2 best matches
            cv::DMatch& best = pair[0];
            cv::DMatch& second_best = pair[1];
            // add the best match if it's distance is sufficiently better than the second best
            if (best.distance < (ratio_threshold * second_best.distance)) kept_matches.push_back(best);
        }

        return kept_matches;
    }


    
    /*
        estimate_homography

        estimates a homography between the set of similar image features
    */
    cv::Mat estimate_homography(
        features& image_1_features,
        features& image_2_features,
        std::vector<cv::DMatch>& matches,
        metrics& metrics
    ) 
    {
        // ensure at least 4 correspondences
        // this technically should also ensure that no 3 points are collinear
        if (matches.size() < 4) return cv::Mat();

        // get the corresponding keypoint coordinates for each feature vector
        std::vector<cv::Point2f> points_1, points_2;
        for (auto& match : matches) 
        {
            points_1.push_back(image_1_features.keypoints[match.queryIdx].pt);
            points_2.push_back(image_2_features.keypoints[match.trainIdx].pt);
        }

        // estimate the homography with ransac to reject the outliers
        cv::Mat inlier_mask;
        cv::Mat H = cv::findHomography(points_2, points_1, cv::RANSAC, 2.5, inlier_mask);

        if (H.empty()) return cv::Mat(); // return empty matrix if estimation fails

        /*
            collect metrics -----------------------------------------------------------------
        */
        metrics.num_inliers = cv::countNonZero(inlier_mask);
        metrics.num_outliers = static_cast<int>(matches.size()) - metrics.num_inliers;
        metrics.inlier_ratio = static_cast<double>(metrics.num_inliers) / matches.size();
        /*
            reprojection error
            
            error of predicted pixel (x^',y^') and observed pixel (x',y')

            euclidean distance e_i = sqrt( (x^' - x')^2 + (y^' - y')^2 )
        */
        std::vector<cv::Point2f> projected;
        cv::perspectiveTransform(points_2, projected, H);
        double error = 0;
        for (int i = 0; i < static_cast<int>(points_1.size()); i++) 
        {
            // ignore correspondences not in H
            if (inlier_mask.at<uchar>(i) == 0) continue;

            double e_i = cv::norm(projected[i] - points_1[i]);
            error += e_i;
        }
        // get the mean of the error, if not, the projection error stays at its init value
        if (metrics.num_inliers > 0) metrics.reprojection_error = error / metrics.num_inliers;

        return H;
    }



    /*
        stitch

        returns the final stitched together image using the above methods
    */
    cv::Mat stitch(
        cv::Mat& image_1,
        cv::Mat& image_2,
        feature_detector detector,
        metrics& metrics
    ) 
    {

        cv::TickMeter timer;
        timer.start();

        // 1. detect features
        features image_1_features = detect_features(image_1, detector);
        features image_2_features = detect_features(image_2, detector);

        // log time to detect features for given detector, and number of keypoints
        timer.stop();
        metrics.feat_detec_time_ms = timer.getTimeMilli();
        metrics.num_keypoints_img_1 = image_1_features.keypoints.size();
        metrics.num_keypoints_img_2 = image_2_features.keypoints.size();
        timer.reset();
        timer.start();

        // 2. match features
        std::vector<cv::DMatch> matches = match_features(
            image_1_features, 
            image_2_features, 
            detector,
            .75
        );

        timer.stop();
        metrics.feat_match_time_ms = timer.getTimeMilli();
        metrics.num_matches = matches.size();
        timer.reset();
        timer.start();


        // 3. estimate homography with RANSAC
        cv::Mat homography = estimate_homography(
            image_1_features, 
            image_2_features, 
            matches,
            metrics
        );

        timer.stop();
        metrics.estimate_homography_time_ms = timer.getTimeMilli();
        timer.reset();

        // edge case
        if (homography.empty()) return cv::Mat();

        timer.start();
        
        /*
            4. warp images
        */
        float image_2_width = static_cast<float> (image_2.cols);
        float image_2_height = static_cast<float> (image_2.rows);
        std::vector<cv::Point2f> image_2_corners = 
        {
            // TL, TR, BL, BR
            {0,0},{image_2_width, 0},{0, image_2_height},{image_2_width, image_2_height}
        };
        /* 
            use the homography to image_2's corners to tell us where image_2 should be
            relative to image_1.
        */
        std::vector<cv::Point2f> image_2_corners_warped;
        cv::perspectiveTransform(image_2_corners, image_2_corners_warped, homography);

        /* 
            5. Get dimensions of the new canvas
        */
        // start with image 1 dimensions
        float min_x = 0, min_y = 0;
        float max_x = image_1.cols, max_y = image_1.rows;
        // extend the dimensions based on the new corners of warped image 2
        for (cv::Point2f& corner : image_2_corners_warped) 
        {
            min_x = std::min(min_x, corner.x);
            min_y = std::min(min_y, corner.y);
            max_x = std::max(max_x, corner.x);
            max_y = std::max(max_y, corner.y);
        }
        // round minimums down and maximums up
        min_x = static_cast<int> (std::floor(min_x));
        max_x = static_cast<int> (std::ceil(max_x));
        min_y = static_cast<int> (std::floor(min_y));
        max_y = static_cast<int> (std::ceil(max_y));
        // define the translation both images will undergo to fit the new canvas
        int translation_x = -min_x;
        int translation_y = -min_y;
        // create translation matrix T
        cv::Mat T = (cv::Mat_<double>(3, 3) <<
            1,0,translation_x,
            0,1,translation_y,
            0,0,1
        );

        /* 
            6. combine into a panorama
        */
        cv::Mat panorama;
        cv::warpPerspective(
            image_2, 
            panorama, 
            T * homography, 
            cv::Size(max_x - min_x, max_y - min_y)
        );
        // create the rectangle where image 1 is and add it to the panorama
        cv::Rect image_1_rectangle(
            translation_x,
            translation_y,
            image_1.cols,
            image_1.rows
        );
        image_1.copyTo(panorama(image_1_rectangle));

        timer.stop();
        metrics.img_warping_time_ms = timer.getTimeMilli();

        return panorama;
    }
} // namespace panorama