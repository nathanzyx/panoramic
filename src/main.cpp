#include <iostream>
#include <opencv2/opencv.hpp>
#include "stitcher.hpp"
#include <cstring>

std::string WINDOW_NAME = "Panorama";

int main(int argc, char* argv[]) 
{
    /*
        0. validate arguments
    */
    if (argc < 4 || argc > 5) 
    {
        std::cout << "Expected the following format: <executable> <path/to/image_1> <path/to/image_2> <'sift' or 'orb'>" << std::endl;
        return 0;
    }

    // get debug status
    bool debug = (argc == 5 && std::string(argv[4]) == "-debug");

    // load images
    cv::Mat image_1 = cv::imread(argv[1]);
    cv::Mat image_2 = cv::imread(argv[2]);

    if (image_1.empty() || image_2.empty()) 
    {
        std::cout << "Image(s) failed to load." << std::endl;
        return 0;
    }



    /*
        1. select feature detection algorithm
    */
    std::string method = argv[3];
    panorama::feature_detector detector; // initialize detector type

    // set detector type based on 3rd argument
    if (method == "sift" || method == "SIFT") { detector = panorama::feature_detector::SIFT; }
    else if (method == "orb" || method == "ORB") { detector = panorama::feature_detector::ORB; }
    else
    { 
        std::cout << "Unspecified feature detector: " << method << std::endl;
        return 0;
    }


    /*
        2. get stitched image from panorama namespace
    */
    panorama::metrics metrics;
    cv::TickMeter timer_main;
    timer_main.start();

    cv::Mat panorama = panorama::stitch(image_1, image_2, detector, metrics);

    timer_main.stop();
    metrics.total_time_ms = timer_main.getTimeMilli();


    /*
        metrics output
    */
    std::cout << "-------- METRICS --------" << std::endl;
    std::cout << "  Feature Detection: " << std::endl;
    std::cout << "      Detector: " << (detector == panorama::feature_detector::SIFT ? "SIFT" : "ORB") << std::endl;
    std::cout << "      Image 1 keypoints: " << metrics.num_keypoints_img_1 << std::endl;
    std::cout << "      Image 2 keypoints: " << metrics.num_keypoints_img_2 << std::endl;
    std::cout << "  RANSAC Metrics: " << std::endl;
    std::cout << "      Accepted correspondences (matches): " << metrics.num_matches << std::endl;
    std::cout << "      Number of inliers: " << (metrics.num_inliers != -1 ? std::to_string(metrics.num_inliers) : "-") << std::endl;
    std::cout << "      Number of outliers: " << (metrics.num_outliers != -1 ? std::to_string(metrics.num_outliers) : "-") << std::endl;
    std::cout << "      Inlier ratio: " << (metrics.inlier_ratio != -1 ? std::to_string(metrics.inlier_ratio) : "-") << std::endl;
    std::cout << "      Mean reprojection error: " << (metrics.reprojection_error != -1 ? std::to_string(metrics.reprojection_error) : "-") << std::endl;
    std::cout << "  Execution Times: " << std::endl;
    std::cout << "      Feature detection time (ms): " << (metrics.feat_detec_time_ms != -1 ? std::to_string(metrics.feat_detec_time_ms) : "-") << std::endl;
    std::cout << "      Feature matching time (ms): " << (metrics.feat_match_time_ms != -1 ? std::to_string(metrics.feat_match_time_ms) : "-") << std::endl;
    std::cout << "      Homography estimation time (ms): " << (metrics.estimate_homography_time_ms != -1 ? std::to_string(metrics.estimate_homography_time_ms) : "-") << std::endl;
    std::cout << "      Image warping time (ms): " << (metrics.img_warping_time_ms != -1 ? std::to_string(metrics.img_warping_time_ms) : "-") << std::endl;
    std::cout << "      Total time (ms): " << (metrics.total_time_ms != -1 ? std::to_string(metrics.total_time_ms) : "-") << std::endl;
    

    if (panorama.empty()) 
    {
        std::cout << "-------- FAILED TO STITCH IMAGES --------" << std::endl;
        return 0;
    }

    cv::namedWindow(WINDOW_NAME, cv::WINDOW_NORMAL);
    cv::imshow(WINDOW_NAME, panorama);
    cv::waitKey(0);
    cv::destroyAllWindows();
    cv::waitKey(1);
    return 0;
}
