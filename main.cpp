#include <iostream>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

int main() {
    cv::Mat img(1001, 1001, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::rectangle(img, cv::Point(300, 400), cv::Point(700, 600), cv::Scalar(255, 255, 255), -1);
    cv::rectangle(img, cv::Point(495, 495), cv::Point(505, 505), cv::Scalar(0, 0, 255), -1);
    cv::line(img, cv::Point(500, 0), cv::Point(500, 1000), cv::Scalar(255, 0, 0), 2);
    cv::line(img, cv::Point(0, 500), cv::Point( 1000, 500), cv::Scalar(255, 0, 0), 2);
    cv::namedWindow("img", cv::WINDOW_NORMAL);
    cv::resizeWindow("img", 500, 500);
    cv::imshow("img", img);

    // std::vector<cv::Point2f> pts1{{400, 400}, {400, 600}, {600, 600}, {600, 400}};
    // float k = sqrt(2);
    // std::vector<cv::Point2f> pts2{
    //         {500, 500 - 100 * k}, {500 + 100 * k, 500}, {500, 500 + 100 * k}, {500 - 100 * k, 500}
    // };
    // auto homologie = cv::getPerspectiveTransform(pts1, pts2);
    // std::cout << homologie << std::endl << std::endl;


    Eigen::Matrix3d cameraMatrix;
    cameraMatrix << 100, 0, 500, 0, 100, 500, 0, 0, 1;

    double distance = 1000;
    double shift = 0;

    Eigen::AffineCompact3d c2i1 = Eigen::Translation3d(shift, shift, distance)* Eigen::AngleAxisd(0, Eigen::Vector3d::UnitX()) ;
    Eigen::AffineCompact3d c2i2 = Eigen::Translation3d(shift, shift, distance)*(Eigen::AngleAxisd(10*M_PI/180, Eigen::Vector3d::UnitZ())
    * Eigen::AngleAxisd(10*M_PI/180, Eigen::Vector3d::UnitY()));

    Eigen::Matrix3d r_1to2 = c2i2.rotation().matrix() * c2i1.rotation().matrix().inverse();
    auto t_1to2 = c2i2.rotation().matrix()*(-c2i1.rotation().matrix().transpose() * c2i1.translation()) + c2i2.translation();

    // std::cout << rotation.matrix() << std::endl << std::endl;
    // std::cout << r_1to2 << std::endl << std::endl;
    // std::cout << t_1to2 << std::endl << std::endl;


    Eigen::Vector3d normal1 = c2i1.rotation()*Eigen::Vector3d(0,0,1);
    double d_inv_1 = 1/distance;
    Eigen::Matrix3d add = d_inv_1 * t_1to2 * normal1.transpose() ;
    // std::cout << add << std::endl << std::endl;

    Eigen::Matrix3d h = cameraMatrix * (r_1to2 + add) * cameraMatrix.inverse();

    cv::Mat homography2;
    cv::eigen2cv(h, homography2);
    homography2 /= homography2.at<double>(2,2);
    // std::cout << homologie2 << std::endl << std::endl;
    //
     cv::Mat img1;
     cv::warpPerspective(img, img1, homography2, img.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
     cv::line(img1, cv::Point(500, 0), cv::Point(500, 1000), cv::Scalar(0, 255, 0), 2);
     cv::line(img1, cv::Point(0, 500), cv::Point( 1000, 500), cv::Scalar(0, 255, 0), 2);
     cv::namedWindow("img1", cv::WINDOW_NORMAL);
     cv::resizeWindow("img1", 500, 500);
     cv::imshow("img1", img1);
    cv::waitKey(0);
    cv::destroyAllWindows();

    return 0;
}
