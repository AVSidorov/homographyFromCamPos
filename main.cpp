#include <iostream>
#include <Eigen/Geometry>
#include <opencv2/core/core.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

int distPos = 1000;
int zenithPos = 0;
int azimuthPos = 0;

static void replot(int, void *) {
    Eigen::Matrix3d cameraMatrix;
    cameraMatrix << 1000, 0, 500, 0, 1000, 500, 0, 0, 1;
    cv::Mat img(1001, 1001, CV_8UC3, cv::Scalar(0, 0, 0));

    double distance = 1. + distPos;
    double zenith = 1. * zenithPos;
    double azimuth = 1. * azimuthPos;
    double shift = 0;
    double width = 200;
    double height = 100;

    Eigen::Vector3d tl = cameraMatrix * Eigen::Vector3d(-width / 2, height / 2, distance);
    tl = tl / tl.z();
    Eigen::Vector3d br = cameraMatrix * Eigen::Vector3d(width / 2, -height / 2, distance);
    br = br / br.z();
    cv::rectangle(img, cv::Point(tl.x(), tl.y()), cv::Point(br.x(), br.y()), cv::Scalar(255, 255, 255), -1);
    // cv::rectangle(img, cv::Point(495, 495), cv::Point(505, 505), cv::Scalar(110, 55, 255), -1);
    cv::line(img, cv::Point(500, 0), cv::Point(500, 1000), cv::Scalar(255, 0, 0), 2);
    cv::line(img, cv::Point(0, 500), cv::Point(1000, 500), cv::Scalar(0, 0, 255), 2);

    Eigen::AffineCompact3d c2i1 = Eigen::Translation3d(shift, shift, distance)
                                  * Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitZ()); // camera rotation

    Eigen::AffineCompact3d c2i2 = Eigen::Translation3d(shift, shift, distance) * (
                                   Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitZ()) // camera rotation
                                  * (Eigen::AngleAxisd(zenith * M_PI / 180, Eigen::Vector3d::UnitY())
                                  * Eigen::AngleAxisd(azimuth * M_PI / 180, Eigen::Vector3d::UnitZ())
                                  ));

    Eigen::Matrix3d r_1to2 = c2i2.rotation().matrix() * c2i1.rotation().matrix().inverse();
    auto t_1to2 = c2i2.rotation().matrix() * (-c2i1.rotation().matrix().transpose() * c2i1.translation()) + c2i2.
                  translation();


    Eigen::Vector3d normal1 = c2i1.rotation() * Eigen::Vector3d(0, 0, 1);
    double d_inv_1 = 1 / distance;
    Eigen::Matrix3d add = d_inv_1 * t_1to2 * normal1.transpose();
    // std::cout << add << std::endl << std::endl;

    Eigen::Matrix3d h = cameraMatrix * (r_1to2 + add) * cameraMatrix.inverse();

    cv::Mat homography2;
    cv::eigen2cv(h, homography2);
    homography2 /= homography2.at<double>(2, 2);

    cv::Mat img1;
    cv::warpPerspective(img, img1, homography2, img.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::line(img1, cv::Point(500, 0), cv::Point(500, 1000), cv::Scalar(0, 255, 0), 2);
    cv::line(img1, cv::Point(0, 500), cv::Point(1000, 500), cv::Scalar(0, 255, 0), 2);

    cv::imshow("img1", img1);
}

int main() {
    cv::namedWindow("img1", cv::WINDOW_NORMAL);
    cv::resizeWindow("img1", 500, 500);

    cv::createTrackbar("Distance", "img1", &distPos, 10000, replot);
    cv::createTrackbar("Zenith", "img1", &zenithPos, 180, replot);
    cv::createTrackbar("Azimuth", "img1", &azimuthPos, 360, replot);
    replot(distPos, 0);
    while (cv::waitKey(100) != 27) {
    };
    cv::destroyAllWindows();

    return 0;
}
