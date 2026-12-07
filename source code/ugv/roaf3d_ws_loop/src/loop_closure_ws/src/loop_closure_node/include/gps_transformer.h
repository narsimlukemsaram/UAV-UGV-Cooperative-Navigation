#include <iostream>
#include <cmath>
#include <vector>
#include <Eigen/Eigen>
/* 
    GPS坐标转换工具，公式参考于：https://archive.psas.pdx.edu/CoordinateSystem/Latitude_to_LocalTangent.pdf
*/
#define DEGToRAD(degree) degree * M_PI / 180.0
#define RADToDEG(rad) rad * 180.0 / M_PI

class GPSTransformer{
    public:
        GPSTransformer() = default;
        ~GPSTransformer() = default;
        void setLLA(double lon, double lat, double alt); // LLA : Longitude, Latitude, Altitude，即设置经纬高三值
        void setENUOrigin(double lon, double lat, double alt); // 将某一个经纬高坐标设置为东北天坐标系的原点
        Eigen::Matrix3d returnRotationMatrix();
        std::vector<double> returnECEFcoordinates();
        std::vector<double> returnENUcoordinates();
    private:
        void WGS84ToECEF(); // 从WGS84经纬高坐标系转换到ECEF地心地固坐标系
        void ECEFToENU();   // 从地心地固坐标系转换到东北天坐标系
        void WGS84ToENU();

        const double a_ = 6378137.0; // 地球椭球体长轴
        const double b_ = 6356752.3142; // 地球椭球体短轴

        const double f_ = (a_-b_)/a_; // 椭圆扁率
        const double e_square_ = f_*(2-f_); // 椭圆离心率的平方
        const double e_ = std::sqrt(e_square_); // 椭圆离心率 e = c/a, c = sqrt(a^2-b^2)
        double N_ = 0.0; // 椭圆上某一点的曲率半径

        double longitude_;
        double latitude_;
        double altitude_;
        double sin_latitude_;
        double cos_latitude_;
        double sin_longitude_;
        double cos_longitude_;
        std::vector<double> ecef_coordinates_; // ECEF坐标系下的坐标
        std::vector<double> enu_coordinates_; // ENU东北天坐标系下的坐标
        std::vector<double> ecef_origin_;
        Eigen::Matrix3d rotation_matrix_;
};