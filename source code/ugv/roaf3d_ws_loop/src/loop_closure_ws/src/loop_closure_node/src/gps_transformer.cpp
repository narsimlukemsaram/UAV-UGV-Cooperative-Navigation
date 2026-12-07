#include "gps_transformer.h"

void GPSTransformer::setLLA(double lon, double lat, double alt){
    longitude_ = DEGToRAD(lon);
    latitude_ = DEGToRAD(lat);
    altitude_ = alt;
    sin_latitude_ = std::sin(latitude_);
    cos_latitude_ = std::cos(latitude_);
    sin_longitude_ = std::sin(longitude_);
    cos_longitude_ = std::cos(longitude_);
}

void GPSTransformer::setENUOrigin(double lon, double lat, double alt){
    setLLA(lon, lat, alt);
    
    Eigen::AngleAxisd ayaw((M_PI_2 + longitude_), Eigen::Vector3d::UnitZ()); // 从地心系到东北天的坐标系的每个轴转过的角度
    Eigen::AngleAxisd aroll((M_PI_2 - latitude_), Eigen::Vector3d::UnitX());

    Eigen::Matrix3d matrix_E_T = (ayaw * aroll).toRotationMatrix(); // 内旋，ZYX右乘，表示地心坐标系到东北天坐标系的变换
    
    rotation_matrix_ = matrix_E_T.inverse(); // 取逆，表示东北天坐标系到地心坐标系的变换，该变换可以将地心坐标系下的向量变换到东北天坐标系
    std::cout << "matrix = " << std::endl << rotation_matrix_ << std::endl;

    WGS84ToECEF();
    ecef_origin_ = ecef_coordinates_;
    std::cout << std::fixed << "ecef_origin_ = " << ecef_origin_[0] << " " << ecef_origin_[1] << " " << ecef_origin_[2] << std::endl;
}

std::vector<double> GPSTransformer::returnECEFcoordinates(){
    WGS84ToECEF();
    return ecef_coordinates_;
}

std::vector<double> GPSTransformer::returnENUcoordinates(){
    WGS84ToENU();
    return enu_coordinates_;
}

Eigen::Matrix3d GPSTransformer::returnRotationMatrix(){
    return rotation_matrix_;
}

void GPSTransformer::WGS84ToECEF(){
    ecef_coordinates_.resize(3);
    N_ = a_ / std::sqrt(1 - e_square_ * sin_latitude_ * sin_latitude_);
    double x = (altitude_ + N_) * cos_latitude_ * cos_longitude_;
    double y = (altitude_ + N_) * cos_latitude_ * sin_longitude_;
    double z = (altitude_ + (1 - e_square_) * N_) * sin_latitude_;
    ecef_coordinates_[0] = x;
    ecef_coordinates_[1] = y;
    ecef_coordinates_[2] = z;
}

void GPSTransformer::ECEFToENU(){

    Eigen::Vector3d ecef_offset(3);
    ecef_offset[0] = ecef_coordinates_[0] - ecef_origin_[0];
    ecef_offset[1] = ecef_coordinates_[1] - ecef_origin_[1];
    ecef_offset[2] = ecef_coordinates_[2] - ecef_origin_[2];

    ecef_offset = rotation_matrix_ * ecef_offset;

    enu_coordinates_.resize(3);
    enu_coordinates_[0] = ecef_offset[0];
    enu_coordinates_[1] = ecef_offset[1];
    enu_coordinates_[2] = ecef_offset[2];
}

void GPSTransformer::WGS84ToENU(){
    WGS84ToECEF();
    ECEFToENU();
}

// test
/* int main(){
    GPSTransformer GPSTransformer;
    GPSTransformer.setENUOrigin(30.1, 34.0, 251.5);
    GPSTransformer.setLLA(30.1, 34, 252.5);
    std::cout << GPSTransformer.returnENUcoordinates()[0] << " " << GPSTransformer.returnENUcoordinates()[1] 
    << " " << GPSTransformer.returnENUcoordinates()[2] << std::endl;
    return 0;
} */