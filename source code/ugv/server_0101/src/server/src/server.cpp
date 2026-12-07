#include <cstdlib>
#include <iostream>
#include <string>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <arpa/inet.h>
#include <queue>
#include <mutex>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
//69ltz
#include <chrono>
#include <thread>
#include <std_msgs/msg/u_int8.hpp>

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "std_msgs/msg/bool.hpp"
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <eigen3/Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include "server/vfileoperation.h"
#include "server/VSocket.h"
#include "server/vstate.h"
#include "server/vreceiveDataStruct.h"
#include "server/RMD485.h"
#include "yaml-cpp/yaml.h"
#include <sys/statvfs.h>

#define ETH_NAME    "eno1"
using namespace std;
using PointType = pcl::PointXYZI;
using PointCloud = pcl::PointCloud<PointType>;
ScannerState scannerState = WAITING;

class server : public rclcpp::Node{
	private:

		std::shared_ptr<VSocket> pmonitor;//socket通信的全局变量 
		bool isClientReady = false;
		bool is_send_pc = true;
		bool is_send_pos = true;
		bool is_send_data = false;

		int startfilterC = 0;  //edit
		float PointFilterDistance = 0.25;  //edit point filter distance

		//暂存发送数据的变量
		std::vector<VPointI> pcBuffer;
		std::vector<VPoseStamped> posBuffer;
		char *pdataBuffer = NULL;

		//pcl::PointCloud<pcl::PointXYZINormal>::Ptr airpoints(new pcl::PointCloud<pcl::PointXYZINormal>());
		float current_x = 0.0, current_y=0.0, current_z=0.0;

		unsigned long repeatCnt = 0;
		int loopCnt = -1;

		//电机相关变量<motor>
		std::shared_ptr<RMD_Motor> m_motor;
		sensor_msgs::msg::JointState msgJointstate_;
		//flag_motor：0-关闭；1-尝试打开中；2-已经打开尝试初始化中；3-已经完毕并正常工作；
		int flag_motor = 1;  //初始值等于1，意思是模仿硬件按钮，server启动后，通电就转

		//一些临时变量
		int lastloopCnt = 0;
		int numOfNoChangeForloop = 0;
		int tmpCnt = 0;
		int motorCnt = 0; //<motor>


		rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subBodyCloud_;
		rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subWorldCloud_;
		rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subWorldCloud_Loop;
		rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subMapCloud_;
    	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subPose_;
		rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subPose_Loop;
		rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subGPS_;
		rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pubMotor_;
		rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr waypoint_publisher_;			//遥控采集路径点用的
		rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr ugv_mode_publisher_;         // 新增发布者69sltz

		std::shared_ptr<rosbag2_cpp::Writer> bagWriter_;
		std::shared_ptr<rosbag2_cpp::Writer> bagWriter_2_;  //edit
		std::mutex writeMtx_;

		// int cloudSkipNum_ = 0;
		int poseComeNum_ = -1;
		// bool isSendCloud_ = false;
		// bool isSendPose_ = false;
		// bool isConnect_ = false;
		// bool isPointTransSparse_ = false;
		// bool isRunRelocalization_ = false;
		    // 位置
    	Eigen::Vector3d ugv_position;
    	// 姿态（四元数）
    	Eigen::Quaterniond ugv_orientation;
		int clientSignalCount_ = -1;
		// motor
		double currVel_ = 180.0; // 设置旋转速度180.0度/s
		int staticNum_ = 0;
		int motorCnt_ = 0;
		double mAngle_ = 0.0;
		double angleBias_ = 0.0;
		int flagMotor_ = 1;
		bool killMotor_ = false;
		// for save map and pose
		bool isRecordMap_ = false;
		bool isRecordPose_ = false;
		// 代码和数据存放的基本路径，其他路径都是在该基本路径下的相对路径
		std::string basePath_;  //edit
		// basePath_下的相对路径，所以完整路径应该为：/home/khadas/vim4_new/data/prior_map/
		// 用于存放建图，闭环等处理后保存的bag包
		//std::string bagSavePath_ = "data/prior_map/";
		std::string bagSavePath_;  //edit
		SLAM_Algo SlamAlgo;
		bool loop_is_finish = false;
		// 检查磁盘空间（2026/01/22）
		double disk_avail_percent_ = 0.0;
		int disk_check_cnt_ = 0; // [新增] 用来控制检查磁盘的频率

	public:
		server(string algo) : Node("server_node"){
		    //69sltz初始化新增发布者
            ugv_mode_publisher_ = this->create_publisher<std_msgs::msg::UInt8>("/ugv/mode", 10);
			//SLAM
			subWorldCloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("/out/cld/world_ugv",rclcpp::SensorDataQoS() /*rclcpp::SensorDataQoS()*/, 
					std::bind(&server::mapping_pc_callback, this, std::placeholders::_1));  //edit
			// subMapCloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("/out/cld/map",100 /*rclcpp::SensorDataQoS()*/, 
			// 		std::bind(&server::MapCloudCb, this, std::placeholders::_1));  //edit
			subPose_ = this->create_subscription<nav_msgs::msg::Odometry>(/*"/out/odom"*/"/out_ugv", rclcpp::SensorDataQoS(), 
					std::bind(&server::mapping_pose_callback, this, std::placeholders::_1));  //edit
			subBodyCloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("/out/cld/body_ugv",rclcpp::SensorDataQoS() /*rclcpp::SensorDataQoS()*/, 
					std::bind(&server::bodyCloudCb, this, std::placeholders::_1));  //edit
			subGPS_ = this->create_subscription<sensor_msgs::msg::NavSatFix>("/gps/fix", rclcpp::SensorDataQoS(), 
					std::bind(&server::gpsCallBack, this, std::placeholders::_1));
		 	waypoint_publisher_ = this->create_publisher<std_msgs::msg::Bool>("/ugv/get_waypoint", 1);

			//Loop
			// subWorldCloud_Loop = this->create_subscription<sensor_msgs::msg::PointCloud2>("/loop/cld/world",100 /*rclcpp::SensorDataQoS()*/, 
			// 		std::bind(&server::mapping_pc_callback, this, std::placeholders::_1));  //edit
			// subPose_Loop = this->create_subscription<nav_msgs::msg::Odometry>("/loop/odom", rclcpp::SensorDataQoS(), 
			// 		std::bind(&server::mapping_pose_callback, this, std::placeholders::_1));  //edit

			//pubMotor_ = this->create_publisher<sensor_msgs::msg::JointState>("/motor_angles",rclcpp::SensorDataQoS());

			bagWriter_ = std::make_shared<rosbag2_cpp::Writer>();
			bagWriter_2_ = std::make_shared<rosbag2_cpp::Writer>();
			pmonitor = std::make_shared<VSocket>();
			
			//预先申请空间
			pdataBuffer = new char[500000];
			posBuffer.reserve(2);
			pcBuffer.reserve(30000);

			algo = algo == "roaf3d" ? "roaf3d" : "point_lio";
			//algo = algo == "roaf3d" ? "roaf3d" : "point_lio";
			//algo = algo == "point_lio" ? "point_lio" : "roaf3d";
			SlamAlgo = point_lio;
			basePath_ = "/home/khadas/roaf3d_ws_loop/";
			if(algo == "roaf3d")
			{
				SlamAlgo = roaf3d;
				basePath_ = "/home/khadas/roaf3d_ws_loop/";
			}

			bagSavePath_ = "/home/khadas/prior_map/";
			cout << "server 启动！"<< endl;
			cout << "当前使用算法: " << algo << endl;
		}
		~server(){
			delete []pdataBuffer;
		}
		// =========================================================
		// 新增磁盘空间占用率检测（2026/01/22）
		// =========================================================
		// [新增] 获取shell命令返回的double值 (移植自老版本 res_run_shell 逻辑)
		double get_shell_output_double(const char* cmd) {
			FILE *fp = popen(cmd, "r");
			if(fp == NULL) {
				return -1;
			}
			char line[1024];
			double res = 0;
			while(fgets(line, 1024, fp) != NULL) {
				res = atof(line); // 使用 atof 转换为 double
				break;
			}
			pclose(fp);
			return res;
		}
		// [新增] 发送带参数的提示包 (移植自老版本 sendPrompt_withPara)
		void sendPromptWithPara(const uint16_t &_flag, const uint32_t &_para) {
			DataMsg pack;
			strcpy(pack.packHead, "\xff\xcc\x33\x44\x2d\x42\x4f");
			pack.packHead[7] = '\0';
			pack.devID = 200108010;
			pack.stateFlag = scannerState;
			pack.flags = 0;
			pack.contents_flag = _flag;
			pack.dataLength1 = 1; // 标识有1个参数
			pack.dataLength2 = 0;
			uint16_t packLength = sizeof(pack);

			char* buf = pdataBuffer;
			memcpy(buf, (char*)&pack, packLength);
			buf += packLength;
			memcpy(buf, (char*)(&_para), sizeof(uint32_t));
			buf += sizeof(uint32_t);
			
			// 发送总长度 = 包头结构体 + uint32参数长度
			pmonitor->sendData(pdataBuffer, buf - pdataBuffer);
		}
		// =========================================================
		// 新增磁盘空间占用率检测（2026/01/22）
		// =========================================================
		// 获取本机mac地址
		bool is_get_mac()
		{
			char * mac_a = new char[6];
			int sockfd;
			struct ifreq ifr;

			sockfd = socket(AF_INET, SOCK_DGRAM, 0);
			if (sockfd == -1) {
				perror("socket error");
				exit(1);
			}
			strncpy(ifr.ifr_name, ETH_NAME, IFNAMSIZ);      //Interface name

			if (ioctl(sockfd, SIOCGIFHWADDR, &ifr) == 0) {  //SIOCGIFHWADDR »ñÈ¡hardware address
				memcpy(mac_a, ifr.ifr_hwaddr.sa_data, 6);
			}


			char buffer[64];

			string str_mac;

			for(int i = 0; i < 6;++i){
				sprintf(buffer, "%02x", mac_a[i]&0xff);
				str_mac += buffer;
				if(i < 5)
					str_mac += ":";
			}

			//cout << "mac = " << str_mac << endl;
			if("40:8d:5c:f8:37:4c" != str_mac){
				cout << "Copying files are FORBBIDON!" << endl;
				delete[] mac_a;
				return false;
			}

			delete[] mac_a;
			return true;
		}

		string SLAM_AlgoToString(SLAM_Algo algo) {
			switch (algo) {
				case point_lio:
					return "point_lio";
				case roaf3d:
					return "roaf3d";
				default:
					return "Unknown";
			}
		}

		//发送状态提示包
		void sendPrompt(const uint16_t &_flag)
		{
			DataMsg pack;
			strcpy(pack.packHead, "\xff\xcc\x33\x44\x2d\x42\x4f");
			pack.packHead[7] = '\0';
			pack.devID = 200108010;
			pack.stateFlag = scannerState;
			pack.flags = 0;
			pack.contents_flag = _flag;  
			pack.dataLength1 = 0;
			pack.dataLength2 = 0;
			uint16_t packLength = sizeof(pack);
			
			char* buf = pdataBuffer;
			memcpy(buf, (char*)&pack, packLength);
			pmonitor->sendData(pdataBuffer, packLength);
		}

		//发送任务参数包
		void sendWorkStatus()
		{
			if(scannerState == WAITING)
				return;
				
			DataMsg pack;
			strcpy(pack.packHead, "\xff\xcc\x33\x44\x2d\x42\x4f");
			pack.packHead[7] = '\0';
			pack.devID = 200108010;
			pack.stateFlag = scannerState;
			pack.flags = 0;
			pack.contents_flag = 2;  //传状态
			
			char* buf = pdataBuffer;
			
			if(scannerState == MAPPING)
			{
				pack.dataLength1 = sizeof(MapPack);
				pack.dataLength2 = 0;
				uint16_t packLength = sizeof(pack);
				memcpy(buf, (char*)&pack, packLength);
				buf += packLength;
				memcpy(buf, (char*)(&pmonitor->m_mapping_para), sizeof(MapPack));
				buf += sizeof(MapPack);
			}
			else if(scannerState == LOCATING)
			{
				pack.dataLength1 = sizeof(LocatePack);
				pack.dataLength2 = 0;
				uint16_t packLength = sizeof(pack);
				memcpy(buf, (char*)&pack, packLength);
				buf += packLength;
				memcpy(buf, (char*)(&pmonitor->m_locate_para), sizeof(LocatePack));
				buf += sizeof(LocatePack);
			}
			else if(scannerState == RELOOPING)
			{
				pack.dataLength1 = sizeof(ReLoopPack);
				pack.dataLength2 = 0;
				uint16_t packLength = sizeof(pack);
				memcpy(buf, (char*)&pack, packLength);
				buf += packLength;
				memcpy(buf, (char*)(&pmonitor->m_reloop_para), sizeof(ReLoopPack));
				buf += sizeof(ReLoopPack);
			}
			else if(scannerState == REMAPPING)
			{
				pack.dataLength1 = sizeof(ReMapPack);
				pack.dataLength2 = 0;
				uint16_t packLength = sizeof(pack);
				memcpy(buf, (char*)&pack, packLength);
				buf += packLength;
				memcpy(buf, (char*)(&pmonitor->m_remap_para), sizeof(ReMapPack));
				buf += sizeof(ReMapPack);
			}
			else if(scannerState == TMPING)
			{}
			
			pmonitor->sendData(pdataBuffer, buf-pdataBuffer);
		}

		//发送位姿及点云数据包
		void sendData()
		{
			DataMsg pack;
			strcpy(pack.packHead, "\xff\xcc\x33\x44\x2d\x42\x4f");
			pack.packHead[7] = '\0';
			pack.devID = 200108010;
			pack.stateFlag = scannerState;
			pack.flags = 0;
			pack.contents_flag = 0;
			pack.dataLength1 = 0;
			pack.dataLength2 = 0;
			uint16_t packLength = sizeof(pack);
			
			if(posBuffer.size() >0)
			{	
				uint16_t poseDataLength = sizeof(VPoseStamped) * posBuffer.size();
				pack.contents_flag = 4;  //位姿包
				pack.dataLength1 = posBuffer.size();

				char* buf = pdataBuffer;
				memcpy(buf, (char*)&pack, packLength);
				buf += packLength;
				memcpy(buf, (char*)posBuffer.data(), poseDataLength);
				buf += poseDataLength;

				pmonitor->sendData(pdataBuffer, buf-pdataBuffer);
				posBuffer.clear();
			}
			
			if(pcBuffer.size() > 0)
			{	

				//80个点一组 (80*16=1280)，这样使每个udp包控制在1400 Byte以下；（实际没用这个，用2000个点了）
				uint32_t now_i = 0;
				for(; (now_i+1999)<pcBuffer.size(); now_i+=2000)
				{
					pack.contents_flag = 3;  //全局点云包
					pack.dataLength1 = 2000;
					char* buf = pdataBuffer;
					memcpy(buf, (char*)&pack, packLength);
					buf += packLength;
					memcpy(buf, (char*)pcBuffer.data() + now_i*sizeof(VPointI), 2000*sizeof(VPointI));
					buf += 2000*sizeof(VPointI);
					
					pmonitor->sendData(pdataBuffer, buf-pdataBuffer);
					// if(scannerState == RELOOPING)
					// sleep(0.001);
				}
				
				if((pcBuffer.size()-1) >= now_i)  //最后剩的一点
				{
					pack.contents_flag = 3;  //全局点云包
					pack.dataLength1 = pcBuffer.size()-now_i;
					char* buf = pdataBuffer;
					memcpy(buf, (char*)&pack, packLength);
					buf += packLength;
					memcpy(buf, (char*)pcBuffer.data() + now_i*sizeof(VPointI), (pcBuffer.size()-now_i)*sizeof(VPointI) );
					buf += (pcBuffer.size()-now_i)*sizeof(VPointI);
					
					pmonitor->sendData(pdataBuffer, buf-pdataBuffer);
				}

				pcBuffer.clear();
			}
		}


		//发送点云重复的代码
		void point_repeat(const sensor_msgs::msg::PointCloud2::SharedPtr pointsData)
		{
			//cout << "cloud recieving!!!" <<endl;
			//开头不发送
			startfilterC ++;
			if(startfilterC <= 0  /*|| scannerState==RELOOPING && startfilterC<4*/)
			{ return; }
			PointCloud::Ptr airpoints(new PointCloud);

			//将ROS点云消息 转换为PCL点云格式
			pcBuffer.clear();
			airpoints->clear();
			pcl::fromROSMsg(*pointsData, *airpoints);
			
			size_t total_pc_size = airpoints->points.size();
			// if(total_pc_size < 500)  //这一帧的点太少了，就不发送了（好像没啥用？）
			// { return; }
			
			VPointI point, tmppoint;
			for (size_t i = 0; i < total_pc_size; i++)
			{
				if(0) {
					point.x = airpoints->points[i].z;  //注意，这里带着坐标轴转换
					point.y = airpoints->points[i].x;
					point.z = airpoints->points[i].y;
				}
				else {
					point.x = airpoints->points[i].x;  //注意，这里带着坐标轴转换
					point.y = airpoints->points[i].y;
					point.z = airpoints->points[i].z;
				}
				point.intensity = airpoints->points[i].intensity;  // //反射强度修改
				
				//距离限制，滤掉近的点
				if(((point.x-current_x)*(point.x-current_x) + (point.y-current_y)*(point.y-current_y) + (point.z-current_z)*(point.z-current_z))  < PointFilterDistance)
				{ continue; }

				//稀疏点云，跳点
				if(scannerState == MAPPING && pmonitor->m_mapping_para.is_points_sparse
				||scannerState == RELOOPING && pmonitor->m_reloop_para.is_points_sparse
				||scannerState == REMAPPING && pmonitor->m_remap_para.is_points_sparse
				||scannerState == LOCATING && pmonitor->m_locate_para.is_points_sparse)
					//i++;
					i = i + 10;
					
				//if(scannerState == LOCATING) i = i + 10;
				
				//暂存
				pcBuffer.push_back(point);
			}
			
			//发送
			sendData();
		}

		void pose_repeat(const nav_msgs::msg::Odometry::SharedPtr poseData)
		{
			//cout << "pose recieving!!!" <<endl;
			//============= 先整理出位姿 ======================
			float px,py,pz;			//位置
			double x,y,z,w;				//姿态四元数
			double yaw, pitch, roll; 	//姿态欧拉角：单位弧度
			
			if(0){
				px = poseData->pose.pose.position.z;  //注意，这里带着坐标轴转换
				py = poseData->pose.pose.position.x;
				pz = poseData->pose.pose.position.y;
				x = poseData->pose.pose.orientation.z;  //注意，这里带着转换
				y = poseData->pose.pose.orientation.x;
				z = poseData->pose.pose.orientation.y;
				w = poseData->pose.pose.orientation.w;
			}
			else{
				px = poseData->pose.pose.position.x;  //注意，这里带着坐标轴转换
				py = poseData->pose.pose.position.y;
				pz = poseData->pose.pose.position.z;
				x = poseData->pose.pose.orientation.x;  //注意，这里带着转换
				y = poseData->pose.pose.orientation.y;
				z = poseData->pose.pose.orientation.z;
				w = poseData->pose.pose.orientation.w;
			}
				
			tf2::Quaternion quat(x, y, z, w);
			tf2::Matrix3x3 mat(quat);
			mat.getRPY(roll, pitch, yaw);
				
			//暂存一下当前位置，过滤激光点使用
			current_x = px;
			current_y = py; 
			current_z = pz;
			
			VPoseStamped tempPose;
			rclcpp::Time timestamp = poseData->header.stamp;
			tempPose.timestamp = timestamp.seconds();
			tempPose.x = px;
			tempPose.y = py;
			tempPose.z = pz;
			tempPose.i = x;
			tempPose.j = y;
			tempPose.k = z;
			tempPose.w = w;
			tempPose.yaw = yaw * 180.0 / 3.1415926;
			tempPose.pitch = pitch * 180.0 / 3.1415926;
			tempPose.roll = roll * 180.0 / 3.1415926;

			posBuffer.clear();
			posBuffer.push_back(tempPose);
			
			//发送
			sendData();
		}


		//运行shell命令
		// int run_shell(const string& cmd)
		// {
		// 	return std::system(cmd.c_str());
		// }

		int run_shell(const std::string& cmd) {
			std::string wrapped_cmd = "bash  -c \"" + cmd + "\"";
			return std::system(wrapped_cmd.c_str());
		}

		unsigned int exists_test(const std::string& name) {
			struct stat buffer;
			int res = stat(name.c_str(), &buffer);
			if (res == 0) {
				return buffer.st_size;
			} else {
				return 0;
			}
		}
		template<typename T>
		std::shared_ptr<rclcpp::SerializedMessage> serialize_msg(std::shared_ptr<T> msg){ // 将话题序列化，用于保存到bag包
			rclcpp::Serialization<T> serialization;
			std::shared_ptr<rclcpp::SerializedMessage> serialized_msg(new rclcpp::SerializedMessage);
			serialization.serialize_message(msg.get(), serialized_msg.get());
			return serialized_msg;
		}
		void gpsCallBack(const sensor_msgs::msg::NavSatFix::SharedPtr msg){
			if(!isRecordPose_) return;
			std::lock_guard<std::mutex> lock(writeMtx_);
			rclcpp::Time time_stamp = msg->header.stamp;
			auto serialized_msg = serialize_msg<sensor_msgs::msg::NavSatFix>(msg);
			bagWriter_->write(serialized_msg, "/gps/fix", "sensor_msgs/msg/NavSatFix", time_stamp);
		}
		void bodyCloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
			if(!isRecordMap_) return; // 没有收到保存点云的请求，返回
			std::lock_guard<std::mutex> lock(writeMtx_);
			rclcpp::Time time_stamp = msg->header.stamp;
			auto serialized_msg = serialize_msg<sensor_msgs::msg::PointCloud2>(msg);
			bagWriter_->write(serialized_msg, "/out/cld/body_ugv", "sensor_msgs/msg/PointCloud2", time_stamp); // 写入bag包
		}
		void MapCloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
			if(!isRecordMap_) return; // 没有收到保存点云的请求，返回
			std::lock_guard<std::mutex> lock(writeMtx_);
			rclcpp::Time time_stamp = msg->header.stamp;
			auto serialized_msg = serialize_msg<sensor_msgs::msg::PointCloud2>(msg);
			bagWriter_->write(serialized_msg, "/out/cld/map_ugv", "sensor_msgs/msg/PointCloud2", time_stamp); // 写入bag包
		}
		void mapping_pc_callback(const sensor_msgs::msg::PointCloud2::SharedPtr pointsData)
		{
			if(!is_send_data || scannerState == WAITING) return;
			if(is_send_pc)
			{
				point_repeat(pointsData);
				//if(scannerState == RELOOPING)
					//loop_is_finish = true;
				if(scannerState == RELOOPING)
					loopCnt++;
			}
			if(!isRecordMap_) return; // 没有收到保存点云的请求，返回
			std::lock_guard<std::mutex> lock(writeMtx_);
			rclcpp::Time time_stamp = pointsData->header.stamp;
			auto serialized_msg = serialize_msg<sensor_msgs::msg::PointCloud2>(pointsData);
			// if(scannerState == RELOOPING)
			// 	bagWriter_->write(serialized_msg, "/loop/cld/world", "sensor_msgs/msg/PointCloud2", time_stamp); // 写入bag	
			// else
				bagWriter_->write(serialized_msg, "/out/cld/world_ugv", "sensor_msgs/msg/PointCloud2", time_stamp);
			if(scannerState == MAPPING){
				auto serialized_msg_2 = serialize_msg<sensor_msgs::msg::PointCloud2>(pointsData);
				bagWriter_2_->write(serialized_msg_2, "/out/cld/world_ugv", "sensor_msgs/msg/PointCloud2", time_stamp);
			}
		}
		void mapping_pose_callback(const nav_msgs::msg::Odometry::SharedPtr poseData)
		{
			ugv_position.x() = poseData->pose.pose.position.x;
			ugv_position.y() = poseData->pose.pose.position.y;
			ugv_position.z() = poseData->pose.pose.position.z;
			ugv_orientation.x() = poseData->pose.pose.orientation.x;
			ugv_orientation.y() = poseData->pose.pose.orientation.y;
			ugv_orientation.z() = poseData->pose.pose.orientation.z;
			ugv_orientation.w() = poseData->pose.pose.orientation.w;
			if(!is_send_data || scannerState == WAITING) return;
			if(is_send_pos)
			{
				sendWorkStatus(); //先发送个当前状态参数
				pose_repeat(poseData);	
				// if(scannerState == RELOOPING)
				// 	loopCnt++;
			}

			if(!isRecordPose_) return; // 如果没有收到保存位姿的请求，返回
			std::lock_guard<std::mutex> lock(writeMtx_);
			rclcpp::Time time_stamp = poseData->header.stamp;
			auto serialized_msg = serialize_msg<nav_msgs::msg::Odometry>(poseData);
			// if(scannerState == RELOOPING)
			// 	bagWriter_->write(serialized_msg, "/loop/odom", "nav_msgs/msg/Odometry", time_stamp); // 写入bag包
			// else
				bagWriter_->write(serialized_msg, /*"/out/odom"*/"/out_ugv", "nav_msgs/msg/Odometry", time_stamp);
			if(scannerState == MAPPING){
				auto serialized_msg_2 = serialize_msg<nav_msgs::msg::Odometry>(poseData);
				bagWriter_2_->write(serialized_msg_2, /*"/out/odom"*/"/out_ugv", "nav_msgs/msg/Odometry", time_stamp);
			}

			if(poseComeNum_ >= 0){
				poseComeNum_++;
			}
		}

		bool ModifyConfig(const std::string &filePath, const std::unordered_map<string, string> &params,ScannerState scannerState,SLAM_Algo SlamAlgo){
			if(!exists_test(filePath))
			return false;

			std::ofstream fout;
			YAML::Node node;
			try{
				node = YAML::LoadFile(filePath);
				fout.open(filePath);
			}
			catch(const YAML::Exception& e)
			{
				std::cerr << e.what() << '\n';
				return false;
			}
			RCLCPP_INFO_STREAM(get_logger(), "\033[33m" << "准备修改参数!\033[0m");

			string node_name = "/**"; // 如果修改的是定位和的参数文件
			if(SlamAlgo == roaf3d)
				node_name = "/odom_li";
			if(scannerState == RELOOPING){
				node_name = "/loop_closure_node"; // 如果要修改闭环的参数文件
			}
			cout << "node_name: " << node_name <<endl;
			auto iter = node[node_name]["ros__parameters"]; // 默认修改重定位的参数文件
			for(auto it = params.begin(); it != params.end(); it++){
				string key = it->first;
				if(iter["common"][key]){ // 如果yaml文件中存在这个键值, 这个地方用来改先验地图的路径
					cout << key << "修改前： "<< iter["common"][key] << "修改后： "<< it->second << endl;
					iter["common"][key] = it->second;
				}else if(iter["odoba"][key]){
					if(key == "update_local_map_en"){
						cout << key << "修改前： "<< iter["common"][key] << "修改后： "<< it->second << endl;
						iter["odoba"][key] = it->second;  //edit
					}else{
						float value = std::stod(it->second);
						cout << key << "修改前： "<< iter["odoba"][key] << "修改后： "<< value <<endl;
						iter["odoba"][key] = value;
					}
				}else if(iter["preprocess"][key]){ // 这个地方用于改盲区
					if(key == "dynamic_downsample_num")
					{
						cout << key << "修改前： "<< iter["common"][key] << "修改后： "<< it->second << endl;
						iter["preprocess"][key] = it->second;
					}
					else
					{
						double value = std::stod(it->second);
						cout << key << "修改前： "<< iter["preprocess"][key] << "修改后： "<< value <<endl;
						iter["preprocess"][key] = value;
					}
				}else if(iter["lidar_processor"][key]){
					double value = std::stod(it->second);
					cout << key << "修改前： "<< iter["lidar_processor"][key] << "修改后： "<< value <<endl;
					iter["lidar_processor"][key] = value;
				}
			}
			fout << node; // 将所有参数写回yaml文件，但是会丢失注释
			fout.close();

			if (scannerState == MAPPING) { // 进入扫描模式
				// 文件路径
				std::string filePath = "/home/khadas/roaf3d_ws_loop/src/camera/config/config.yaml";

				// 检查文件是否存在
				struct stat buffer;
				bool fileExists = (stat(filePath.c_str(), &buffer) == 0);

				YAML::Node config;

				// 加载 YAML 文件（如果文件存在）
				if (fileExists) {
					try {
						config = YAML::LoadFile(filePath);
					} catch (const YAML::Exception& e) {
						std::cerr << "Failed to load config.yaml: " << e.what() << std::endl;
						return false;
					}
				} else {
					// 文件不存在，创建一个新的 YAML 节点
					config = YAML::Node();
					std::cout << "File not found. Creating a new file: " << filePath << std::endl;
				}

				// 修改或新增参数
				std::string priorFileName = pmonitor->priorfilename;
				config["priorfilename"] = priorFileName;

				// 保存到文件
				try {
					std::ofstream fout;
					fout.open(filePath);
					fout << config; // 写入 YAML 文件
					fout.close();
					std::cout << "Saved priorfilename to " << filePath << ": " << priorFileName << std::endl;
				} catch (const std::exception& e) {
					std::cerr << "Failed to write config.yaml: " << e.what() << std::endl;
					return false;
				}
			}
			
			// 修改tracking的log和bag的配置文件以更新保存位置
			std::string tracking_filePath = "/home/khadas/roaf3d_ws_loop/src/ugv_tracking/config/config.yaml";
			// 检查文件是否存在
			struct stat buffer;
			bool fileExists = (stat(tracking_filePath.c_str(), &buffer) == 0);
			YAML::Node config;

			// 加载 YAML 文件（如果文件存在）
			if (fileExists) {
				try {
					config = YAML::LoadFile(tracking_filePath);
				} catch (const YAML::Exception& e) {
					std::cerr << "Failed to load tracking config.yaml: " << e.what() << std::endl;
					return false;
				}
			} else {
				config = YAML::Node();				// 文件不存在，创建一个新的 YAML 节点
				std::cout << "Tracking config.yaml not found. Creating a new file: " << tracking_filePath << std::endl;
			}
			// 修改或新增参数
			std::string priorFileName = pmonitor->priorfilename;
			config["priorfilename"] = priorFileName;
			// 保存到文件
			try {
				std::ofstream fout;
				fout.open(tracking_filePath);
				fout << config; // 写入 YAML 文件
				fout.close();
				std::cout << "Saved priorfilename to " << tracking_filePath << ": " << priorFileName << std::endl;
			} catch (const std::exception& e) {
				std::cerr << "Failed to write config.yaml: " << e.what() << std::endl;
				return false;
			}
			return true;
		}

		void controlMotor(){
			if(flagMotor_ == 3){ // 使用killMotor_变量控制电机的启停
				if(killMotor_ == true)
				{
					m_motor->stop();
					m_motor->closePort();
					flagMotor_ = 1;  //再尝试打开
					return;
				}

				mAngle_ = m_motor->getCurrentAngle();
				if(mAngle_ > -1.0)
				{
					mAngle_ = (mAngle_ + angleBias_) > 360 ? (mAngle_ + angleBias_ - 360) : (mAngle_ + angleBias_);
					msgJointstate_.header.frame_id = "motor";
					msgJointstate_.header.stamp = this->get_clock()->now();
					msgJointstate_.position[0] = mAngle_;

					pubMotor_->publish(msgJointstate_);
					
					staticNum_++;
					if(staticNum_ == 100){
						flagMotor_ = 2;
					}
				}
				else //motor is off
				{
					m_motor->closePort();
					flagMotor_ = 1;  //再尝试打开
				}
			}
			motorCnt_++;
			if(motorCnt_>200)  //降低些执行频率
			{
				motorCnt_ = 0;
				if(flagMotor_ == 1)
				{
					if(killMotor_ == true){
						return;
					}
					run_shell("sudo chmod 777 /dev/ttyS4");
					if(m_motor->findAndOpenMotorPort_Single(1, 115200)){
						flagMotor_ = 2;
					}
				}
				else if(flagMotor_ == 2 && poseComeNum_ > 100)
				{
					std::cout << "\033[32m" << "建图初始化完成，即将开始转动激光雷达！\033[0m" << std::endl;
					if(staticNum_ < 100){
						if(m_motor->rotate(0.0))
							flagMotor_ = 3;
					}else{
						if(m_motor->rotate(currVel_))
							flagMotor_ = 3;
					}
				}
			}
		}
		void updateLaunchFile(bool new_tracking_mode, bool new_uav_ugv_mode) {
			// 1. 读取原始 launch.py 文件
			std::ifstream original_file("/home/khadas/roaf3d_ws_loop/src/ugv_tracking/launch/ugv_tracking.launch.py");
			std::string content((std::istreambuf_iterator<char>(original_file)), 
						std::istreambuf_iterator<char>());
			// 2. 替换参数
			std::string tracking_str = "'uav_ugv_mode': " + std::string(new_uav_ugv_mode ? "True" : "False");
			std::string ugv_str = "'use_fast_planner': " + std::string(new_tracking_mode ? "True" : "False");
			// 查找时要完全匹配Python文件中的写法（包括空格）
			size_t tracking_pos = content.find("'uav_ugv_mode': False");  // 20字符
			if (tracking_pos != std::string::npos) {
				content.replace(tracking_pos, 21, tracking_str);  // 替换20字符
			}
			size_t ugv_pos = content.find("'use_fast_planner': True");  // 22字符 
			if (ugv_pos != std::string::npos) {
				content.replace(ugv_pos, 24, ugv_str);  // 替换22字符
			}
			// 3. 写入临时 launch 文件
			std::ofstream temp_file("/home/khadas/roaf3d_ws_loop/src/ugv_tracking/launch/ugv_tracking_server.launch.py");
			temp_file << content;
			temp_file.close();
		}
		void run()
		{//cout <<"1111111"<<endl;
			unsigned int tmpSize;
			//int a = pmonitor->Accept();
			//cout <<"a_out = " << a << endl;
			switch(pmonitor->Accept())
			{//cout << "a_in = " << a <<endl;
				//===============================================================
				case 2: //客户端来了say hello
				{
					isClientReady = true;
					// [修复点1]：客户端刚连上时，必须立刻查一次磁盘，不能等1分钟定时器！
					struct statvfs stat;
					if (statvfs("/", &stat) == 0 && stat.f_blocks > 0) {
						disk_avail_percent_ = ((double)stat.f_bavail / (double)stat.f_blocks) * 100.0;
					}
					
					// 此时计算出的 disk_avail_percent_ 应当是 25 左右，直接发给 Qt
					sendPromptWithPara(43, (uint32_t)disk_avail_percent_);
					break;
				}
				//===============================================================
				case 3:  //开始扫描!
				{
					is_send_data = true;
					is_send_pos = true;  //轨迹始终都传吧
					is_send_pc = pmonitor->m_mapping_para.is_pp_back;
					scannerState = MAPPING;  //调整状态为MAPPING
					sendPrompt(1); //心跳包-先发送一个
					cout<<"scannerState is :"<< scannerState << endl;
					
					run_shell(basePath_ + "kill.sh"); // 先关闭下之前可能没有正常关闭的节点  //edit
					run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
					std::unordered_map<string, string> params;
					string configPath;
					if(SlamAlgo == point_lio)
					{
						configPath = basePath_ + "src/Point-LIO-ros2/config/server.yaml";  //edit
						// params["lid_topic"] = "/livox/lidar";
						// params["imu_topic"] = "/livox/imu";
					}
					else if(SlamAlgo == roaf3d)
					{
						configPath = basePath_ + "src/roaf3d/cfg_private/mid360/outdoor.yaml";  //edit
					}
					cout << "SlamAlgo: " << SlamAlgo<< " basePath_: " << basePath_<< " configPath: " << configPath << endl;
					params["prior_map_pcd_path"] = "";
					params["prior_map_bag_path"] = ""; // SLAM和重定位共用一套算法，当prior_map_bag_path为空时，执行SLAM，否则执行重定位
					params["prior_map_topic"] = ""; // 同上
					params["update_local_map_en"] = "true"; 
					cout << "mapping-manner = " << pmonitor->m_mapping_para.mapping_manner << endl;
					cout << "is_pp_back = " << pmonitor->m_mapping_para.is_pp_back << endl;
					cout << "is_points_sparse = " << pmonitor->m_mapping_para.is_points_sparse << endl;
					cout << "is_save_pp_device = " << pmonitor->m_mapping_para.is_save_pp_device << endl;
					cout << "is_save_navi_device = " << pmonitor->m_mapping_para.is_save_navi_device << endl;
					for(int i=0;i<16;i++)
					{
						std::cout << "flags["<<i<<"] = " << pmonitor->m_mapping_para.flags[i] << std::endl;  
					}
					updateLaunchFile(pmonitor->m_mapping_para.flags[0]==1,pmonitor->m_mapping_para.flags[1]==1);
					if(pmonitor->m_mapping_para.mapping_manner == 1) // 室内 空
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
						params["down_sample_filter_size_map"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "false"; // 单飞机 不需要使用地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室内盲区1.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						std::cout << "\033[32m" << "已收到室内环境中的空中建图请求！任务执行中......\033[0m" << std::endl;
					}
					if(pmonitor->m_mapping_para.mapping_manner == 2) // 室外 空
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.5);
						params["down_sample_filter_size_map"] = std::to_string(0.5); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "false"; // 单飞机 不需要使用地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室外盲区4.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						std::cout << "\033[32m" << "已收到室外环境中的空中建图请求！任务执行中......\033[0m" << std::endl;
					}
					if(pmonitor->m_mapping_para.mapping_manner == 3) // 室内 空地
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
						params["down_sample_filter_size_map"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "true"; // 空地 需要地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室内盲区1.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						std::cout << "\033[32m" << "已收到室内环境中的空地建图请求！任务执行中......\033[0m" << std::endl;
					}
					if(pmonitor->m_mapping_para.mapping_manner == 4) // 室外 空地
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.5);
						params["down_sample_filter_size_map"] = std::to_string(0.5); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "true"; // 空地 需要地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室外盲区4.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						std::cout << "\033[32m" << "已收到室外环境中的空地建图请求！任务执行中......\033[0m" << std::endl;
					}
					if(pmonitor->m_mapping_para.mapping_manner == 5) // 室外 空地
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.5);
						params["down_sample_filter_size_map"] = std::to_string(0.5); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "true"; //  空地 需要地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室外盲区4.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						std::cout << "\033[32m" << "已收到室外环境中的空地建图5请求！任务执行中......\033[0m" << std::endl;
					}
					


					// if(pmonitor->m_mapping_para.mapping_manner >= 3) // 这里修改室内和室外环境下的一些有区别的参数		2025/4/2 这部分是之前的 
					// {	
					// 	params["down_sample_filter_size_surf"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
					// 	params["down_sample_filter_size_map"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
					// 	params["blind"] = std::to_string(0.11); // 室内盲区1.0m  //edit
					// 	params["closest_distance"] = std::to_string(0.11);
					// 	std::cout << "\033[32m" << "已收到室内环境中的建图请求！任务执行中......\033[0m" << std::endl;
					// }else{
					// 	params["down_sample_filter_size_surf"] = std::to_string(0.5);
					// 	params["down_sample_filter_size_map"] = std::to_string(0.5); // 降采样，室内 0.1，室外 0.5
					// 	params["blind"] = std::to_string(0.11); // 室外盲区4.0m  //edit
					// 	params["closest_distance"] = std::to_string(0.11);
					// 	std::cout << "\033[32m" << "已收到室外环境中的建图请求！任务执行中......\033[0m" << std::endl;
					// }


					bool isSuccess = ModifyConfig(configPath,params,scannerState,SlamAlgo); // 修改config文件
					sendPrompt(1);
					if(isSuccess){
						run_shell(basePath_ + "run-mapping_" + SLAM_AlgoToString(SlamAlgo) + ".sh");
					}else{
						std::cout << "\033[31m" << "建图相关参数修改失败！\033[0m" << std::endl;
						return;
					}
					poseComeNum_ = 0;
					killMotor_ = false;
					bagWriter_.reset(new rosbag2_cpp::Writer);
					bagWriter_2_.reset(new rosbag2_cpp::Writer);

					// 如果客户端发来请求需要保存位姿和点云
					cout<<"is_pp_back: "<<pmonitor->m_mapping_para.is_pp_back<< " is_save_pp_device: "<<pmonitor->m_mapping_para.is_save_pp_device<<" is_save_raw_device: "<<pmonitor->m_mapping_para.is_save_raw_device<<" is_save_navi_device: "<<pmonitor->m_mapping_para.is_save_navi_device<<endl;
					if(pmonitor->m_mapping_para.is_save_pp_device || pmonitor->m_mapping_para.is_save_navi_device){
						string mapSavePath = bagSavePath_ +  pmonitor->priorfilename;  //edit
						string mapSavePath_2 = bagSavePath_ +  pmonitor->priorfilename + "-processed";
						std::cout << "\033[32m" << "建图結果1即将保存在：" << mapSavePath << " \033[0m" << std::endl;
						std::cout << "\033[32m" << "建图結果2即将保存在：" << mapSavePath_2 << " \033[0m" << std::endl;  //edit
						try{
							bagWriter_->open(mapSavePath); // 创建bag包并打开准备写入
							bagWriter_2_->open(mapSavePath_2); // 创建bag包并打开准备写入  //edit
						}
						catch(const std::exception& e)
						{
							std::cout << "\033[31m" << "创建bag包失败！\033[0m" << std::endl;
							//run_shell(basePath_ + "roaf3d_ws/kill.sh");
							run_shell(basePath_ + "kill.sh");
							run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
							std::cerr << e.what() << '\n';
							return;
						}
						isRecordMap_ = true;
						isRecordPose_ = true; // 让回调函数开始保存点云和位姿
					}
					break;
				} 
				//===============================================================
				case 5:  //开始闭环再处理
				{		
					is_send_data = true;
					is_send_pos = true;
					is_send_pc = true;
					scannerState = RELOOPING;
					loopCnt = 0;  //正式开始，很重要，为了知道什么时候闭环再处理正式传数据了、正式结束了。
					sendPrompt(1); //心跳包-先发送一个

					string priorMapPath = bagSavePath_ + pmonitor->priorfilename; // 重定位或闭环时选定的先验地图和位姿路径  //edit

					run_shell(basePath_ + "kill.sh"); // 先关闭下之前可能没有正常关闭的节点  //edit
					run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
					bagWriter_.reset(new rosbag2_cpp::Writer);	

					killMotor_ = true; // 没有必要让电机旋转
					std::cout << "\033[32m" << "已收到闭环处理的任务请求！任务编号：" << pmonitor->priorfilename << "\033[0m" << std::endl;
					string configPath = basePath_ + "src/loop_closure_ws/src/loop_closure_node/config/default.yaml";//edit
					std::unordered_map<string, string> params;
					params["isRunOffline"] = "true"; // 离线运行
					params["load_bag_path"] = priorMapPath; // 要加载的bag包的路径
					params["sub_cloud_topic"] = "/out/cld/body"; // 要从bag包中读取的话题名
					//params["sub_odom_topic"] = "/out/odom"; // 同上
					params["sub_odom_topic"] = /*"/out/odom"*/"/mavros/odometry/out"; // 同上  //edit
					params["sub_gps_topic"] = "/gps/fix";
					bool isSuccess = ModifyConfig(configPath,params,scannerState,SlamAlgo); // 修改闭环程序的config中需要加载的bag包路径和话题
					sendPrompt(1);
					if(isSuccess){
						run_shell(basePath_ + "run-remap.sh");  //edit
					}else{
						std::cout << "\033[31m" << "闭环相关参数修改失败！\033[0m" << std::endl;
						return;
					}
					poseComeNum_ = 0;
					sendPrompt(1);
					std::this_thread::sleep_for(std::chrono::seconds(2)); // 睡眠5s，让闭环算法先跑起来，一次性加载完需要的点云和位姿数据
					sendPrompt(1); //心跳包
					std::this_thread::sleep_for(std::chrono::seconds(3));

					// 首先将上一次的闭环处理后的结果删掉（如果有的话）
					run_shell("rm -rf " + priorMapPath + "-processed");
					try{
						bagWriter_->open(priorMapPath + "-processed"); // 然后重新录制一个新的包
					}
					catch(const std::exception& e)
					{
						std::cout << "\033[31m" << "创建bag包失败！\033[0m" << std::endl;
						//run_shell(basePath_ + "roaf3d_ws/kill.sh");
						run_shell(basePath_ + "kill.sh");
						run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
						std::cerr << e.what() << '\n';
						return;
					}
					isRecordMap_ = true; // 打开包后，让回调函数开始保存
					isRecordPose_ = true;
					break;
				}
				//===============================================================
				case 4:  //开始重定位（机器人重定位）
				{			
					is_send_data = true;
					is_send_pos = true;
					is_send_pc = pmonitor->m_locate_para.is_pp_back;
					scannerState = LOCATING;
					sendPrompt(1); //心跳包-先发送一个
					cout << "开始运行机器人重定位！" << endl;

					string priorMapPath = bagSavePath_ + pmonitor->priorfilename; // 重定位或闭环时选定的先验地图和位姿路径  //edit
					//priorMapPath = exists_test(priorMapPath + "-processed") ? priorMapPath + "-processed" : priorMapPath;

					run_shell(basePath_ + "kill.sh"); // 先关闭下之前可能没有正常关闭的节点  //edit
					run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
					bagWriter_.reset(new rosbag2_cpp::Writer);	

					killMotor_ = false; // 重定位的话需要让电机正常工作，闭环就不需要了  //edit
					std::unordered_map<string, string> params; //用于和重定位算法相关参数一一映射
					string configPath;
					if(SlamAlgo == point_lio)
					{
						configPath = basePath_ + "src/Point-LIO-ros2/config/server.yaml";  //edit
						// params["lid_topic"] = "/livox/lidar";
						// params["imu_topic"] = "/livox/imu";
					}
					else if(SlamAlgo == roaf3d)
					{
						configPath = basePath_ + "src/roaf3d/cfg_private/mid360/outdoor.yaml";  //edit
					}
					params["prior_map_bag_path"] = priorMapPath + "-processed"; // 选择的先验地图是闭环处理后的
					params["prior_map_topic"] = "/out/cld/world_ugv";
					if(pmonitor->m_locate_para.flags[0] == 0){
						params["update_local_map_en"] = "false"; // edit
					}else{
						params["update_local_map_en"] = "true"; // edit
					}
					cout << "relocaiton-manner = " << pmonitor->m_locate_para.mapping_manner << endl;
					cout << "is_points_sparse = " << pmonitor->m_locate_para.is_points_sparse << endl;
					cout << "flags0 = " << pmonitor->m_locate_para.flags[0] << endl;
					cout << "update_local_map_en = " << params["update_local_map_en"] << endl;
					for(int i=0;i<16;i++)
					{
						std::cout << "flags["<<i<<"] = " << pmonitor->m_locate_para.flags[i] << std::endl;  
					}
					updateLaunchFile(pmonitor->m_locate_para.flags[0]==1,pmonitor->m_locate_para.flags[1]==1);
					if(pmonitor->m_locate_para.mapping_manner == 1 || pmonitor->m_locate_para.mapping_manner == 3 || pmonitor->m_locate_para.mapping_manner == 5) // 室内 空
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
						params["down_sample_filter_size_map"] = std::to_string(0.1); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "false"; // 单飞机 不需要使用地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室内盲区1.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						params["down_sample_filter_size_pri_map"] = std::to_string(0.5);
						std::cout << "\033[32m" << "已收到室内重定位的任务请求！任务编号：" << pmonitor->priorfilename << "\033[0m" << std::endl;
					}
					if(pmonitor->m_locate_para.mapping_manner == 2 || pmonitor->m_locate_para.mapping_manner == 4) // 室外 空
					{	
						params["down_sample_filter_size_surf"] = std::to_string(0.5);
						params["down_sample_filter_size_map"] = std::to_string(0.5); // 降采样，室内 0.1，室外 0.5
						params["use_ugv_map"] = "false"; // 单飞机 不需要使用地面地图
						params["dynamic_downsample_num"] = "2500.0"; 
						params["blind"] = std::to_string(0.4); // 室外盲区4.0m  //edit
						params["closest_distance"] = std::to_string(0.11);
						params["down_sample_filter_size_pri_map"] = std::to_string(1.2);
						std::cout << "\033[32m" << "已收到室外重定位的任务请求！任务编号：" << pmonitor->priorfilename << "\033[0m" << std::endl;
					}
					bool isSuccess = ModifyConfig(configPath,params,scannerState,SlamAlgo); // 修改重定位算法的config文件，重新设置需要加载的先验地图路径
					sendPrompt(1);
					if(isSuccess){
						//run_shell(basePath_ + "roaf3d_ws/run-lidar.sh"); // 开启激光驱动
						run_shell(basePath_ + "run-relocalization_" + SLAM_AlgoToString(SlamAlgo) + ".sh" + " " + priorMapPath + "-processed"); // 开启算法
					}else{
						std::cout << "\033[31m" << "重定位相关参数修改失败！\033[0m" << std::endl;
						return;
					}
					poseComeNum_ = 0;
					sendPrompt(1);
					std::this_thread::sleep_for(std::chrono::seconds(2)); // 睡眠3s，让重定位算法先跑起来，加载完先验地图
					sendPrompt(1);
					std::this_thread::sleep_for(std::chrono::seconds(2));

					/* 	
					首先删除建图时录制的bag包，将重定位的建图结果覆盖到第一次建图的包里。重定位的先验地图来自于闭环处理后的结果，
					覆盖第一次建图的结果不会有影响，可以无限次对同一个场景运行重定位，需不需要对重定位的结果闭环处理，由操作者决定，
					推荐当重定位的地图覆盖范围和第一次建图的范围相近或更大时，进行闭环处理，从而更换下一次重定位的先验地图 
						*/
					run_shell("rm -rf " + priorMapPath);
					
					try{
						bagWriter_->open(priorMapPath); // 然后重新录制一个同样名字的包，只是此时包的内容来自于重定位
					}
					catch(const std::exception& e)
					{
						std::cout << "\033[31m" << "创建bag包失败！\033[0m" << std::endl;
						//run_shell(basePath_ + "roaf3d_ws/kill.sh");
						run_shell(basePath_ + "kill.sh");
						run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
						std::cerr << e.what() << '\n';
						return;
					}
					
					isRecordMap_ = true; // 打开包后，让回调函数开始保存
					isRecordPose_ = true;
					break;
				}
				//===============================================================
				case 6:  //开始离线模拟扫描 （暂时用不上）
				{			
					// std::string _name = "/home/robot/loam_ws/offline/" + pmonitor->priorfilename + ".bag";
					// if(!exists_test(_name, tmpSize)) //不存在这个文件
					// {
					// 	sendPrompt(23); //提示客户端，没有此remap位文件
					// 	break;
					// }
					
					// is_send_data = true;
					// is_send_pos = true;
					// is_send_pc = true;
					// scannerState = REMAPPING;
					// sendPrompt(1); //心跳包-先发送一个
					
					// //pmonitor->priorfilename;
					// //run_shell("/home/robot/loam_ws/run-relocalization.sh");
					// //时间id传过去
					// //............
					// cout << "开始运行Re MAP！" << endl;
					break;
				}
				//===============================================================
				case 7:  //一键恢复（删除文件）
				{	
					run_shell("sudo rm -rf " + bagSavePath_ + "*");
					cout << "已经删除文件...." << endl;
					sendPrompt(13); //删除了，给个反馈
					break;
				}
				//===============================================================
				case 10:  //结束（不管是什么任务），kill
				{
					//结束扫描
					if(scannerState == MAPPING) 
					{
						std::cout << "\033[33m" << "已收到建图终止请求！任务已结束！\033[0m" << std::endl;				
					}
					//结束闭环再处理
					else if(scannerState == RELOOPING)
					{
						std::cout << "\033[32m" << "已收到断开闭环处理 的请求，任务结束！\033[0m" << std::endl;
					}
					//结束机器人重定位
					else if(scannerState == LOCATING)
					{
						std::cout << "\033[32m" << "已收到断开重定位的请求，任务结束！\033[0m" << std::endl;
					}
					//结束离线模拟扫描（离线模拟的也暂时不用）
					else if(scannerState == REMAPPING)
					{}
					
					//kill脚本，重设变量
					run_shell(basePath_ + "kill.sh");
					run_shell("kill -9  $(ps -ef | grep loop_closure_node | awk '{print $2}')"); // 脚本里回环的节点杀不掉，单独杀一下
					bagWriter_->close();
					bagWriter_2_->close();
					is_send_data = false;
					is_send_pos = false;
					is_send_pc = false;
					isRecordMap_ = false;
					isRecordPose_ = false;
					poseComeNum_ = -1;
					killMotor_ = true;

					startfilterC = 0;  //edit
					scannerState = WAITING;
					
					loopCnt = -1;
					loop_is_finish = false;
					sendPrompt(1); //心跳包-先发送一个
					cout << "结束任务！！" << endl;
					break;
				}
				case 11:
				{
					//发送一个ros消息，通知另一个节点记录一个航点，具体可见示例代码
					auto msg = std_msgs::msg::Bool();
					msg.data = true;  // 让车的控制节点采集一个目标点
					waypoint_publisher_->publish(msg);
					//解析航点，由av_msgs::msg::Odometry 转换为 VPoseStamped ***********
					float px,py,pz;			//位置
					double x,y,z,w;				//姿态四元数
					double yaw, pitch, roll; 	//姿态欧拉角：单位弧度
					
					px = ugv_position.x();
					py = ugv_position.y();
					pz = ugv_position.z();
					x = ugv_orientation.x();  
					y = ugv_orientation.y();
					z = ugv_orientation.z();
					w = ugv_orientation.w();
						
					tf2::Quaternion quat(x, y, z, w);
					tf2::Matrix3x3 mat(quat);
					mat.getRPY(roll, pitch, yaw);
					
					VPoseStamped tempPose;
					rclcpp::Clock ros_clock;
					rclcpp::Time timestamp = ros_clock.now();
					tempPose.timestamp = timestamp.seconds();
					tempPose.x = px;
					tempPose.y = py;
					tempPose.z = pz;
					tempPose.i = x;
					tempPose.j = y;
					tempPose.k = z;
					tempPose.w = w;
					tempPose.yaw = yaw * 180.0 / 3.1415926;
					tempPose.pitch = pitch * 180.0 / 3.1415926;
					tempPose.roll = roll * 180.0 / 3.1415926;

					//整理为buffer发送过去
					DataMsg pack;
					strcpy(pack.packHead, "\xff\xcc\x33\x44\x2d\x42\x4f");
					pack.packHead[7] = '\0';
					pack.devID = 200108010;
					pack.stateFlag = scannerState;
					pack.flags = 0;
					pack.contents_flag = 44;  //很关键，航点的flag是44
					pack.dataLength1 = 1;
					pack.dataLength2 = 0;
					uint16_t packLength = sizeof(pack);
			
					uint16_t poseDataLength = sizeof(VPoseStamped);
					char* buf = pdataBuffer;
					memcpy(buf, (char*)&pack, packLength);
					buf += packLength;
					memcpy(buf, (char*)&tempPose, poseDataLength);
					buf += poseDataLength;

					pmonitor->sendData(pdataBuffer, buf-pdataBuffer);

					break;
				}
				

				case 12:
                {
                        auto msg = std_msgs::msg::UInt8();
                        msg.data = 1;
                        ugv_mode_publisher_->publish(msg);
                        std::cout << "12 ##记录航点## 切换机器人端模式！！ 已发布 /ugv/mode 消息，data = 1" << std::endl;
                        break;
                }
				case 13:
				{
                        auto msg = std_msgs::msg::UInt8();
                        msg.data = 0;
                        ugv_mode_publisher_->publish(msg);
                        std::cout << "13 ##自主巡点## 切换机器人端模式！！ 已发布 /ugv/mode 消息，data = 0" << std::endl;
                        break;
				}
				
				//===============================================================
				default:
				{
					if(isClientReady)
					{
						sendPrompt(1); //心跳包
						sendWorkStatus(); //先发送个当前状态参数

						disk_check_cnt_++;
						if(disk_check_cnt_ >= 3600) 
						{
							// [修复点2]：1分钟定时刷新时，同样使用安全的原生 API
							struct statvfs stat;
							if (statvfs("/", &stat) == 0 && stat.f_blocks > 0) {
								disk_avail_percent_ = ((double)stat.f_bavail / (double)stat.f_blocks) * 100.0;
								
								// [新增]：只要检测到磁盘剩余空间小于20%才发送
								if (disk_avail_percent_ < 20.0) {
									sendPromptWithPara(43, (uint32_t)disk_avail_percent_);
								}
							}
							disk_check_cnt_ = 0; // 重置检查计数器
						}
					}
					break;	
				}
				//===============================================================
			}
					
			//其它一些处理：
			//查看闭环再处理是否结束了，并通知界面
			if(scannerState == RELOOPING && loop_is_finish)
			{
				sendPrompt(29); //一直在这提示界面，闭环再处理已经结束了
				if(loopCnt>0) //已经来过数据了
				{
					sendPrompt(30); //闭环再处理已经传递过数据了
					
					if(loopCnt == lastloopCnt)
						numOfNoChangeForloop++;
					else numOfNoChangeForloop = 0;
					lastloopCnt = loopCnt;
					
					if(numOfNoChangeForloop > 200) //好长时间没再来数据了，则证明结束了
					{
						sendPrompt(29); //一直在这提示界面，闭环再处理已经结束了
					}
				}
				else if(loopCnt == 0)  //还没来数据
				{}
			}
			
			//<motor> 让电机只要上电，就转。
			motorCnt++;
			if(0/*motorCnt>5*/)  //降低些执行频率
			{
				motorCnt = 0;
				if(flag_motor==1)
				{
					run_shell("sudo chmod 777 /dev/ttyUSB*");
					if(m_motor->findAndOpenMotorPort_Single(1, 115200))
						flag_motor = 2;
				}
				else if(flag_motor == 2)
				{
					if(m_motor->rotate(180.0))
						flag_motor = 3;
				}
				else if(flag_motor == 3)
				{
					if(m_motor->getCurrentAngle()<-1.0) //电机掉了
					{
						m_motor->closePort();
						flag_motor = 1;  //再尝试打开
					}
				}
			}
		}
};




int main(int argc,char** argv)
{
	rclcpp::init(argc, argv);
	std::string algo;
	if(argc>1)
	algo = std::string(argv[1]);
	auto node = std::make_shared<server>(algo);
	rclcpp::WallRate rate(60);
	while(rclcpp::ok()){

		rclcpp::spin_some(node);

		node->run();

		//node->controlMotor();  //edit

		rate.sleep();
	}

 	return 0;
}
