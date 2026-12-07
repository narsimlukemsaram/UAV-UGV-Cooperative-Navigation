#include "server/VSocket.h"
#include <sys/stat.h>
#include <sys/types.h>

using namespace std;
VSocket::VSocket()
{
	memset(&addrClient, 0, sizeof(addrClient));
	memset(&addrSrv, 0, sizeof(addrSrv));
	tmplen = 0;
	
	addrSrv.sin_family = AF_INET;
	addrSrv.sin_port = htons(20000);
	addrSrv.sin_addr.s_addr = htonl(INADDR_ANY);

	srv_sock = socket(AF_INET, SOCK_DGRAM, 0);
	bind(srv_sock, (sockaddr*)&addrSrv, sizeof(sockaddr_in));
	
}

VSocket::~VSocket()
{
	close(srv_sock);
	//close(send_sock); 
	//delete []buffer;
}

int VSocket::Accept()
{	
	//int retnum = recv(clnt_sock, buffer, sizeof(buffer),MSG_DONTWAIT);
	int retnum = recvfrom(srv_sock, buffer, sizeof(buffer), MSG_DONTWAIT, (sockaddr*)&addrClient, &tmplen);
	//std::cout<<"!"<<retnum<<std::endl;
	if (retnum <= 0)
	{
		return retnum;
	}
	
	CmdPack* readbuf = (CmdPack*)buffer;
	int readint = readbuf->msgLen;
	char* tempPtr = buffer + sizeof(CmdPack);
	int ret = 0;
	
	switch (readbuf->msgType)
	{
		case CMD_HELLO:  //客户端的主动问候消息（目的是建立连接、记录客户端ip）
		{			
			ret = 2;
			break;
		}
		case CMD_STARTALGO:  //开始扫描
		{
			std::cout<<"mapping command comes!"<<std::endl;
			if(WAITING == scannerState)
			{
				MapPack* readbuf2 = (MapPack*)tempPtr;
				
				m_mapping_para.mapping_manner = readbuf2->mapping_manner;
				m_mapping_para.is_pp_back = readbuf2->is_pp_back;
				m_mapping_para.is_points_sparse = readbuf2->is_points_sparse;
				m_mapping_para.is_save_pp_device = readbuf2->is_save_pp_device;
				m_mapping_para.is_save_raw_device = readbuf2->is_save_raw_device;
				m_mapping_para.is_save_navi_device = readbuf2->is_save_navi_device;
				m_mapping_para.res1 = readbuf2->res1;
				m_mapping_para.res2 = readbuf2->res2;
				memcpy(m_mapping_para.flags, readbuf2->flags, sizeof(readbuf2->flags));
				memcpy(m_mapping_para.time, readbuf2->time, sizeof(readbuf2->time));
				memcpy(m_mapping_para.time_folder, readbuf2->time_folder, readbuf2->len_time_folder);
				m_mapping_para.len_time_folder = readbuf2->len_time_folder;
				m_mapping_para.start_timestamp = readbuf2->start_timestamp;
				
				readbuf2->time[19] = '\0';  //2018-05-30-15:23:46
				priorfilename = readbuf2->time;
				//current_path = "/home/robot/loam_ws/data/" + priorfilename;		
				//if(m_mapping_para.is_save_pp_device || m_mapping_para.is_save_raw_device || m_mapping_para.is_save_navi_device)
				//{
				//	int status = mkdir(current_path.c_str(), 0777);
				//}
				ret = 3;
			}
			break;
		}
		case CMD_STARTLOCATION:
		{
			std::cout<<"location command comes!"<<std::endl;
			if(WAITING == scannerState){
				LocatePack* readbuf2 = (LocatePack*)tempPtr;
			
				readbuf2->time[19] = '\0';  //2018-05-30-15:23:46
				priorfilename = readbuf2->time;
				
				memcpy(m_locate_para.flags, readbuf2->flags, sizeof(readbuf2->flags));
				memcpy(m_locate_para.time, readbuf2->time, sizeof(readbuf2->time));
				memcpy(m_locate_para.time_folder, readbuf2->time_folder, readbuf2->len_time_folder);
				m_locate_para.len_time_folder = readbuf2->len_time_folder;
				m_locate_para.start_timestamp = readbuf2->start_timestamp;
				m_locate_para.mapping_manner = readbuf2->mapping_manner;
				m_locate_para.is_pp_back = readbuf2->is_pp_back;
				m_locate_para.is_points_sparse = readbuf2->is_points_sparse;
				m_locate_para.res1 = readbuf2->res1;
				m_locate_para.res2 = readbuf2->res2;
				//m_locate_para.flags[0] = 0;//由于目前版本软件段没有该参数所以赋个默认值0
				cout<<priorfilename<<endl;
				cout<<"重定位开始"<<endl;
				ret = 4;
			}
			break;
		}
		case CMD_STARTRELOOP:
		{
			std::cout<<"Re Loop command comes!"<<std::endl;
			if(WAITING == scannerState){
				ReLoopPack* readbuf2 = (ReLoopPack*)tempPtr;
			
				readbuf2->time[19] = '\0';  //2018-05-30-15:23:46
				priorfilename = readbuf2->time;
				
				memcpy(m_reloop_para.flags, readbuf2->flags, sizeof(readbuf2->flags));
				memcpy(m_reloop_para.time, readbuf2->time, sizeof(readbuf2->time));
				memcpy(m_reloop_para.time_folder, readbuf2->time_folder, readbuf2->len_time_folder);
				m_reloop_para.len_time_folder = readbuf2->len_time_folder;
				m_reloop_para.start_timestamp = readbuf2->start_timestamp;
				m_reloop_para.is_filter_on = readbuf2->is_filter_on;
				m_reloop_para.is_points_sparse = readbuf2->is_points_sparse;
				m_reloop_para.is_delete_file = readbuf2->is_delete_file;
				m_reloop_para.res1 = readbuf2->res1;
				m_reloop_para.res2 = readbuf2->res2;
				
				cout<<priorfilename<<endl;
				cout<<"闭环再处理开始"<<endl;
				ret = 5;
			}
			break;
		}
		case CMD_STARTREMAP:
		{
			std::cout<<"Re Mapping command comes!"<<std::endl;
			if(WAITING == scannerState){
				ReMapPack* readbuf2 = (ReMapPack*)tempPtr;
			
				readbuf2->time[19] = '\0';  //2018-05-30-15:23:46
				priorfilename = readbuf2->time;
				
				memcpy(m_remap_para.flags, readbuf2->flags, sizeof(readbuf2->flags));
				memcpy(m_remap_para.time, readbuf2->time, sizeof(readbuf2->time));
				memcpy(m_remap_para.time_folder, readbuf2->time_folder, readbuf2->len_time_folder);
				m_remap_para.len_time_folder = readbuf2->len_time_folder;
				m_remap_para.start_timestamp = readbuf2->start_timestamp;
				m_remap_para.is_points_sparse = readbuf2->is_points_sparse;
				m_remap_para.is_delete_file = readbuf2->is_delete_file;
				m_remap_para.res1 = readbuf2->res1;
				m_remap_para.res2 = readbuf2->res2;
				
				cout<<priorfilename<<endl;
				cout<<"离线模拟扫描开始"<<endl;
				ret = 6;
			}
			break;
		}
		case CMD_RESET:
		{
			std::cout<<"Reset command comes!"<<std::endl;
			if(WAITING == scannerState){
				ret = 7;
			}
			break;
		}
		case CMD_STOP:
		{
			std::cout<<"stop command comes!"<<std::endl;
			if (WAITING != scannerState)
			{
				ret = 10;
			}
			break;
		}
		case CMD_RECORD_WAYPOINT:
		{
			cout << "record watpoint!" << endl;
			ret = 11;
			break;
		}
		
		//case CMD_CHANGE_ROBOT_STATE:
               // {
                     //   cmdChangeRobotStateCount++;
                      //  if (cmdChangeRobotStateCount == 1) 
                      //  {
                       //         ret = 12;
                       // } 
                       // else if (cmdChangeRobotStateCount == 2) 
                        //{
                             //   ret = 13;
                              //  cmdChangeRobotStateCount = 0; // 计数清零
                      //  }
                           //     break;
               // }

		default:
		{
			cout << "what's this?" << endl;
			ret = 0;
			break;
		}
	}
	return ret;
}

void VSocket::sendData(char* buf, uint32_t len){
	//std::cout<<"send data: "<<addrClient.sin_addr.s_addr<<",   "<<addrClient.sin_port<<std::endl;
	sendto(srv_sock, buf, len, 0, (sockaddr*)&addrClient, sizeof(addrClient));
	//sendto(srv_sock, buf, len, 0, (sockaddr*)&addrClient, tmplen);
}
