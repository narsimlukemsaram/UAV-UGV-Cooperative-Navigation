#ifndef VSOCKET_H_
#define VSOCKET_H_

#include <iostream>
#include <fstream>
#include <vector>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <errno.h>
#include <netdb.h>

#include "vstate.h"
#include "vpoint.h"
#include "vpose.h"
#include "VClientCMD.h"
#include "vfileoperation.h"
using namespace std;

#define BUF_SIZE 128

extern ScannerState scannerState;  //全局变量 

class VSocket{
public:
	VSocket();
	~VSocket();
public:
	int Accept();//接收数据
	void sendData(char*, uint32_t);


	MapPack m_mapping_para;
	LocatePack m_locate_para;
	ReLoopPack m_reloop_para;
	ReMapPack m_remap_para;
	JoystickPack m_joystick_para; // <--- 【新增】用于临时保存解析出的摇杆数据
	
	string current_path;
	string priorfilename;

private:
	int srv_sock;//主soceket
	//int send_sock;//从socket
	sockaddr_in addrClient;
	sockaddr_in addrSrv;
	socklen_t tmplen;
	
	char buffer[1024];
};

#endif
