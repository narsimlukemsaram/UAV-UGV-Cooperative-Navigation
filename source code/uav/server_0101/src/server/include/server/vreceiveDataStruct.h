#ifndef VRECEIVE_DATA_STRUCT_H
#define VRECEIVE_DATA_STRUCT_H

#include "vpose.h"
#include "vpoint.h"
#include "vstate.h"


//设备 发给 客户端，的数据包格式
struct DataMsg
{
    char packHead[8];  //包头
    uint32_t devID;      //设备id xx xx x x xxx (年、月、类别、随机、编号(xx日，x编号))
	ScannerState stateFlag;  //设备当前工作模式
    uint16_t flags;  //设备的一些状态信息（备用）
	
	uint16_t contents_flag; //指示当前这个包包含哪些内容 1-心跳包；2-传状态的包；3-全局点云包；4-全局位姿包；5-全局点云+位姿；6-原始点云包；
									//11-FilesInDec； 12-盘满了，要清理一下；13-删除了，给个反馈；
									 //21-没有loop文件； 22-没有locate文件； 23-没有remap文件；24-正在扫描收尾中； 25-扫描真正结束了； 
									 //26-任务开始时ros服务调用不成功，死循环；27-kill时，调用存闭环文件服务不成功，死循环； 28-闭环文件检测不到，死循环；
									 // 29-提示界面闭环再处理已经结束；30-闭环再处理已经开始了，但还没正式开始传数据呢；
									//41-闭环点出现
	
	
	uint32_t dataLength1;  //注意，它的意义可能根据包的内容有所不同，有时是数据抽象个数（如点云、位姿个数）；有时是数据内存大小。
	uint32_t dataLength2;
	
    //....实际数据
    //针对5，先位姿，再点云
};


struct FilesInDec
{
	char pathStr[128];
	char fileNames[32][32];
	uint32_t numInDec;
	uint32_t numThisTime;
	uint32_t numRemain;
};

#endif
