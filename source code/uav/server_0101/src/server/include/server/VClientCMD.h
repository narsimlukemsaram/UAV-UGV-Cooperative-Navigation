#ifndef VCLIENT_CMD_H
#define VCLIENT_CMD_H
#define MAX_JOYSTICKS 3 // 预留3个摇杆位置，以后想加摇杆，直接改这个数字即可！


//客户端 发给 设备，的命令格式等

enum ClientCmdType
{
    CMD_STARTALGO,         //开始算法
    CMD_STOPALGO,          //结束算法
    CMD_STARTLOCATION,     //开始定位
    CMD_STOPLOCATION,       //结束定位
    CMD_STARTRELOOP,     //开始闭环再处理
    CMD_STOPRELOOP,       //结束闭环再处理
    CMD_STARTREMAP,     //开始离线模拟mapping
    CMD_STOPREMAP,       //结束离线模拟mapping
	CMD_RECORD_WAYPOINT, //记录航点
	CMD_STOP,				//结束，正常都用这个命令，来结束各种算法
	

	CMD_GET_FILES,  //获取指定目录下所有文件名
	CMD_DELETE_FILES,  //删除指定目录下所有文件名 
	CMD_COPY_FILES,  //拷贝指定目录下所有文件名
	
    CMD_START_OFFLINE_1,     //开始XXX
    CMD_STOP_OFFLINE_1,       //结束XXX
    CMD_START_SEVERAL_TURNS_1,     //开始xxx
    CMD_STOP_SEVERAL_TURNS_1,       //结束XXX
	
	CMD_RESET,
	CMD_GET_TASK_INFO,  //通知设备，把当前设备的任务参数发送回来
	CMD_EXE_CODE,
    CMD_HELLO,       //来自客户端的问候
    CMD_JOYSTICK    // 摇杆指令
};

//发送的指令包头的结构
struct CmdPack {
    ClientCmdType msgType;
    uint16_t msgLen;
};
//Mapping指令包结构
struct MapPack {
    char time[32];
    char time_folder[128];
    uint16_t len_time_folder;
    uint64_t start_timestamp;
    int16_t mapping_manner;
    bool is_pp_back;
    bool is_points_sparse;
    bool is_save_pp_device;
    bool is_save_raw_device;
    bool is_save_navi_device;
    bool res1;
    bool res2;
    int16_t flags[16];
};
//Re-Mapping指令包结构
struct ReMapPack {
    char time[32];
    char time_folder[128];
    uint16_t len_time_folder;
    uint64_t start_timestamp;
    bool is_points_sparse;
    bool is_delete_file;
    bool res1;
    bool res2;
    int16_t flags[16];
};
//重定位指令包结构
struct LocatePack {
    char time[32];
    char time_folder[128];
    uint16_t len_time_folder;
    uint64_t start_timestamp;
    int16_t mapping_manner;
    bool is_pp_back;
    bool is_points_sparse;
    bool res1;
    bool res2;
    int16_t flags[16];
};

//闭环再处理指令包结构
struct ReLoopPack {
    char time[32];
    char time_folder[128];
    uint16_t len_time_folder;
    uint64_t start_timestamp;
    bool is_filter_on;
    bool is_points_sparse;
    bool is_delete_file;
    bool res1;
    bool res2;
    int16_t flags[16];
};
//waypoint 指令包结构（新增，2025/11/6）
struct WayPointPack {
    int16_t waypoint_flag;
};

struct GetFilesPack {
	char pathStr[128];
};

struct DeleteFilesPack {
	char pathStr[128];
	char fileNames[32][32];
	uint16_t numThisTime;
};

struct CopyFilesPack {
	char pathStr[128];
	char fileNames[32][32];
	uint16_t numThisTime;
};

// <--- 摇杆指令包结构 --->
struct JoystickPack {
    bool is_software_joystick;
    float joy_x[MAX_JOYSTICKS]; // 用数组存储
    float joy_y[MAX_JOYSTICKS];
};

#endif
