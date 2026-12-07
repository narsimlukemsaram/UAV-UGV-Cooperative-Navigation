#ifndef VCLIENT_CMD_H
#define VCLIENT_CMD_H


//�ͻ��� ���� �豸���������ʽ��

enum ClientCmdType
{	
    CMD_STARTALGO,         //��ʼ�㷨
    CMD_STOPALGO,          //�����㷨
    CMD_STARTLOCATION,     //��ʼ��λ
    CMD_STOPLOCATION,       //������λ
    CMD_STARTRELOOP,     //��ʼ�ջ��ٴ���
    CMD_STOPRELOOP,       //�����ջ��ٴ���
    CMD_STARTREMAP,     //��ʼ����ģ��mapping
    CMD_STOPREMAP,       //��������ģ��mapping
	CMD_RECORD_WAYPOINT,  //��¼����
 	//CMD_CHANGE_ROBOT_STATE,  //#####�ı������״̬##### 
	CMD_STOP,				//�������������������������������㷨

	CMD_GET_FILES,  //��ȡָ��Ŀ¼�������ļ���
	CMD_DELETE_FILES,  //ɾ��ָ��Ŀ¼�������ļ��� 
	CMD_COPY_FILES,  //����ָ��Ŀ¼�������ļ���
		  
    CMD_START_OFFLINE_1,     //��ʼXXX
    CMD_STOP_OFFLINE_1,       //����XXX
    CMD_START_SEVERAL_TURNS_1,     //��ʼxxx
    CMD_STOP_SEVERAL_TURNS_1,       //����XXX
	
	CMD_RESET,
	CMD_GET_TASK_INFO,  //֪ͨ�豸���ѵ�ǰ�豸������������ͻ���
	CMD_EXE_CODE,
    CMD_HELLO       //���Կͻ��˵��ʺ�
    
};

//���͵�ָ���ͷ�Ľṹ
struct CmdPack {
    ClientCmdType msgType;
    uint16_t msgLen;
};
//Mappingָ����ṹ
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
//Re-Mappingָ����ṹ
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
//�ض�λָ����ṹ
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

//�ջ��ٴ���ָ����ṹ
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

#endif
