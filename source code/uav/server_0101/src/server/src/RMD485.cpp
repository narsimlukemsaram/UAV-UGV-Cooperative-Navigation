#include "server/RMD485.h"

#include <iostream>
#include <algorithm>
#include <cstdlib>
#include <string>

RMD_Motor::RMD_Motor()
: m_buffer() 
, m_id(0) 
, m_isOpen(false)
, m_on_angle(-1)
{
    m_buffer.reserve(100);
    m_buffer.push_back(RMD_CMD::FRAME_HEAD);
    m_buffer.push_back(0); // cmd
    m_buffer.push_back(m_id);
    m_buffer.push_back(0); // len
    m_buffer.push_back(0); // header checksum 
	
	m_buffer_angle.reserve(5);
	m_buffer_angle.push_back(RMD_CMD::FRAME_HEAD);
    m_buffer_angle.push_back(RMD_CMD::R_SINGALLOOPANG); // cmd
    m_buffer_angle.push_back(m_id);
    m_buffer_angle.push_back(0); // len
    m_buffer_angle.push_back(0); // header checksum
}
RMD_Motor::~RMD_Motor()
{}

//寻找电机port并打开
bool RMD_Motor::findAndOpenMotorPort_Single(const uint8_t &_id, const uint32_t &_baudrate)
{
	if(m_isOpen) {
		std::cout<<"already open!"<<std::endl;
		return false;
	}
	
	//很重要，先给id
	m_id = _id;
	m_buffer_angle[2] = m_id;
	m_buffer_angle[4] = 0;
	for (size_t i = 0; i < 4; i++)
		m_buffer_angle[4] += m_buffer_angle[i];
	
	//设置串口
	//inter_byte_timeout_ , read_timeout_constant_ , read_timeout_multiplier_ , 
	//write_timeout_constant_ , write_timeout_multiplier_ 
	serial::Timeout to(0, 40, 0, 40, 0);  
	m_ser.setBaudrate(_baudrate);
	m_ser.setTimeout(to);
	m_ser.setBytesize(serial::bytesize_t::eightbits);						//数据位 fivebits sixbits sevenbits eightbits
	m_ser.setParity(serial::parity_t::parity_none);						//奇偶校验parity_none parity_odd parity_even parity_mark..
	m_ser.setStopbits(serial::stopbits_t::stopbits_one);				//停止位 stopbits_one stopbits_two stopbits_one_point_five 
	m_ser.setFlowcontrol(serial::flowcontrol_t::flowcontrol_none);	//flowcontrol_none, flowcontrol_software, flowcontrol_hardware 
	m_isOpen = false;
	
	bool isfindport = false;
	char strTTY[13] = {'\0'};
	memcpy(strTTY, "/dev/", 5);
	FILE *fp = popen("ls -lh /dev/serial/by-id/", "r");
	if(fp == NULL){	return false; }
	while(1) 
	{
		char line[512] = {'\0'};
		if(fgets(line, 512, fp) == NULL)
			break;
		std::string tmpstring(line);
		int findid = tmpstring.find("CP21", 0); //通过这个关键字找
		if (findid != std::string::npos) 
		{
			int findid = tmpstring.find("ttyUSB", 0); 
			if (findid != std::string::npos)
			{
				tmpstring.copy(strTTY+5, 7, findid);
				isfindport = true;
				//std::cout<<"Find Motor device, port: "<<strTTY<<std::endl;
				break;
			}
		}
	}
	pclose(fp);
	
	if(isfindport) //找到了则尝试打开
	{
		m_ser.setPort(strTTY);
		try { m_ser.open(); }
		catch(serial::IOException& e) {return m_isOpen;}
		catch(serial::SerialException& e) {return m_isOpen;}
		if(m_ser.isOpen())
		{
			m_buffer.clear();
			size_t ret;
			try { 
				m_ser.write(m_buffer_angle);//用获取编码器值检验	
				ret = m_ser.read(m_buffer, 8);
			}
			catch(serial::SerialException& e) {m_ser.close(); return m_isOpen;}
			if(ret == 8) 
			{
				if(m_buffer[0]==RMD_CMD::FRAME_HEAD && m_buffer[1]==RMD_CMD::R_SINGALLOOPANG) //数据包格式也对
				{
					m_isOpen = true;  //找到了
					auto tmp = reinterpret_cast<uint16_t*>(&m_buffer[RMD_CMD::IDX_DATA_START]);
					m_on_angle = static_cast<double>(*tmp / 100.0);//同时也记录一下上电时刻的单圈角度值
					std::cout<<"Open Motor device, port: "<<strTTY<<", start angle:"<<m_on_angle<<std::endl;	
				}
				else m_ser.close();
			}
			else m_ser.close();	
		}
		//else std::cout<<"Open Motor port: "<<strTTY<<" failed !!!!!!"<<std::endl;
	}
	
	//if(!m_isOpen)
	//	std::cout<<"Can't find any motor device !!!"<<std::endl;
	return m_isOpen;
}

//单圈绝对位置闭环控制(_dstAngle 0-359.99，_direction=0顺时针，=1逆时针)
bool RMD_Motor::rotateToSingle(const double &_dstAngle, const uint8_t &_direction, const double &_maxSpeed)
{
	if(!m_isOpen) return false;
	//m_isWorking = true;
    
    uint32_t _speed = static_cast<uint32_t>(std::abs(_maxSpeed)*100);
    uint16_t _degree = static_cast<uint16_t>(_dstAngle*100);
    size_t len = RMD_CMD::FRAME_LEN 
        + 1 // 旋转方向
        + sizeof(_degree) // 角度
        + 1  // NULL 分隔
        + sizeof(_speed) // 速度
        + 1; // 校验

    m_buffer.resize(len);
    m_buffer[RMD_CMD::IDX_DATA_START] = _direction;
    *(reinterpret_cast<uint16_t*>(&m_buffer[RMD_CMD::IDX_DATA_START+1])) = _degree;
    m_buffer[RMD_CMD::IDX_DATA_START + sizeof(_degree) + 1] = 0; // NULL
    *(reinterpret_cast<uint32_t*>(&m_buffer[RMD_CMD::IDX_DATA_START+sizeof(_degree)+2])) = _speed;

    return m_send(RMD_CMD::W_SLANG2) > 0;
}

//多圈绝对位置闭环控制(_dstAngle有正负，好处是不用考虑方向，按最近的方向来)
bool RMD_Motor::rotateToMulti(const double &_dstAngle, const double &_maxSpeed)
{
	if(!m_isOpen) return false;
	//m_isWorking = true;
    
    uint32_t _speed = static_cast<uint32_t>(std::abs(_maxSpeed)*100);
    int64_t _degree = static_cast<int64_t>(_dstAngle*100);
    size_t len = RMD_CMD::FRAME_LEN 
        + sizeof(_degree) // 角度
        + sizeof(_speed) // 速度
        + 1; // 校验

    m_buffer.resize(len);
    *(reinterpret_cast<int64_t*>(&m_buffer[RMD_CMD::IDX_DATA_START])) = _degree;
    *(reinterpret_cast<uint32_t*>(&m_buffer[RMD_CMD::IDX_DATA_START+sizeof(_degree)])) = _speed;

    return m_send(RMD_CMD::W_MLANG2) > 0;
}

//增量位置闭环控制(增量正负代表方向)
bool RMD_Motor::rotateIncrement(const double &_angleIncrement, const double &_maxSpeed)
{
	if(!m_isOpen) return false;
	//m_isWorking = true;
    
    uint32_t _speed = static_cast<uint32_t>(std::abs(_maxSpeed)*100);
    int32_t _degree = static_cast<int32_t>(_angleIncrement*100);
    size_t len = RMD_CMD::FRAME_LEN 
        + sizeof(_degree) // 角度
        + sizeof(_speed) // 速度
        + 1; // 校验

    m_buffer.resize(len);
    *(reinterpret_cast<int32_t*>(&m_buffer[RMD_CMD::IDX_DATA_START])) = _degree;
    *(reinterpret_cast<uint32_t*>(&m_buffer[RMD_CMD::IDX_DATA_START+sizeof(_degree)])) = _speed;

    return m_send(RMD_CMD::W_ADDANG2) > 0;
}

//速度闭环控制（正负代表方向）
bool RMD_Motor::rotate(const double &_speed)
{
	if(!m_isOpen) return false;
	//m_isWorking = true;
    
    int32_t the_speed = static_cast<int32_t>(std::abs(_speed)*100);
    size_t len = RMD_CMD::FRAME_LEN 
        + sizeof(the_speed) // 速度
        + 1; // 校验

    m_buffer.resize(len);
    *(reinterpret_cast<int32_t*>(&m_buffer[RMD_CMD::IDX_DATA_START])) = the_speed;

    return m_send(RMD_CMD::W_SPEED) > 0;
}

//==============================================================
//获取当前编码器角度值-单圈（0-359.99）
double RMD_Motor::getCurrentAngle()
{
	if(!m_isOpen) return -99999.0;
	size_t ret;	
	m_buffer.clear();
	try {
		m_ser.write(m_buffer_angle);  //单独处理，因为频率太高，考虑些效率问题
		ret = m_ser.read(m_buffer, 8);
	}
	catch(serial::SerialException& e) {return -99999.0;}
	catch(serial::IOException& e) {return -99999.0;}
	
	if(ret == 8) {
		auto tmp = reinterpret_cast<uint16_t*>(&m_buffer[RMD_CMD::IDX_DATA_START]);
		return static_cast<double>(*tmp / 100.0);
	}
	else return -99999.0;
}

//获取当前编码器原始值（带零点影响，若不带零点的话修改一下，返回另一个值即可）
uint16_t RMD_Motor::getCurrentEncoder()
{
	if(!m_isOpen) return false;
    m_buffer.resize(RMD_CMD::FRAME_LEN);
    if(m_send(RMD_CMD::R_ENCODER)<0)
		return 9999;
	auto tmp = reinterpret_cast<uint16_t*>(&m_buffer[RMD_CMD::IDX_DATA_START]);
	uint16_t encodern = static_cast<uint16_t>(*tmp);
    return encodern;
}

//将当电机前位置设置为0点；不宜经常使用，用于初始标定等。(注：重新上电后有效)
bool RMD_Motor::setZeroUsingCurrentLocation()
{
	if(!m_isOpen) return false;   
    size_t len = RMD_CMD::FRAME_LEN ;
    m_buffer.resize(len);
    return m_send(RMD_CMD::W_CURPOS_ROM) > 0;
}

//电机给劲保持当前位置，即速度闭环控制，速度值参数给0；
bool RMD_Motor::hold()
{
	return rotate(0);
}

//停止运行当前任务
bool RMD_Motor::stop()
{
	if(!m_isOpen) return false;   
    size_t len = RMD_CMD::FRAME_LEN ;
    m_buffer.resize(len);
    return m_send(RMD_CMD::MOTOR_SHUTDOWN) > 0;
}

//关闭串口
bool RMD_Motor::closePort()
{
	if(!m_isOpen) return false; 
	m_ser.close();
	m_isOpen = false;
	return true;
}


size_t RMD_Motor::m_send(uint8_t cmd) {
    m_buffer[RMD_CMD::IDX_FRAME_HEAD] = RMD_CMD::FRAME_HEAD;
    m_buffer[RMD_CMD::IDX_CMD] = cmd;
    m_buffer[RMD_CMD::IDX_ID] = m_id;
    m_buffer[RMD_CMD::IDX_HEAD_CHK] = 0;
    if(m_buffer.size() > RMD_CMD::FRAME_LEN) {
        m_buffer[RMD_CMD::IDX_DATA_LEN] = m_buffer.size() - RMD_CMD::FRAME_LEN - 1;
        m_buffer.back() = 0;
        for (size_t i = 0; i < m_buffer[RMD_CMD::IDX_DATA_LEN]; i++)
        {
            m_buffer.back() += m_buffer[RMD_CMD::IDX_DATA_START + i];
        }
    } else m_buffer[RMD_CMD::IDX_DATA_LEN] = 0;
    for (size_t i = 0; i < RMD_CMD::IDX_HEAD_CHK; i++)
    {
        m_buffer[RMD_CMD::IDX_HEAD_CHK] += m_buffer[i];
    }

    //log();

    
    if(!m_ser.isOpen()) {
        try {
            m_ser.open();
        } catch(serial::IOException& e) {
            std::cerr << "Unable to open port " << std::endl;
            //exit(-1);
			return -88888;
        }
    }
	
	size_t ret;
	try {
		ret = m_ser.write(m_buffer);
		m_buffer.clear();
		m_ser.read(m_buffer, m_buffer.capacity());
	}
	catch(serial::SerialException& e) {return -99999;}
	catch(serial::IOException& e) {return -99999;}
	
    return ret;
}

void RMD_Motor::log() {
    for(uint8_t num : m_buffer) {
        std::cout << std::hex << +num << " ";
    }
    std::cout << std::endl;
}

bool RMD_Motor::isPortOn() {
	bool isfindport = false;
	char strTTY[13] = {'\0'};
	memcpy(strTTY, "/dev/", 5);
	FILE *fp = popen("ls -lh /dev/serial/by-id/", "r");
	if(fp == NULL){	return false; }
	while(1) 
	{
		char line[512] = {'\0'};
		if(fgets(line, 512, fp) == NULL)
			break;
		std::string tmpstring(line);
		int findid = tmpstring.find("CP21", 0); //通过这个关键字找
		if (findid != std::string::npos) 
		{
			isfindport = true;
			break;
		}
	}
	pclose(fp);
	return isfindport;
}

