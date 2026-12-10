/**
 * @file Hi12_MI1.cpp
 * @author oyyp
 * @brief 迁移并更改刘神的
 * @version 0.1
 * @date 2026-12-10 0.1 init
 *
 * @copyright Copyright
 *
 */
/* Includes ------------------------------------------------------------------*/
#include "Hi12_MI1.h"
#include <cstring>


/* Private macros ------------------------------------------------------------*/
// 各 tagged 子包的协议固定长度，单位为字节
#define HI12_HI91_SIZE (76U)
#define HI12_HI81_SIZE (96U)
#define HI12_HI83_FIXED_SIZE (8U)

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/
HI12_MI1 HI12_IMU;

static const uint16_t HI12_CRC16_CCITT_TABLE[256] = {
	0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
	0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
	0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
	0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
	0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
	0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
	0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
	0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
	0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
	0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
	0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
	0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
	0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
	0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
	0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
	0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
	0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
	0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
	0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
	0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
	0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
	0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
	0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
	0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
	0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
	0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
	0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
	0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
	0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
	0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
	0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
	0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/
// 使用 memcpy 读取未对齐的 little-endian 字段，避免 packed 数据直接解引用
uint16_t HI12_MI1::ReadU16(const uint8_t *buffer)
{
	uint16_t value;
	std::memcpy(&value, buffer, sizeof(value));
	return value;
}

uint32_t HI12_MI1::ReadU32(const uint8_t *buffer)
{
	uint32_t value;
	std::memcpy(&value, buffer, sizeof(value));
	return value;
}

uint64_t HI12_MI1::ReadU64(const uint8_t *buffer)
{
	uint64_t value;
	std::memcpy(&value, buffer, sizeof(value));
	return value;
}

float HI12_MI1::ReadF32(const uint8_t *buffer)
{
	float value;
	std::memcpy(&value, buffer, sizeof(value));
	return value;
}

double HI12_MI1::ReadF64(const uint8_t *buffer)
{
	double value;
	std::memcpy(&value, buffer, sizeof(value));
	return value;
}

uint16_t HI12_MI1::CRC16(const uint8_t *buffer, uint32_t length)
{
	// CRC16-CCITT: poly=0x1021, init=0, 非反射，MSB 优先
	uint16_t crc = 0;
	for (uint32_t index = 0; index < length; ++index)
	{
		const uint8_t table_index = static_cast<uint8_t>((crc >> 8) ^ buffer[index]);
		crc = static_cast<uint16_t>((crc << 8) ^ HI12_CRC16_CCITT_TABLE[table_index]);
	}
	return crc;
}

void HI12_MI1::Init(UART_HandleTypeDef *huart)
{
	// 清空接收状态、解析结果和连接监测计数
	received_bytes_ = 0;
	payload_length_ = 0;
	std::memset(raw_buffer_, 0, sizeof(raw_buffer_));
	std::memset(&hi91_, 0, sizeof(hi91_));
	std::memset(&hi81_, 0, sizeof(hi81_));
	std::memset(&hi83_, 0, sizeof(hi83_));
	receive_count_ = 0;
	previous_receive_count_ = 0;
	status_ = HI12_Connection_Status::Disable;
	yaw_total_deg_ = 0.0f;
	yaw_previous_deg_ = 0.0f;
	yaw_total_valid_ = false;

	if (huart != nullptr)
	{
		UART_Init(huart, UARTCallback);
	}
}

void HI12_MI1::ParseBuffer(uint8_t *buffer, uint16_t length)
{
	if (buffer == nullptr || length == 0)
	{
		return;
	}

	// 每次 UART 接收回调计数一次，供 AliveCheck 判断链路是否仍有数据
	++receive_count_;
	for (uint16_t index = 0; index < length; ++index)
	{
		FeedByte(buffer[index]);
	}
}

void HI12_MI1::FeedByte(uint8_t byte)
{
	// 搜索连续同步字节 0x5A 0xA5
	if (received_bytes_ == 0)
	{
		raw_buffer_[0] = raw_buffer_[1];
		raw_buffer_[1] = byte;
		if (raw_buffer_[0] == HI12_SYNC1 && raw_buffer_[1] == HI12_SYNC2)
		{
			received_bytes_ = 2;
		}
		return;
	}

	// 防止异常长度或状态错乱导致写出帧缓冲区
	if (received_bytes_ >= HI12_MAX_RAW_SIZE)
	{
		received_bytes_ = 0;
		payload_length_ = 0;
		return;
	}

	raw_buffer_[received_bytes_++] = byte;
	if (received_bytes_ == HI12_HEADER_SIZE)
	{
		// 帧头收齐后读取 payload 长度，并限制在缓冲区容量内
		payload_length_ = ReadU16(&raw_buffer_[2]);
		if (payload_length_ > HI12_MAX_RAW_SIZE - HI12_HEADER_SIZE)
		{
			received_bytes_ = 0;
			payload_length_ = 0;
			return;
		}
	}

	if (received_bytes_ >= HI12_HEADER_SIZE + payload_length_)
	{
		// 完整帧交由 CRC 与 tagged 子包解析处理
		Decode();
		received_bytes_ = 0;
		payload_length_ = 0;
	}
}

bool HI12_MI1::Decode()
{
	// CRC 覆盖 SYNC(2) + LEN(2) + DATA，不包含 CRC 字段本身
	const uint16_t expected_crc = ReadU16(&raw_buffer_[4]);
	uint16_t crc = CRC16(raw_buffer_, 4);
	const uint8_t *payload = &raw_buffer_[HI12_HEADER_SIZE];
	for (uint16_t index = 0; index < payload_length_; ++index)
	{
		const uint8_t table_index = static_cast<uint8_t>((crc >> 8) ^ payload[index]);
		crc = static_cast<uint16_t>((crc << 8) ^ HI12_CRC16_CCITT_TABLE[table_index]);
	}
	if (crc != expected_crc)
	{
		return false;
	}
	return ParsePayload();
}

bool HI12_MI1::ParsePayload()
{
	// 一个载荷可连续包含多个 tagged 子包；每种标签对应固定或位图长度
	const uint8_t *payload = &raw_buffer_[HI12_HEADER_SIZE];
	uint16_t offset = 0;
	hi91_.tag = 0;
	hi81_.tag = 0;
	hi83_.tag = 0;

	while (offset < payload_length_)
	{
		const uint8_t tag = payload[offset];
		if (tag == HI12_ID_HI91)
		{
			if (static_cast<uint16_t>(payload_length_ - offset) < HI12_HI91_SIZE) return false;
			std::memcpy(&hi91_, payload + offset, sizeof(hi91_));
			offset += HI12_HI91_SIZE;
			UpdateYawTotal();
		}
		else if (tag == HI12_ID_HI81)
		{
			if (static_cast<uint16_t>(payload_length_ - offset) < HI12_HI81_SIZE) return false;
			std::memcpy(&hi81_, payload + offset, sizeof(hi81_));
			offset += HI12_HI81_SIZE;
		}
		else if (tag == HI12_ID_HI83)
		{
			// HI83 固定头后按 bitmap 从低位到高位依次读取有效字段
			if (static_cast<uint16_t>(payload_length_ - offset) < HI12_HI83_FIXED_SIZE) return false;
			hi83_.tag = tag;
			hi83_.main_status = ReadU16(payload + offset + 1);
			hi83_.ins_status = payload[offset + 3];
			hi83_.data_bitmap = ReadU32(payload + offset + 4);

			uint16_t index = offset + HI12_HI83_FIXED_SIZE;
			const uint32_t bitmap = hi83_.data_bitmap;
#define HI12_NEED(bytes) do { if (payload_length_ - index < (bytes)) return false; } while (0)
#define HI12_READ3F(dst) do { HI12_NEED(12); for (uint8_t i = 0; i < 3; ++i) (dst)[i] = ReadF32(payload + index + i * 4); index += 12; } while (0)
			if (bitmap & HI83_BMAP_ACC_B) HI12_READ3F(hi83_.acc_b);
			if (bitmap & HI83_BMAP_GYR_B) HI12_READ3F(hi83_.gyr_b);
			if (bitmap & HI83_BMAP_MAG_B) HI12_READ3F(hi83_.mag_b);
			if (bitmap & HI83_BMAP_RPY) HI12_READ3F(hi83_.rpy);
			if (bitmap & HI83_BMAP_QUAT)
			{
				HI12_NEED(16);
				for (uint8_t i = 0; i < 4; ++i) hi83_.quat[i] = ReadF32(payload + index + i * 4);
				index += 16;
			}
			if (bitmap & HI83_BMAP_SYSTEM_TIME) { HI12_NEED(8); hi83_.system_time_us = ReadU64(payload + index); index += 8; }
			if (bitmap & HI83_BMAP_UTC)
			{
				HI12_NEED(8);
				hi83_.utc.year = payload[index]; hi83_.utc.month = payload[index + 1];
				hi83_.utc.day = payload[index + 2]; hi83_.utc.hour = payload[index + 3];
				hi83_.utc.min = payload[index + 4]; hi83_.utc.sec_ms = ReadU16(payload + index + 5);
				hi83_.utc.rev = payload[index + 7]; index += 8;
			}
			if (bitmap & HI83_BMAP_AIR_PRESSURE) { HI12_NEED(4); hi83_.air_pressure = ReadF32(payload + index); index += 4; }
			if (bitmap & HI83_BMAP_TEMPERATURE) { HI12_NEED(4); hi83_.temperature = ReadF32(payload + index); index += 4; }
			if (bitmap & HI83_BMAP_INCLINATION) HI12_READ3F(hi83_.inclination);
			if (bitmap & HI83_BMAP_HSS) HI12_READ3F(hi83_.hss);
			if (bitmap & HI83_BMAP_HSS_FRQ) HI12_READ3F(hi83_.hss_frq);
			if (bitmap & HI83_BMAP_VEL_ENU) HI12_READ3F(hi83_.vel_enu);
			if (bitmap & HI83_BMAP_ACC_ENU) HI12_READ3F(hi83_.acc_enu);
			if (bitmap & HI83_BMAP_INS_LON_LAT_MSL)
			{
				HI12_NEED(24);
				for (uint8_t i = 0; i < 3; ++i) hi83_.ins_lon_lat_msl[i] = ReadF64(payload + index + i * 8);
				index += 24;
			}
			if (bitmap & HI83_BMAP_GNSS_QUALITY_NV)
			{
				HI12_NEED(4);
				hi83_.solq_pos = payload[index]; hi83_.nv_pos = payload[index + 1];
				hi83_.solq_heading = payload[index + 2]; hi83_.nv_heading = payload[index + 3]; index += 4;
			}
			if (bitmap & HI83_BMAP_OD_SPEED) { HI12_NEED(4); hi83_.od_speed = ReadF32(payload + index); index += 4; }
			if (bitmap & HI83_BMAP_UNDULATION) { HI12_NEED(4); hi83_.undulation = ReadF32(payload + index); index += 4; }
			if (bitmap & HI83_BMAP_DIFF_AGE) { HI12_NEED(4); hi83_.diff_age = ReadF32(payload + index); index += 4; }
			if (bitmap & HI83_BMAP_NODE_ID)
			{
				HI12_NEED(4);
				hi83_.node.node_id = payload[index];
				std::memcpy(hi83_.node.reserved, payload + index + 1, 3); index += 4;
			}
			if (bitmap & HI83_BMAP_GNSS_LON_LAT_MSL)
			{
				HI12_NEED(24);
				for (uint8_t i = 0; i < 3; ++i) hi83_.gnss_lon_lat_msl[i] = ReadF64(payload + index + i * 8);
				index += 24;
			}
			if (bitmap & HI83_BMAP_GNSS_VEL) HI12_READ3F(hi83_.gnss_vel);
#undef HI12_READ3F
#undef HI12_NEED
			offset = index;
		}
		else
		{
			return false;
		}
	}
	return true;
}

void HI12_MI1::UpdateYawTotal()
{
	// 将相邻 yaw 的差值折回 [-180, 180]，消除 ±180° 跳变并累计整圈
	const float yaw = hi91_.yaw;
	if (!yaw_total_valid_)
	{
		yaw_total_deg_ = yaw;
		yaw_previous_deg_ = yaw;
		yaw_total_valid_ = true;
		return;
	}

	float delta = yaw - yaw_previous_deg_;
	if (delta > 180.0f) delta -= 360.0f;
	else if (delta < -180.0f) delta += 360.0f;
	yaw_total_deg_ += delta;
	yaw_previous_deg_ = yaw;
}

void HI12_MI1::AliveCheck()
{
	// 若本检查周期内接收计数未变化，则认为 IMU 已离线
	status_ = (receive_count_ != previous_receive_count_)
		? HI12_Connection_Status::Enable
		: HI12_Connection_Status::Disable;
	previous_receive_count_ = receive_count_;
}

void HI12_MI1::ResetYawTotal()
{
	// 下一帧 yaw 将作为新的多圈角基准
	yaw_total_valid_ = false;
}

void HI12_MI1::UARTCallback(uint8_t *buffer, uint16_t length)
{
	// UART DMA 空闲回调入口
	HI12_IMU.ParseBuffer(buffer, length);
}



