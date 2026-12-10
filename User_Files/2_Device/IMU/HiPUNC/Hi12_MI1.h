#pragma once
/* Includes ------------------------------------------------------------------*/
#include "drv_uart.h"
#include <cstdint>
#include <cstring>

/* Exported macros -----------------------------------------------------------*/
// 帧格式: SYNC(2) + payload length(2, little-endian) + CRC16(2) + payload
#define HI12_SYNC1 (0x5AU)
#define HI12_SYNC2 (0xA5U)
#define HI12_HEADER_SIZE (6U)
#define HI12_MAX_RAW_SIZE (256U)
#define HI12_ID_HI91 (0x91U)
#define HI12_ID_HI81 (0x81U)
#define HI12_ID_HI83 (0x83U)

// HI83 位图: 仅置位字段按协议顺序出现在载荷中
#define HI83_BMAP_ACC_B (1UL << 0)
#define HI83_BMAP_GYR_B (1UL << 1)
#define HI83_BMAP_MAG_B (1UL << 2)
#define HI83_BMAP_RPY (1UL << 3)
#define HI83_BMAP_QUAT (1UL << 4)
#define HI83_BMAP_SYSTEM_TIME (1UL << 5)
#define HI83_BMAP_UTC (1UL << 6)
#define HI83_BMAP_AIR_PRESSURE (1UL << 7)
#define HI83_BMAP_TEMPERATURE (1UL << 8)
#define HI83_BMAP_INCLINATION (1UL << 9)
#define HI83_BMAP_HSS (1UL << 10)
#define HI83_BMAP_HSS_FRQ (1UL << 11)
#define HI83_BMAP_VEL_ENU (1UL << 12)
#define HI83_BMAP_ACC_ENU (1UL << 13)
#define HI83_BMAP_INS_LON_LAT_MSL (1UL << 14)
#define HI83_BMAP_GNSS_QUALITY_NV (1UL << 15)
#define HI83_BMAP_OD_SPEED (1UL << 16)
#define HI83_BMAP_UNDULATION (1UL << 17)
#define HI83_BMAP_DIFF_AGE (1UL << 18)
#define HI83_BMAP_NODE_ID (1UL << 19)
#define HI83_BMAP_GNSS_LON_LAT_MSL (1UL << 30)
#define HI83_BMAP_GNSS_VEL (1UL << 31)

/* Exported types ------------------------------------------------------------*/
enum class HI12_Connection_Status : uint8_t
{
	Disable = 0,
	Enable = 1
};

// HI91: 浮点 IMU 数据，帧内长度 76 字节
#pragma pack(push, 1)
struct HI12_HI91_Data
{
	uint8_t tag;
	uint16_t main_status;
	int8_t temp;
	float air_pressure;
	uint32_t system_time;
	float acc[3];
	float gyr[3];
	float mag[3];
	float roll, pitch, yaw;
	float quat[4];
};

struct HI12_HI81_Data
{
	uint8_t tag;
	uint16_t main_status;
	uint8_t ins_status;
	uint16_t gpst_wn;
	uint32_t gpst_tow;
	uint16_t reserved;
	int16_t gyr_b[3], acc_b[3], mag_b[3];
	int16_t air_pressure, reserved1;
	int8_t temperature;
	uint8_t utc_year, utc_month, utc_day, utc_hour, utc_min;
	uint16_t utc_msec;
	int16_t roll, pitch;
	uint16_t yaw;
	int16_t quat[4];
	int32_t ins_lon, ins_lat, ins_msl;
	uint8_t pdop, hdop, solq_pos, nv_pos, solq_heading, nv_heading, diff_age;
	int16_t undulation;
	uint8_t ant_status;
	int16_t vel_enu[3], acc_enu[3];
	int32_t gnss_lon, gnss_lat, gnss_msl;
	uint8_t reserved2[2];
};

struct HI12_HI83_Data
{
	uint8_t tag;
	uint16_t main_status;
	uint8_t ins_status;
	uint32_t data_bitmap;
	float acc_b[3], gyr_b[3], mag_b[3], rpy[3], quat[4];
	uint64_t system_time_us;
	struct { uint8_t year, month, day, hour, min; uint16_t sec_ms; uint8_t rev; } utc;
	float air_pressure, temperature;
	float inclination[3], hss[3], hss_frq[3], vel_enu[3], acc_enu[3];
	double ins_lon_lat_msl[3];
	uint8_t solq_pos, nv_pos, solq_heading, nv_heading;
	float od_speed, undulation, diff_age;
	struct { uint8_t node_id, reserved[3]; } node;
	double gnss_lon_lat_msl[3];
	float gnss_vel[3];
};
#pragma pack(pop)

/* Exported constants --------------------------------------------------------*/
#ifndef HI12_GRAVITY
#define HI12_GRAVITY (9.8f)
#endif

/* Exported variables --------------------------------------------------------*/
class HI12_MI1;
extern HI12_MI1 HI12_IMU;

/* Exported function declarations --------------------------------------------*/
class HI12_MI1
{
public:
	void Init(UART_HandleTypeDef *huart);
	void ParseBuffer(uint8_t *buffer, uint16_t length);
	void AliveCheck();
	void ResetYawTotal();

	// HI91 基本状态和传感器数据；加速度由 g 转换为 m/s^2，角度为 deg
	inline uint8_t Tag() const { return hi91_.tag; }
	inline uint16_t MainStatus() const { return hi91_.main_status; }
	inline int8_t Temperature() const { return hi91_.temp; }
	inline float AirPressure() const { return hi91_.air_pressure; }
	inline uint32_t SystemTime() const { return hi91_.system_time; }

    //加速度计
	inline float AccX() const { return hi91_.acc[0] * HI12_GRAVITY; }
	inline float AccY() const { return hi91_.acc[1] * HI12_GRAVITY; }
	inline float AccZ() const { return hi91_.acc[2] * HI12_GRAVITY; }

    //速度计
	inline float GyrX() const { return hi91_.gyr[0]; }
	inline float GyrY() const { return hi91_.gyr[1]; }
	inline float GyrZ() const { return hi91_.gyr[2]; }

    //磁力计
	inline float MagX() const { return hi91_.mag[0]; }
	inline float MagY() const { return hi91_.mag[1]; }
	inline float MagZ() const { return hi91_.mag[2]; }

    //欧拉角
	inline float Roll() const { return hi91_.roll; }
	inline float Pitch() const { return hi91_.pitch; }
	inline float Yaw() const { return hi91_.yaw; }
	inline float YawTotal() const { return yaw_total_deg_; }

    //四元数
	inline float QuatW() const { return hi91_.quat[0]; }
	inline float QuatX() const { return hi91_.quat[1]; }
	inline float QuatY() const { return hi91_.quat[2]; }
	inline float QuatZ() const { return hi91_.quat[3]; }

	// HI81 INS 数据按协议比例系数转换为物理量
	inline bool ValidHI81() const { return hi81_.tag == HI12_ID_HI81; }
	inline float InsRoll() const { return hi81_.roll * 0.01f; }
	inline float InsPitch() const { return hi81_.pitch * 0.01f; }
	inline float InsYaw() const { return hi81_.yaw * 0.01f; }
	inline float InsQW() const { return hi81_.quat[0] * 0.0001f; }
	inline float InsQX() const { return hi81_.quat[1] * 0.0001f; }
	inline float InsQY() const { return hi81_.quat[2] * 0.0001f; }
	inline float InsQZ() const { return hi81_.quat[3] * 0.0001f; }
	inline double InsLon() const { return hi81_.ins_lon * 1e-7; }
	inline double InsLat() const { return hi81_.ins_lat * 1e-7; }
	inline float InsMSL() const { return hi81_.ins_msl * 1e-3f; }
	inline float VelE() const { return hi81_.vel_enu[0] * 0.01f; }
	inline float VelN() const { return hi81_.vel_enu[1] * 0.01f; }
	inline float VelU() const { return hi81_.vel_enu[2] * 0.01f; }
	inline HI12_Connection_Status GetStatus() const { return status_; }

	static void UARTCallback(uint8_t *buffer, uint16_t length);

private:
	// 逐字节帧状态机、CRC 校验与 tagged 子包解码
	void FeedByte(uint8_t byte);
	bool Decode();
	bool ParsePayload();
	void UpdateYawTotal();
	static uint16_t CRC16(const uint8_t *buffer, uint32_t length);
	static uint16_t ReadU16(const uint8_t *buffer);
	static uint32_t ReadU32(const uint8_t *buffer);
	static uint64_t ReadU64(const uint8_t *buffer);
	static float ReadF32(const uint8_t *buffer);
	static double ReadF64(const uint8_t *buffer);

	uint16_t received_bytes_ = 0;
	uint16_t payload_length_ = 0;
	uint8_t raw_buffer_[HI12_MAX_RAW_SIZE]{};
	uint32_t receive_count_ = 0;
	uint32_t previous_receive_count_ = 0;
	HI12_Connection_Status status_ = HI12_Connection_Status::Disable;
	HI12_HI91_Data hi91_{};
	HI12_HI81_Data hi81_{};
	HI12_HI83_Data hi83_{};
	float yaw_total_deg_ = 0.0f;
	float yaw_previous_deg_ = 0.0f;
	bool yaw_total_valid_ = false;
};

