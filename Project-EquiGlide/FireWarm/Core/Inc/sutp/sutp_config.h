#ifndef SUTP_CONFIG_H
#define SUTP_CONFIG_H

/* SUTP v1 线缆层常量，唯一来源是
   SmartCarStudio-Internal-SUTP-PhaseB2/docs/sutp/SUTP-v1-协议规范.md（1.1）。
   改动这些值必须同步 Host 与黄金向量，不能只看本文件。 */

#define SUTP_MAGIC0          0xA5u
#define SUTP_MAGIC1          0x5Au
#define SUTP_VERSION         0x03u

#define SUTP_HEADER_SIZE     18u
#define SUTP_TRAILER_SIZE    2u
#define SUTP_MAX_PAYLOAD     508u
#define SUTP_MAX_FRAME       (SUTP_HEADER_SIZE + SUTP_MAX_PAYLOAD + SUTP_TRAILER_SIZE)

/* 规范 3.1 要求接收缓冲 ≥ 640 B；这里按 1 024 B 规划，兼顾环形与分段解析。 */
#define SUTP_RX_BUFFER       1024u
#define SUTP_MIN_RX_BUFFER   640u

#define SUTP_DESC_CHUNK      480u
#define SUTP_MAX_DESC        4096u
#define SUTP_MAX_CHUNKS      32u
#define SUTP_MAX_SCHEMAS     32u
#define SUTP_MAX_FIELDS      32u

/* 解析器把超长垃圾截断到 4×max_frame 以内，按规范 8.1 F。 */
#define SUTP_RESYNC_KEEP     SUTP_MAX_FRAME

#define SUTP_DATA_HEADER     10u
#define SUTP_HELLO_PAYLOAD   18u
#define SUTP_HELLO_ACK_PAYLOAD 10u
#define SUTP_EVENT_HEADER    4u
#define SUTP_DESC_BEGIN_HEADER 8u
#define SUTP_DESC_CHUNK_HEADER 2u
#define SUTP_DESC_END_PAYLOAD 6u

/* 帧类型（规范 3.2）。 */
#define SUTP_TYPE_DESC_BEGIN 0x01u
#define SUTP_TYPE_DESC_CHUNK 0x02u
#define SUTP_TYPE_DESC_END   0x03u
#define SUTP_TYPE_HELLO      0x10u
#define SUTP_TYPE_HELLO_ACK  0x11u
#define SUTP_TYPE_DATA       0x20u
#define SUTP_TYPE_EVENT      0x30u
#define SUTP_TYPE_COMMAND    0x40u
#define SUTP_TYPE_COMMAND_ACK 0x41u

/* 能力位（规范 7.1）。本设备 motors + encoders + imu，tuning/calibration 关闭。 */
#define SUTP_CAP_MOTOR       0x01u
#define SUTP_CAP_ENCODER     0x02u
#define SUTP_CAP_IMU         0x04u
#define SUTP_CAP_TUNING      0x08u
#define SUTP_CAP_CALIBRATION 0x10u
#define SUTP_CAPABILITY_BITS (SUTP_CAP_MOTOR | SUTP_CAP_ENCODER | SUTP_CAP_IMU)

/* 握手时序（规范 7.3）。 */
#define SUTP_HELLO_RETRY_MS  500u
#define SUTP_HELLO_RETRY_MAX 3u

/* 描述内容版本，描述每改一次 +1；0 保留不用（规范 7.3-9）。 */
#define SUTP_DESC_VERSION    1u

#endif