#ifndef SUTP_DESCRIPTOR_DATA_H
#define SUTP_DESCRIPTOR_DATA_H

/* 本设备的 SUTP v1 描述（紧凑 JSON，2236 B，5 片）。
   内容与 Project-EquiGlide/docs/sutp-c0/firewarm-descriptor.json 逐字节一致；
   改这里必须同时改那份文件并升 SUTP_DESC_VERSION。 */

#define SUTP_DESCRIPTOR_TEXT_LENGTH 2236u
#define SUTP_DESCRIPTOR_CRC32       0x3323C69Eu

static const char SUTP_DESCRIPTOR_TEXT[] =
    "{\"sutp\":1,\"device\":{\"id\":\"firewarm-f401\",\"name\":\"FireWarm F401\",\"mcu\":\"STM32F401RET6\",\"firmware\":\"0.1.0\",\"transport\":[\"s"
    "erial\"],\"baud\":[115200]},\"capabilities\":{\"motors\":1,\"encoders\":1,\"imu\":true,\"pid_controllers\":[0],\"tuning\":false,\"calibr"
    "ation\":false},\"schemas\":[{\"id\":1,\"name\":\"imu\",\"group\":\"attitude\",\"rate_hz\":25,\"fields\":[{\"key\":\"Qw\",\"label\":\"Qw\",\"type\":"
    "\"f32\",\"unit\":\"\"},{\"key\":\"Qx\",\"label\":\"Qx\",\"type\":\"f32\",\"unit\":\"\"},{\"key\":\"Qy\",\"label\":\"Qy\",\"type\":\"f32\",\"unit\":\"\"},{\"key"
    "\":\"Qz\",\"label\":\"Qz\",\"type\":\"f32\",\"unit\":\"\"},{\"key\":\"Roll\",\"label\":\"Roll\",\"type\":\"f32\",\"unit\":\"deg\"},{\"key\":\"Pitch\",\"labe"
    "l\":\"Pitch\",\"type\":\"f32\",\"unit\":\"deg\"},{\"key\":\"Yaw\",\"label\":\"Yaw\",\"type\":\"f32\",\"unit\":\"deg\"},{\"key\":\"Ax\",\"label\":\"Ax\",\"ty"
    "pe\":\"f32\",\"unit\":\"g\"},{\"key\":\"Ay\",\"label\":\"Ay\",\"type\":\"f32\",\"unit\":\"g\"},{\"key\":\"Az\",\"label\":\"Az\",\"type\":\"f32\",\"unit\":\"g\""
    "},{\"key\":\"Gx\",\"label\":\"Gx\",\"type\":\"f32\",\"unit\":\"deg/s\"},{\"key\":\"Gy\",\"label\":\"Gy\",\"type\":\"f32\",\"unit\":\"deg/s\"},{\"key\":\"Gz"
    "\",\"label\":\"Gz\",\"type\":\"f32\",\"unit\":\"deg/s\"},{\"key\":\"Rate\",\"label\":\"Rate\",\"type\":\"u16\",\"unit\":\"Hz\"}]},{\"id\":2,\"name\":\"pid"
    "0\",\"group\":\"controller\",\"rate_hz\":25,\"fields\":[{\"key\":\"Target\",\"label\":\"Target\",\"type\":\"f32\",\"unit\":\"rpm\"},{\"key\":\"Actua"
    "l\",\"label\":\"Actual\",\"type\":\"f32\",\"unit\":\"rpm\"},{\"key\":\"Error\",\"label\":\"Error\",\"type\":\"f32\",\"unit\":\"rpm\"},{\"key\":\"P\",\"lab"
    "el\":\"P\",\"type\":\"f32\",\"unit\":\"permille\"},{\"key\":\"I\",\"label\":\"I\",\"type\":\"f32\",\"unit\":\"permille\"},{\"key\":\"D\",\"label\":\"D\",\"t"
    "ype\":\"f32\",\"unit\":\"permille\"},{\"key\":\"Output\",\"label\":\"Output\",\"type\":\"f32\",\"unit\":\"permille\"}]},{\"id\":3,\"name\":\"motor\","
    "\"group\":\"actuator\",\"rate_hz\":25,\"fields\":[{\"key\":\"Left_Speed\",\"label\":\"Left Speed\",\"type\":\"f32\",\"unit\":\"rpm\"},{\"key\":\"Le"
    "ft_PWM\",\"label\":\"Left PWM\",\"type\":\"i16\",\"unit\":\"permille\"},{\"key\":\"Left_Count\",\"label\":\"Left Count\",\"type\":\"i32\",\"unit\":"
    "\"count\"}]},{\"id\":4,\"name\":\"system\",\"group\":\"telemetry\",\"rate_hz\":1,\"fields\":[{\"key\":\"Uptime\",\"label\":\"Uptime\",\"type\":\"u3"
    "2\",\"unit\":\"ms\"},{\"key\":\"State\",\"label\":\"State\",\"type\":\"enum\",\"unit\":\"\",\"enum\":[{\"value\":0,\"label\":\"Ok\"},{\"value\":2,\"labe"
    "l\":\"NoSample\"},{\"value\":3,\"label\":\"NoI2C\"},{\"value\":5,\"label\":\"WhoAmI\"},{\"value\":7,\"label\":\"Config\"},{\"value\":8,\"label\":"
    "\"Calibration\"}]},{\"key\":\"Fault\",\"label\":\"Fault\",\"type\":\"bool\",\"unit\":\"\"}]}]}";

#endif
