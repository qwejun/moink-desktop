#ifndef MOINK_SERIAL_FRAME_H
#define MOINK_SERIAL_FRAME_H

/*
 * 串口收帧通道（R1.4.0-pc）。
 *
 * 目的：在没有任何无线链路的情况下，让电脑经 USB-Serial/JTAG 直接把一帧推上屏。
 * 帧格式与 POST /api/frame 的 body **完全一致**（16 字节头 + 2bpp 载荷），
 * 因此 pc 端与网页端共用同一套打包代码，不存在第二份契约。
 *
 * 传输是裸字节流，没有长度前缀框架，靠魔数 0xA5 0x5A 重同步：
 *   PC ---> [16B 头][105984B 载荷]
 *   设备 ---> "\r\nSF:OK 768x552 105984 B 12345 ms\r\n"
 *         或 "\r\nSF:ERR <reason>\r\n"
 *
 * 日志仍走同一个 USB-JTAG 的输出方向，PC 端按 "SF:" 前缀过滤即可。
 */

void serial_frame_start(void);

#endif
