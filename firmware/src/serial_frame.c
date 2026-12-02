/*
 * serial_frame.c —— 经 USB-Serial/JTAG 接收整帧并刷屏（R1.4.0-pc）
 *
 * 与 frame_upload_handler 的关系：
 *   两者收的是同一种 body（16B 头 + 2bpp 载荷），校验分支逐条对齐，
 *   落点都走 frame_blob_begin/append/commit_display，刷屏都经过同一个
 *   帧缓冲互斥量。区别只有"字节从哪来"：那边是 httpd_req_recv，这边是
 *   USB-JTAG 的 RX FIFO。
 *
 * 为什么用 LL 层而不是 usb_serial_jtag_driver_install：
 *   本工程的 console 就是 USB-Serial/JTAG（CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y），
 *   驱动已被 console 占用，再 install 会返回 ESP_ERR_INVALID_STATE。
 *   console 只往 TX 写、不消费 RX，所以直接读 LL 的 RX FIFO 是安全的。
 *
 * FIFO 只有 64 字节，所以传输期间用短忙等（100 µs）而不是 vTaskDelay(1)，
 * 否则 10 ms 的 tick 间隔里 FIFO 会溢出丢字节。空闲时照常睡。
 */

#include "serial_frame.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_system.h"

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "hal/usb_serial_jtag_ll.h"

#include "epd_drv.h"
#include "frame.h"
#include "netif_ap.h"
#include "power.h"
#include "settings.h"
#include "version.h"

#define TAG_SF "sdframe"
#define SF_MAX_LEN (128u * 1024u)   /* 合法载荷上限（768x552=105984，留余量） */

/* ---------------------------------------------------------------- CRC */

/* 与 frame.c 的 crc16_update 同算法：CRC-16/CCITT-FALSE，poly 0x1021，init 0xFFFF。
   黄金向量 "123456789" -> 0x29B1。 */
static uint16_t sf_crc16_update(uint16_t crc, const uint8_t *d, size_t n)
{
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ---------------------------------------------------------------- 状态机 */

typedef enum { ST_MAGIC0, ST_MAGIC1, ST_HEAD, ST_BODY, ST_CMD } sf_state_t;

static sf_state_t s_st = ST_MAGIC0;
static uint8_t    s_hdr[FRAME_HDR_LEN];
static uint32_t   s_hn;          /* 头已收字节数 */
static uint32_t   s_len;         /* 本条载荷长度 */
static uint32_t   s_off;         /* 载荷已收 */
static uint16_t   s_crc;         /* 累计 CRC */
static uint16_t   s_crc_hdr;     /* 头里声明的 CRC */
static uint16_t   s_w, s_h;
/* 上一次收到字节的时刻。BODY 段是 100 µs 忙等（FIFO 只有 64 B，睡 1 tick
 * 就会溢出丢数据），所以必须靠这个时间戳兜底：字节断了就立刻退出，
 * 否则状态机会永远卡在等载荷里，把 IDLE 任务饿死触发 task_wdt。 */
static int64_t    s_last_rx_us;

/* 文本命令行缓冲：'!' 开头，'\n' 结尾。只在 ST_MAGIC0 时识别 '!'，
 * 所以不会和 2bpp 载荷抢字节（载荷只在 ST_BODY 段消费）。 */
#define SF_CMD_MAX 96
static char     s_cmd[SF_CMD_MAX];
static uint32_t s_cn;

static void sf_reset(void)
{
    s_st = ST_MAGIC0;
    s_hn = 0;
    s_off = 0;
    s_len = 0;
}

static void sf_error(const char *why)
{
    /* 已经 begin 过就必须 abort，否则帧锁永远不释放，网页传图会一直 busy */
    if (s_st == ST_BODY) frame_blob_abort();
    printf("\r\nSF:ERR %s\r\n", why);
    sf_reset();
}

/* 收完载荷：比对 CRC -> 提交 -> 同步刷屏 */
static void sf_finish(void)
{
    if (s_crc != s_crc_hdr) {
        char b[48];
        snprintf(b, sizeof(b), "crc %04X!=%04X", s_crc, s_crc_hdr);
        sf_error(b);
        return;
    }

    int64_t t0 = esp_timer_get_time() / 1000;
    int r = frame_blob_commit_display(s_w, s_h);   /* 内含 scr_flush + 显示 + 解锁 */
    int64_t dt = esp_timer_get_time() / 1000 - t0;

    if (r == 0) {
        printf("\r\nSF:OK %ux%u %uB %lldms\r\n", (unsigned)s_w, (unsigned)s_h,
               (unsigned)s_len, (long long)dt);
    } else {
        printf("\r\nSF:ERR display=%d\r\n", r);
    }
    sf_reset();
}

static void sf_head_done(void)
{
    if (s_hdr[0] != FRAME_MAGIC0 || s_hdr[1] != FRAME_MAGIC1) {
        sf_error("magic");
        return;
    }
    /* 只接受 fmt=1（768x552）。fmt=2 的原生 800x600 档已在 R1.2.2 下线，
       HTTP 侧虽仍判版本号，但 epd_frame_geom_ok 会拒收，这里直接对齐。 */
    if (s_hdr[2] != FRAME_FMT_VERSION) {
        sf_error("version");
        return;
    }

    uint16_t w   = (uint16_t)((s_hdr[4] << 8) | s_hdr[5]);
    uint16_t h   = (uint16_t)((s_hdr[6] << 8) | s_hdr[7]);
    uint32_t len = ((uint32_t)s_hdr[8] << 24) | ((uint32_t)s_hdr[9] << 16) |
                   ((uint32_t)s_hdr[10] << 8) | (uint32_t)s_hdr[11];
    uint16_t crc_hdr = (uint16_t)((s_hdr[12] << 8) | s_hdr[13]);

    if ((w & 3u) || len != (uint32_t)(w / 4u) * (uint32_t)h) {
        sf_error("len mismatch");
        return;
    }
    if (len == 0 || len > SF_MAX_LEN) {
        sf_error("len range");
        return;
    }
    if (!epd_frame_geom_ok(w, h, len)) {
        sf_error("geometry");
        return;
    }

    if (frame_blob_begin() != 0) {   /* 上一帧还在刷，取锁失败 */
        sf_error("busy");
        return;
    }
    /* scratch 里的布局与 HTTP 路径一致：头在最前，载荷紧随其后 */
    if (frame_blob_append(s_hdr, FRAME_HDR_LEN) != 0) {
        sf_error("flash");
        return;
    }

    s_w = w;
    s_h = h;
    s_len = len;
    s_off = 0;
    s_crc = 0xFFFF;
    s_crc_hdr = crc_hdr;
    s_st = ST_BODY;
    s_last_rx_us = esp_timer_get_time();
    power_activity();   /* 传输期间不许空闲休眠 */
}

/* ---------------------------------------------------------------- 文本命令
 *
 * 协议：'!' + ASCII 命令 + '\n'（'\r' 忽略）。
 *   !SW:<ssid>|<pass>   保存上游 WiFi → 打开 net_on → 立刻重连
 *   !STA                用已保存的网络重连
 *   !INFO               打印版本 / AP SSID / STA 状态
 *   !PING               存活探测
 *
 * 用文本而不用二进制帧：配置是一次性动作，可读性比带宽重要，
 * 出错时能直接从串口尾巴看出挂在哪一步。
 * '!' 只在 ST_MAGIC0 识别，因此不会和 2bpp 载荷抢字节。
 */
static void sf_cmd_wifi(const char *arg)
{
    char ssid[SETT_SSID_MAX] = {0};
    char pass[SETT_PASS_MAX] = {0};
    const char *bar = strchr(arg, '|');

    if (!bar) { printf("\r\nSW:ERR format=!SW:ssid|pass\r\n"); return; }
    size_t sl = (size_t)(bar - arg);
    if (sl == 0 || sl >= SETT_SSID_MAX) { printf("\r\nSW:ERR ssid_len\r\n"); return; }
    memcpy(ssid, arg, sl);
    strlcpy(pass, bar + 1, sizeof(pass));

    esp_err_t e = settings_wifi_add(ssid, pass);
    if (e != ESP_OK) { printf("\r\nSW:ERR add=%d\r\n", (int)e); return; }
    settings_set_net(1);
    netif_sta_reconnect();
    printf("\r\nSW:OK ssid=%s pass_len=%u\r\n", ssid, (unsigned)strlen(pass));
}

/*
 * !EPD —— 面板侧硬诊断。
 *
 * BUSY 一直读 0 是本项目最容易误判的故障：日志只有 `BUSY timeout, BUSY=0`
 * 和 `display=-1`，屏一动不动。它有三种完全不同的成因，症状却一模一样：
 *   a) 面板真在刷（等就行）
 *   b) BUSY 线没接 / 接错脚 → 引脚浮空，读数毫无意义
 *   c) GPIO 档位选错 → 驱动在读写根本不相干的脚
 *
 * 光看电平区分不了，所以这里做「上下拉探针」：浮空脚会被内部上下拉拉动，
 * 被面板或外部电路驱动的脚推不动。up != dn 就是没接线。
 */
static void sf_cmd_epd(void)
{
    const pin_cfg_t *p = settings_pins();
    const moink_settings_t *s = settings_get();
    const epd_profile_t *pr = epd_profile();
    const int io = p->v[PIN_IDX_BUSY];

    gpio_set_pull_mode(io, GPIO_FLOATING);
    esp_rom_delay_us(3000);
    int v_float = gpio_get_level(io);

    gpio_set_pull_mode(io, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(3000);
    int v_up = gpio_get_level(io);

    gpio_set_pull_mode(io, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(3000);
    int v_dn = gpio_get_level(io);

    gpio_set_pull_mode(io, GPIO_FLOATING);   /* 还原 epd_init 的配置 */

    printf("\r\nEPD: preset=%u panel=%u geom=%ux%u buf=%u sleep=%us\r\n",
           (unsigned)s->gpio_preset, (unsigned)s->panel,
           (unsigned)pr->w, (unsigned)pr->h, (unsigned)pr->buf_len,
           (unsigned)s->sleep_s);
    printf("EPD: SCK=%u MOSI=%u CS=%u DC=%u RST=%u BUSY=%u ADC=%u WAKE=%u\r\n",
           (unsigned)p->v[PIN_IDX_SCK], (unsigned)p->v[PIN_IDX_MOSI],
           (unsigned)p->v[PIN_IDX_CS], (unsigned)p->v[PIN_IDX_DC],
           (unsigned)p->v[PIN_IDX_RST], (unsigned)io,
           (unsigned)p->v[PIN_IDX_ADC], (unsigned)p->v[PIN_IDX_WAKE]);
    printf("EPD: busy float=%d up=%d dn=%d -> %s\r\n", v_float, v_up, v_dn,
           (v_up != v_dn) ? "FLOATING(线没接或接错脚)"
                          : "DRIVEN(有外部驱动)");
}

/*
 * !PROBE —— 扫 GPIO0..10，判断每个脚是「被外部驱动」还是「浮空」。
 *
 * 目的：屏幕到底接在哪组脚上，光看配置表是猜的，探针是量的。
 * 方法：同一个脚分别加内部上拉 / 下拉，各读一次。
 *   两次读数不同 → 脚浮空（外面没东西，或串了电阻后无源）
 *   两次读数相同 → 有外部驱动（面板的 BUSY 输出、上拉电阻、外设芯片都会推住它）
 * 跳过 GPIO2（自锁 MOS，动了会断电）、GPIO11..17（flash）、18/19（USB）。
 */
static void sf_cmd_probe(void)
{
    char line[128];
    int  n = 0;

    printf("\r\nPROBE: 扫描 GPIO0..10（跳过 2=自锁）\r\n");
    for (int io = 0; io <= 10; io++) {
        if (io == PIN_SELF_LOCK) continue;

        gpio_config_t in = {
            .pin_bit_mask = (1ULL << io),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&in);

        gpio_set_pull_mode(io, GPIO_FLOATING);
        esp_rom_delay_us(1500);
        int v_f = gpio_get_level(io);

        gpio_set_pull_mode(io, GPIO_PULLUP_ONLY);
        esp_rom_delay_us(1500);
        int v_u = gpio_get_level(io);

        gpio_set_pull_mode(io, GPIO_PULLDOWN_ONLY);
        esp_rom_delay_us(1500);
        int v_d = gpio_get_level(io);

        gpio_set_pull_mode(io, GPIO_FLOATING);

        n += snprintf(line + n, sizeof(line) - (size_t)n, " %2d:%d%d%d%s", io,
                      v_f, v_u, v_d, (v_u == v_d) ? "*" : "");
        if (n > 100) { printf("PROBE:%s\r\n", line); n = 0; line[0] = '\0'; }
    }
    if (n) printf("PROBE:%s\r\n", line);
    printf("PROBE: 格式 io:浮动 上拉 下拉，带 * = 有外部驱动\r\n");

    /* 探针把所有脚改成了输入，必须把 SPI/控制脚恢复，否则下帧刷不出去。
     * epd_init 会先配好 GPIO 再尝试 spi_bus_initialize；已初始化时那步返回
     * ESP_ERR_INVALID_STATE，不影响前面的引脚恢复。 */
    epd_init();
    printf("PROBE: 完（引脚已恢复）\r\n");
}

/*
 * !BUSTEST —— 先给面板一个硬复位，再量 BUSY。
 *
 * 为什么必须先复位：EPD 控制器进过 deep sleep（0x07/0xA5）之后，它的所有
 * 输出脚都是高阻，BUSY 看上去和「线没接」一模一样。硬复位是唯一能把它
 * 叫醒的方式。复位后仍然浮空，才能判定面板不在总线上。
 *
 * 判据：
 *   DRIVEN  → 面板在，BUSY 被它推住。屏不亮就是初始化参数/供电问题。
 *   FLOATING→ 面板不在（没插、排线没压紧、或 BUSY 那根断了）。
 */
static void sf_cmd_bustest(void)
{
    const pin_cfg_t *p = settings_pins();
    const int rst  = p->v[PIN_IDX_RST];
    const int busy = p->v[PIN_IDX_BUSY];

    /* 硬复位：20ms 准备 → RST 低 40ms → 释放 → 50ms 稳定（同 epd_reset） */
    gpio_set_level(rst, 0);
    vTaskDelay(pdMS_TO_TICKS(40));
    gpio_set_level(rst, 1);
    vTaskDelay(pdMS_TO_TICKS(60));

    gpio_set_pull_mode(busy, GPIO_FLOATING);
    esp_rom_delay_us(2000);
    int v_f = gpio_get_level(busy);
    gpio_set_pull_mode(busy, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(2000);
    int v_u = gpio_get_level(busy);
    gpio_set_pull_mode(busy, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(2000);
    int v_d = gpio_get_level(busy);
    gpio_set_pull_mode(busy, GPIO_FLOATING);

    printf("\r\nBUSTEST: rst=%d busy=%d after-reset float=%d up=%d dn=%d -> %s\r\n",
           rst, busy, v_f, v_u, v_d,
           (v_u != v_d) ? "FLOATING(面板不在总线上)"
                        : "DRIVEN(面板在，BUSY 被驱动)");
    printf("BUSTEST: 现在 %.1f s 后再量一次（看它会不会自己变忙）\r\n", 0.5);
    vTaskDelay(pdMS_TO_TICKS(500));
    printf("BUSTEST: busy now=%d\r\n", gpio_get_level(busy));
}

/*
 * !BUSYMON —— 复位后连续采样 BUSY 5 秒，画出电平轨迹。
 *
 * 判据（BUSY 开漏 + 内部上拉）：
 *   1 1 1 0 0 0 ... 0 1  → 面板在，先拉低忙一阵再释放，正常
 *   全程 1               → 没东西拉低它：面板没接、或 BUSY 那根没通
 *   全程 0               → 被一直按住，面板卡死或短路
 * 这一条比单次读数可靠得多，因为浮空残留只会影响一次读，画连续轨迹就露馅。
 */
static void sf_cmd_busymon(void)
{
    const pin_cfg_t *p = settings_pins();
    const int rst  = p->v[PIN_IDX_RST];
    const int busy = p->v[PIN_IDX_BUSY];

    gpio_set_pull_mode(busy, GPIO_PULLUP_ONLY);

    gpio_set_level(rst, 0);
    vTaskDelay(pdMS_TO_TICKS(40));
    gpio_set_level(rst, 1);

    char trace[220];
    int  n = 0, lows = 0, edges = 0, prev = -1;

    for (int i = 0; i < 250; i++) {          /* 250 x 20 ms = 5 s */
        int v = gpio_get_level(busy);
        if (v == 0) lows++;
        if (prev >= 0 && v != prev) edges++;
        prev = v;
        if (n < (int)sizeof(trace) - 2) trace[n++] = (char)('0' + v);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    trace[n] = '\0';

    printf("\r\nBUSYMON: busy=%d rst=%d lows=%d/250 edges=%d\r\n", busy, rst, lows, edges);
    printf("BUSYMON: %s\r\n", trace);
    printf("BUSYMON: %s\r\n",
           (lows == 0) ? "全程高 -> 没有东西拉低 BUSY（面板没接/断线）"
                       : ((edges == 0) ? "一直低 -> 卡忙"
                                       : "有跳变 -> 面板在响应"));
    gpio_set_pull_mode(busy, GPIO_PULLUP_ONLY);   /* 与 epd_init 保持一致 */
}

/*
 * !RSTSCAN —— 逐个引脚当 RST 打复位脉冲，看谁能把别人拉低。
 *
 * 原理：EPD 控制器在 RST 下降沿后进入初始化，并把 BUSY 拉低一段时间。
 * 所以「脉冲脚 X → 引脚 Y 变 0」这一对，就说明 X=RST、Y=BUSY。
 * 全部脚同时开内部上拉做基线：浮空脚读 1，被面板推低的脚读 0。
 *
 * 这条命令的意义：不必再信任何一方的接线描述，直接量出来。
 * 跳过 GPIO2（自锁，动了会断电）、GPIO8/9（strapping）、11..17（flash）、18/19（USB）。
 */
static void sf_cmd_rstscan(void)
{
    static const int cand[] = { 0, 1, 3, 4, 5, 6, 7, 10 };
    const int NC = (int)(sizeof(cand) / sizeof(cand[0]));
    char base[64];
    int  n = 0;

    /* 全部候选脚：输入 + 上拉 */
    for (int i = 0; i < NC; i++) {
        gpio_config_t in = {
            .pin_bit_mask = (1ULL << cand[i]),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&in);
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    n = 0;
    for (int i = 0; i < NC; i++)
        n += snprintf(base + n, sizeof(base) - (size_t)n, "%d", gpio_get_level(cand[i]));
    printf("\r\nRSTSCAN: 引脚 ");
    for (int i = 0; i < NC; i++) printf("%d%s", cand[i], i + 1 < NC ? "," : "");
    printf("  基线(全上拉)=%s\r\n", base);

    int found = 0;
    for (int r = 0; r < NC; r++) {
        int rp = cand[r];

        /* 该脚当 RST：输出低 40 ms → 高，然后放回输入+上拉 */
        gpio_set_direction(rp, GPIO_MODE_OUTPUT);
        gpio_set_level(rp, 0);
        vTaskDelay(pdMS_TO_TICKS(40));
        gpio_set_level(rp, 1);
        vTaskDelay(pdMS_TO_TICKS(5));

        gpio_config_t in = {
            .pin_bit_mask = (1ULL << rp),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&in);

        /* 复位后 30 ms 内采三次，看谁被拉低 */
        char hits[48];
        int  hn = 0;
        hits[0] = '\0';
        for (int round = 0; round < 3; round++) {
            vTaskDelay(pdMS_TO_TICKS(10));
            for (int i = 0; i < NC; i++) {
                if (cand[i] == rp) continue;
                if (gpio_get_level(cand[i]) == 0) {
                    char tag[12];
                    snprintf(tag, sizeof(tag), " %d", cand[i]);
                    if (strstr(hits, tag) == NULL && hn < (int)sizeof(hits) - 4)
                        hn += snprintf(hits + hn, sizeof(hits) - (size_t)hn, "%s", tag);
                }
            }
        }
        if (hn > 0) {
            printf("RSTSCAN: RST=%d 脉冲后这些脚被拉低:%s  <= 命中\r\n", rp, hits);
            found++;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    printf("RSTSCAN: %s\r\n", found ? "有命中，上面就是 RST/BUSY 实际接线"
                                   : "无命中：脉冲任何脚都没有脚响应（面板不在总线上）");
    epd_init();   /* 恢复 SPI 引脚 */
    printf("RSTSCAN: 完（引脚已恢复）\r\n");
}

/*
 * !GPIO:n —— 切 GPIO 预设并重启（n = 0 默认 / 1 排线 / 2 整合板）。
 *
 * 引脚表只在启动时生效（SPI 总线绑定在固定 IO 上，运行中不能重映射），
 * 所以必须重启。意义：不用猜接线，直接把三档各跑一遍真实刷屏，
 * 哪档能让 BUSY 被拉低、刷新耗时到十几秒，哪档就是实际接线。
 */
static void sf_cmd_gpio(const char *arg)
{
    int n = atoi(arg);
    if (n < 0 || n >= GPIO_PRESET_NPRESET) {
        printf("\r\nGPIO:ERR 只接受 0/1/2（0 默认 1 排线 2 整合板）\r\n");
        return;
    }
    esp_err_t e = settings_set_gpio((uint8_t)n, NULL);
    if (e != ESP_OK) { printf("\r\nGPIO:ERR set=%d\r\n", (int)e); return; }

    const pin_cfg_t *p = PIN_PRESETS + n;
    printf("\r\nGPIO:OK preset=%d SCK=%u MOSI=%u CS=%u DC=%u RST=%u BUSY=%u 重启中...\r\n",
           n, (unsigned)p->v[PIN_IDX_SCK], (unsigned)p->v[PIN_IDX_MOSI],
           (unsigned)p->v[PIN_IDX_CS], (unsigned)p->v[PIN_IDX_DC],
           (unsigned)p->v[PIN_IDX_RST], (unsigned)p->v[PIN_IDX_BUSY]);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

/*
 * !PANEL:<0|1> —— 切屏画像并重启。0 = A0（768x552 隔行半屏），1 = A1（JD79665 完整序列）。
 * 华为拆机 JD79665AA 应选 1；A1 的 refresh 自带「BUSY 假释放 → 补等 14 s」的兜底，
 * 在 BUSY 不可信时也能把整帧刷完。
 */
static void sf_cmd_panel(const char *arg)
{
    int n = atoi(arg);
    if (n < 0 || n >= EPD_PANEL_COUNT) {
        printf("\r\nPANEL:ERR 只接受 0(A0) / 1(A1)\r\n");
        return;
    }
    esp_err_t e = settings_set_panel((uint8_t)n);
    if (e != ESP_OK) { printf("\r\nPANEL:ERR set=%d\r\n", (int)e); return; }
    /* 运行时直接切 profile：SPI 与引脚不变，只有写帧方式与刷新窗不同，
       不必重启（重启会丢 BLIND / LOCK 这些临时状态，测试时很磨人）。 */
    epd_set_panel((epd_panel_t)n);
    printf("\r\nPANEL:OK panel=%d (%s) %ux%u %s write（免重启）\r\n",
           n, epd_panel_name((epd_panel_t)n),
           (unsigned)epd_profile()->w, (unsigned)epd_profile()->h,
           epd_profile()->linear ? "linear" : "interleaved");
}

/*
 * !FILL:<0|1|2|3> —— 固件内部把整帧填成单一色码后刷新。0=黑 1=白 2=黄 3=红。
 *
 * 目的：彻底绕开 PC 端的图像预处理（fit_to_canvas 会把图等比缩进 552x768
 * 竖版画布，横图在 contain 模式下必然留白），也绕开 106 KB 的串口传输。
 * 屏上是否整屏变色，只取决于驱动与接线，是判断「映射对不对」最干净的一刀。
 */
static void sf_cmd_fill(const char *arg)
{
    int code = atoi(arg);
    if (code < 0 || code > 3) {
        printf("\r\nFILL:ERR 只接受 0(黑) 1(白) 2(黄) 3(红)\r\n");
        return;
    }

    const epd_profile_t *pr = epd_profile();
    uint32_t total = pr->buf_len;
    uint8_t byte = (uint8_t)(code | (code << 2) | (code << 4) | (code << 6));

    if (frame_blob_begin() != 0) {
        printf("\r\nFILL:ERR 帧锁被占（有别的刷屏在跑）\r\n");
        return;
    }

    static uint8_t chunk[1024];
    memset(chunk, byte, sizeof(chunk));
    for (uint32_t left = total; left > 0;) {
        uint32_t m = (left > sizeof(chunk)) ? (uint32_t)sizeof(chunk) : left;
        if (frame_blob_append(chunk, (int)m) != 0) {
            frame_blob_abort();
            printf("\r\nFILL:ERR append\r\n");
            return;
        }
        left -= m;
    }

    printf("\r\nFILL:%d 填满 %lu 字节，开始刷屏…\r\n", code, (unsigned long)total);
    int r = frame_blob_commit_display(pr->w, pr->h);
    printf("FILL:done r=%d （0 成功）\r\n", r);
}

/*
 * !BLIND:<ms> —— 设置盲等刷新时长；!BLIND:0 关闭。
 * 设完照常发帧，refresh 阶段不再读 BUSY，固定等 ms 毫秒。
 * 判据：盲等后屏面变了 = SPI 通路通，问题只在 BUSY；屏面纹丝不动 = 数据通路没通。
 */
static void sf_cmd_blind(const char *arg)
{
    int ms = atoi(arg);
    if (ms < 0) { printf("\r\nBLIND:ERR\r\n"); return; }
    epd_set_blind_ms((uint32_t)ms);
    if (ms == 0) {
        printf("\r\nBLIND:OFF（恢复按 BUSY 判定）\r\n");
    } else {
        printf("\r\nBLIND:OK %d ms（refresh 忽略 BUSY，固定等这么久；发帧即可）\r\n", ms);
    }
}

/*
 * !LOCK:<0|1> —— 手动驱动自锁脚 GPIO2。
 *
 * 整合板/排线接法下面板 VCC 常从自锁 MOS 的漏极取电：MOS 栅极 = GPIO2，
 * 拉高导通、拉低断电。而 power_lock_boot() 在 USB 供电时把 s_lock_want
 * 置 0 → GPIO2 输出低 → MOS 断开 → 面板一根电都没有，表现就是总线全浮空、
 * BUSY 恒高、盲刷整屏不动。这条命令用来绕过供电判据强制上电。
 */
static void sf_cmd_lock(const char *arg)
{
    int v = atoi(arg) ? 1 : 0;
    gpio_hold_dis((gpio_num_t)PIN_SELF_LOCK);
    gpio_set_direction((gpio_num_t)PIN_SELF_LOCK, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)PIN_SELF_LOCK, v);
    gpio_hold_en((gpio_num_t)PIN_SELF_LOCK);
    printf("\r\nLOCK:GPIO%d=%d %s\r\n", PIN_SELF_LOCK, v,
           v ? "（MOS 导通，面板若走自锁供电现在应上电；再跑 !EPD 看 BUSY）"
             : "（MOS 断开）");
}

/*
 * !BLINK:<io> —— 把某个 GPIO 打成 2 Hz 方波，持续 15 秒。
 * !LEVEL:<io> —— 读一次电平。
 *
 * 用途：接线到底通到哪一根，万用表蜂鸣档/LED 一段一段点过去最直接。
 * 固件这边负责把指定脚驱动起来，人那边只需要把表笔搭在排线对应焊盘上。
 * 不依赖面板是否响应，因此是「总线全浮空」时唯一还能往下走的验证手段。
 */
static void sf_cmd_blink(const char *arg)
{
    int io = atoi(arg);
    if (io < 0 || io > 10 || io == PIN_SELF_LOCK) {
        printf("\r\nBLINK:ERR 只接受 0..10（排除 2 自锁脚）\r\n");
        return;
    }
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << io),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&out);

    printf("\r\nBLINK:OK io=%d 2Hz 15s 开始（低 250ms 高 250ms），用表量这一根\r\n", io);
    for (int i = 0; i < 30; i++) {
        gpio_set_level(io, i & 1);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
    gpio_set_level(io, 0);
    printf("BLINK: 完 io=%d（引脚已复位为低）\r\n", io);
}

static void sf_cmd_level(const char *arg)
{
    int io = atoi(arg);
    if (io < 0 || io > 18) { printf("\r\nLEVEL:ERR io\r\n"); return; }
    printf("\r\nLEVEL: io=%d level=%d\r\n", io, gpio_get_level(io));
}

static void sf_cmd_run(const char *cmd)
{
    while (*cmd == ' ') cmd++;

    if (strncmp(cmd, "SW:", 3) == 0) { sf_cmd_wifi(cmd + 3); return; }
    if (strncmp(cmd, "GPIO:", 5) == 0) { sf_cmd_gpio(cmd + 5); return; }
    if (strncmp(cmd, "PANEL:", 6) == 0) { sf_cmd_panel(cmd + 6); return; }
    if (strncmp(cmd, "BLIND:", 6) == 0) { sf_cmd_blind(cmd + 6); return; }
    if (strncmp(cmd, "LOCK:", 5) == 0) { sf_cmd_lock(cmd + 5); return; }
    if (strncmp(cmd, "FILL:", 5) == 0) { sf_cmd_fill(cmd + 5); return; }
    if (strncmp(cmd, "BLINK:", 6) == 0) { sf_cmd_blink(cmd + 6); return; }
    if (strncmp(cmd, "LEVEL:", 6) == 0) { sf_cmd_level(cmd + 6); return; }
    if (strcmp(cmd, "EPD") == 0) { sf_cmd_epd(); return; }
    if (strcmp(cmd, "BUSTEST") == 0) { sf_cmd_bustest(); return; }
    if (strcmp(cmd, "BUSYMON") == 0) { sf_cmd_busymon(); return; }
    if (strcmp(cmd, "RSTSCAN") == 0) { sf_cmd_rstscan(); return; }
    if (strcmp(cmd, "PROBE") == 0) { sf_cmd_probe(); return; }
    if (strcmp(cmd, "STA") == 0) {
        netif_sta_reconnect();
        printf("\r\nSW:OK reconnect\r\n");
        return;
    }
    if (strcmp(cmd, "INFO") == 0) {
        printf("\r\nSW:OK ver=%s ap=%s sta=%s sta_ip=%s net=%u\r\n",
               MOINK_VERSION, netif_ap_ssid(),
               netif_sta_connected() ? "on" : "off", netif_sta_ip(),
               (unsigned)settings_get()->net_on);
        return;
    }
    if (strcmp(cmd, "PING") == 0) { printf("\r\nSW:PONG\r\n"); return; }
    printf("\r\nSW:ERR unknown=%s\r\n", cmd);
}

static void sf_byte(uint8_t b)
{
    switch (s_st) {
    case ST_MAGIC0:
        if (b == FRAME_MAGIC0) {
            s_st = ST_MAGIC1;
        } else if (b == '!') {
            s_cn = 0;               /* '!' 只在空闲态识别，不与载荷冲突 */
            s_st = ST_CMD;
        }
        break;

    case ST_CMD:
        if (b == '\n') {
            s_cmd[s_cn] = '\0';
            s_st = ST_MAGIC0;
            sf_cmd_run(s_cmd);
        } else if (b == '\r') {
            /* 忽略，兼容 CRLF 发送端 */
        } else if (s_cn < SF_CMD_MAX - 1) {
            s_cmd[s_cn++] = (char)b;
        } else {
            printf("\r\nSW:ERR cmd_too_long\r\n");
            s_st = ST_MAGIC0;
        }
        break;

    case ST_MAGIC1:
        if (b == FRAME_MAGIC1) {
            s_hdr[0] = FRAME_MAGIC0;
            s_hdr[1] = FRAME_MAGIC1;
            s_hn = 2;
            s_st = ST_HEAD;
        } else if (b != FRAME_MAGIC0) {
            s_st = ST_MAGIC0;
        }
        break;

    case ST_HEAD:
        s_hdr[s_hn++] = b;
        if (s_hn == FRAME_HDR_LEN) sf_head_done();
        break;

    case ST_BODY:
        /* 不应走到这里（BODY 段在 sf_feed 里批量处理） */
        break;
    }
}

static void sf_feed(const uint8_t *d, uint32_t n)
{
    uint32_t i = 0;
    while (i < n) {
        if (s_st == ST_BODY) {
            uint32_t room = s_len - s_off;
            uint32_t k = (n - i < room) ? (n - i) : room;
            s_crc = sf_crc16_update(s_crc, d + i, k);
            if (frame_blob_append(d + i, (int)k) != 0) {
                sf_error("flash write");
                return;
            }
            s_off += k;
            i += k;
            power_activity();
            if (s_off == s_len) sf_finish();
            continue;
        }
        sf_byte(d[i++]);
    }
}

/* ---------------------------------------------------------------- 任务 */

static void serial_frame_task(void *arg)
{
    (void)arg;
    static uint8_t rx[512];

    /* ★ 为什么不用 usb_serial_jtag_ll_read_rxfifo 轮询：
     * console（CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG）已经把驱动装好了，
     * 驱动里有一份中断搬运的环形缓冲。LL 轮询会和驱动抢 FIFO，而且
     * 读不到时只能靠 100 µs 忙等抢救 64 B FIFO —— 那个忙等不让出 CPU，
     * 连续 5 秒就饿死 IDLE，触发 task_wdt，整机开始每 5 秒刷一屏寄存器。
     *
     * 驱动接口读不到时阻塞在队列上，会主动让出 CPU，IDLE 照常运行；
     * 有数据时立刻返回，不用忙等，也不会因为睡一个 tick 而溢 FIFO。
     */
    /* ★ 两个坑，都踩过了：
     * 1) console（CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG）用的是 LL 直写，
     *    并没有 usb_serial_jtag_driver_install —— 所以 usb_serial_jtag_read_bytes()
     *    会 assert 直接 panic 重启（日志表现为 200 ms 一次的 RTC_SW_CPU_RST 循环）。
     * 2) LL 轮询读不到时不能靠 100 µs 忙等抢救 FIFO：那个忙等没有调度点，
     *    连续 5 秒就饿死 IDLE，task_wdt 每 5 秒刷一屏寄存器。
     *
     * 结论：LL 读 + 每轮无条件 vTaskDelay(1) 是唯一稳的组合。
     * 代价是 1 tick（10 ms）才读一次 FIFO，所以发送端必须按 tick 节拍限速
     * （PC 端 64 B / 11 ms），否则 64 B FIFO 溢出丢字节 → CRC 失败。
     */
    uint32_t spin = 0;
    int n_idle = 0;
    for (;;) {
        int got = 0;
        /* ★ 连续抽干 FIFO，而不是「一轮只读一次」。
         *
         * USB-JTAG 的 RX FIFO 物理上只有 64 字节，主机每 1 ms 最多推进
         * 64 字节（bulk 端点单包）。所以吞吐上限完全由「我们多久读一次」
         * 决定：原先每轮读一次 + vTaskDelay(1)（10 ms）⇒ 64 B / 10 ms =
         * 6.4 KB/s，106 KB 必然 18 秒。这里改成 200 µs 级轮询，上限抬到
         * USB 侧能给的水平；每 100 次（≈20 ms）仍强制让出一次喂 task_wdt。 */
        for (int k = 0; k < 64; k++) {
            uint32_t n = usb_serial_jtag_ll_read_rxfifo(rx, sizeof(rx));
            if (n == 0) break;
            got += (int)n;
            s_last_rx_us = esp_timer_get_time();
            sf_feed(rx, n);
        }

        if (got > 0) {
            /* 每轮只续一次命：sleep_s 默认 180 s，传帧期间不能让它睡过去 */
            power_activity();
            n_idle = 0;
        } else {
            n_idle++;
            if (s_st == ST_BODY && esp_timer_get_time() - s_last_rx_us > 3000000LL) {
                /* 收帧收到一半、对面却不再发了：立刻放弃，别把状态机留在 BODY */
                sf_error("rx timeout");
            }
        }

        /* 有活干：短忙等，尽快回来继续读；长空闲：真睡，把 CPU 让给 IDLE */
        if (got > 0 || n_idle < 3) {
            esp_rom_delay_us(200);
            if (++spin >= 100) {          /* ≈20 ms 让出一次，task_wdt 不会炸 */
                spin = 0;
                vTaskDelay(1);
            }
        } else {
            spin = 0;
            vTaskDelay(1);
        }
    }
}

void serial_frame_start(void)
{
    sf_reset();
    xTaskCreate(serial_frame_task, "sdframe", 4096, NULL, 6, NULL);
}
