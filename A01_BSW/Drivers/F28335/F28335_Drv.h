/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_Drv.h
 * @brief F28335 计时、ADC 与旋变采集、六相 ePWM 输出及跳闸读取接口。
 */

#ifndef F28335_DRV_H
#define F28335_DRV_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { PE_RDC_OK, PE_RDC_STALE, PE_RDC_TIMEOUT, PE_RDC_OVERRUN } Enum_RDC_Status;
/* AD2S1210 正常模式帧尾。D7..D0 高有效，见 Rev. B 表 26。 */
enum {
    PE_RDC_PARITY = 0x01, PE_RDC_PHASE = 0x02, PE_RDC_RATE = 0x04, PE_RDC_LOT = 0x08,
    PE_RDC_DOS_MISMATCH = 0x10, PE_RDC_DOS_RANGE = 0x20, PE_RDC_LOS = 0x40, PE_RDC_CLIP = 0x80
};
typedef struct {
    uint32_t IRQ_Time; /* Timer 2 入口时标，μs，与名义采样时基分开 */
    uint16_t ADC[12]; /* ADCRESULT0..11 去掉低四位，仅 is_ADC_Ready 时可读 */
    uint16_t Pos_Word;        /* 24 位帧的前 16 位 */
    uint16_t RDC_Flt;            /* 帧尾 8 位，仅在 PE_RDC_OK 时有效 */
    Enum_RDC_Status e_Pos_Status; /* 仅反映传输，PE_RDC_OK 时仍须判断设备故障字和位置步进。 */
    uint16_t Trip_Phs_Mask;          /* 六个 OST 锁存位，顺序 A B C U V W */
    bool is_ADC_Ready, is_PWM_Inhibited; /* 本轮 ADC 已取数、MCU 片内强制禁止已回读，分别有效 */
    bool is_Bus_Off;
} Struct_F28335_Raw;

/* eCAN 寄存器原码。MDL 低八位为 B0，C28x 的 char 宽度不参与线序。 */
typedef struct {
    uint32_t ID, Ctrl, MDL, Rx_us; /* 邮箱标识、控制字、低数据字及本次取帧时标（μs）。 */
} Struct_CAN_Rx;
typedef struct {
    Struct_CAN_Rx Slot[2];
    uint16_t Write, Read; /* 单写者递增序号，低位选槽，写读序号的无符号差为 2 时队列已满。 */
    uint32_t Lost, Overflow, Unstable; /* 硬件丢帧标志命中、软件满队列丢弃、复制中被覆盖的次数。 */
} Struct_CAN_FIFO;
typedef struct { uint32_t MDL, MDH; } Struct_CAN_Data;
enum { PE_CAN_E0, PE_CAN_E1, PE_CAN_F0, PE_CAN_F1, PE_CAN_F2, PE_CAN_F3, PE_CAN_F4, PE_CAN_COUNT };

/**
 * @brief 配置 eCAN-A 位时序、收发邮箱和接收中断。
 *
 * @retval true   配置握手完成，收发邮箱已启用。
 * @retval false  进入或退出配置模式超时。
 */
bool F28335_CAN_Init(void);

/**
 * @brief 由接收中断将稳定的邮箱原码写入双槽队列。
 *
 * @param[in,out]  Rx     中断写入、后台消费的接收队列
 * @param[in]      Rx_us  接收中断入口时刻，μs
 *
 * @pre 中断独占写索引，后台独占读索引。
 * @post 先复制帧再更新写索引。满队列只累计溢出，重读覆盖帧时重新取得时间戳。
 */
void F28335_CAN_Read(volatile Struct_CAN_FIFO *Rx, uint32_t Rx_us);

/**
 * @brief 向指定的反馈邮箱提交一次发送请求。
 *
 * @param[in]  Index  发送帧在邮箱映射表中的有效索引
 * @param[in]  Data   待写入邮箱的低、高数据字
 *
 * @retval true   已请求发送。
 * @retval false  邮箱仍忙或总线离线。
 *
 * @pre 后台独占发送邮箱，Index 在发送映射表内，Data 指向完整数据字。
 * @note 返回成功只说明已提交请求，不能据此判断总线传送完成。
 */
bool F28335_CAN_Send(uint16_t Index, const Struct_CAN_Data *Data);

/**
 * @brief 拼接两次 SPI 接收字并提取旋变位置字和故障字节。
 *
 * 两次接收各 12 位，先取位置字，再取低八位故障。
 *
 * @param[in,out]  Raw   板级原码帧及采集状态
 * @param[in]      High  先收到的 12 位数据
 * @param[in]      Low   后收到的 12 位数据
 */
static inline void F28335_RDC_Decode(Struct_F28335_Raw *Raw, uint16_t High, uint16_t Low)
{
    Raw->Pos_Word = (uint16_t)((High << 4) | ((Low & 0x0fffU) >> 8));
    Raw->RDC_Flt = Low & 0xffU;
}

/**
 * @brief 初始化板级采集和六相 ePWM 外设。
 *
 * @param[in]  Top  每个上下计数半周期的计数上限
 *
 * @retval true   时基与 ADC 参考源检查通过。
 * @retval false  周期计数、时基状态或参考源回读不符。
 *
 * @pre 全局中断关闭，TBCLKSYNC 为 0，当前配置要求 Top 为 7500。
 * @warning 入口先设置 GPIO 再核对时基，失败时不能假定寄存器保持原值。引脚切换由启动流程另行完成。
 */
bool F28335_Drv_Init(uint16_t Top);

/**
 * @brief 将 CPU Timer 2 递减计数转换为递增时标。
 *
 * @return 按 32 位无符号数回绕的微秒时标。
 */
uint32_t F28335_Timer_Read(void);

/**
 * @brief 将十二路低电平 GPIO 交给六组 ePWM。
 *
 * @pre 启动路径已关闭中断，确认首拍请求为关断且片内强制双低回读通过。
 * @see F28335_ePWM_Is_Inhibited
 */
void ePWM_GPIO_Init(void);

/**
 * @brief 核对六通道片内强制双低及死区旁路状态。
 *
 * @retval true   时基运行且六相均满足片内禁止条件。
 * @retval false  时基停钟或至少一相未通过回读。
 *
 * @pre 回读期间独占相关寄存器，避免与 PWM 更新交错。
 * @warning 只核对 MCU 内部状态，外部驱动器和功率器件的实际电平需另行测量。
 */
bool F28335_ePWM_Is_Inhibited(void);

/**
 * @brief 在 PWM 中断入口采集 ADC、旋变和保护状态。
 *
 * @param[out]  Raw  板级原码帧及采集状态
 *
 * @pre 外设已完成初始化，当前中断独占采集缓冲区。
 * @post 仅在 is_ADC_Ready 时使用 ADC 数组，仅在 e_Pos_Status 为 PE_RDC_OK 时使用旋变数据。
 * @note IRQ_Time 记录中断入口微秒时标，采样时刻由产品层另行构造。
 *       旋变通信异常仍尝试读取 ADC。两路结果分别判断，出口复位 ADC 序列并清本拍触发标志。
 */
void F28335_Drv_Acquire(Struct_F28335_Raw *Raw);

/**
 * @brief 依次读取六相 OST 锁存且保留硬件标志。
 *
 * @return 低六位依次对应 A、B、C、U、V、W。
 */
uint16_t F28335_TZ_Read(void);

/**
 * @brief 强制六相上下输出为低并旁路死区。
 *
 * @param[in]  is_Normal_Off  是否按正常停机路径清比较值
 *
 * @post 保留已有 OST 锁存。普通关断时仅在未见跳闸的情况下继续清比较值。
 * @note 软件禁止与硬件跳闸分别记录。
 */
void F28335_ePWM_Inhibit(bool is_Normal_Off);

/**
 * @brief 轮换两桥同序相的自举请求。
 *
 * @pre PWM 中断已确认自举许可并独占六相寄存器。
 * @post 周期配置不符时重新强制禁止，轮换完成后推进相序。
 * @warning 与正常 PWM 写入一样，调用方必须在出口复核 OST。
 */
void F28335_ePWM_Boot(void);

/**
 * @brief 提交六相比较影子值并安排过零解除连续强制。
 *
 * @param[in]  Cmp  按 ABCUVW 顺序排列的六相比较计数
 *
 * @pre PWM 中断独占六相计数，调用方已完成许可判断和分桥量化。
 * @post 比较值达到或超过对应周期时整组禁止。写入中途检测到跳闸时停止后续比较值写入。
 * @warning 六相写入并非原子操作。返回后立即复核 OST，跳闸时执行整组禁止。
 */
void ePWM_Cmp_Write(const uint16_t Cmp[6]);

#endif
