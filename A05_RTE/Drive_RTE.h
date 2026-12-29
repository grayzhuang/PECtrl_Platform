/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file Drive_RTE.h
 * @brief 双三相整机的帧准入、速度分频、参数切换与执行请求交接接口。
 */

#ifndef DRIVE_RTE_H
#define DRIVE_RTE_H

#include "Drive_Ctrl.h"
#include "BSW_Service.h"

typedef enum { PE_EDIT, PE_DEFAULTS, PE_DISCARD, PE_APPLY, PE_SAVE, PE_SPEED_RATE, PE_PI_TUNE } Enum_Param_Calib_Action;
/* 后台发布 QUEUED，处理后返回 IDLE（草稿完成）、UNSUPPORTED（不支持保存）或 READY。
 * READY 由帧准入或在线 PI 出口采用后置 APPLIED。后台拒绝或准入撤销时置 DENIED。 */
typedef enum { PE_IDLE, PE_READY, PE_APPLIED, PE_DENIED, PE_UNSUPPORTED, PE_QUEUED } Enum_Param_Calib_Status;
/* 低两组各四位依次对应 MD、MQ、DD、DQ。 */
enum {
    PE_TUNE_CUR_KP = 0x000fU, PE_TUNE_CUR_KI = 0x00f0U, PE_TUNE_CUR = 0x00ffU,
    PE_TUNE_SPD_KP = 0x0100U, PE_TUNE_SPD_KI = 0x0200U, PE_TUNE_SPD = 0x0300U,
    PE_TUNE_PI = 0x03ffU, PE_TUNE_SPD_RATE = 0x0400U, PE_TUNE_RS = 0x0800U,
    PE_TUNE_ALL = 0x0fffU
};
typedef enum {
    PE_TUNE_OK, PE_TUNE_BUSY, PE_TUNE_BAD_VER, PE_TUNE_BAD_FIELD, PE_TUNE_BAD_VALUE,
    PE_TUNE_BAD_MODE, PE_TUNE_WAIT_SPD, PE_TUNE_WAIT_LIMIT, PE_TUNE_STOPPED, PE_TUNE_FAULT,
    PE_TUNE_MIGRATE_FAIL, PE_TUNE_CANCELLED, PE_TUNE_BAD_ID
} Enum_Tune_Reason;

typedef struct {
    Struct_Drive_Param Param[2];
    volatile uint16_t Active_Idx; /* 仅 ISR 翻转。拷贝实例时不保存区内地址。 */
} Struct_Param_Bank;

typedef struct {
    uint32_t Inst, ID, Base; /* 目标实例、请求号与编辑所依据的活动版本。 */
    bool is_Authorized;
    Enum_Param_Calib_Action e_Action;
    float Rs; /* 定子电阻，Ω。 */
    Struct_Axes Kp; /* 共差模四轴电流环比例增益，V/A。 */
    float Spd_Rate; /* PE_SPEED_RATE 只允许收紧转速给定斜率，(r/min)/s */
    uint16_t Field_Mask; /* 旧 EDIT 和 DEFAULTS 的零掩码选择电阻及四轴 Kp。 */
    Struct_Axes Ki; /* 连续积分增益，V/(A·s) */
    float Spd_Kp, Spd_Ki; /* N·m/(r/min)、N·m/((r/min)·s) */
} Struct_Param_Calib;
typedef struct {
    uint32_t ID, Base, Applied_Evt; /* Applied_Evt 记录实际采用拍，不能用它判定当前请求是否已经生效。 */
    volatile Enum_Param_Calib_Status e_Status;
    Struct_Param_Calib Req; /* 从入队至回执不可改写 */
    volatile Enum_Tune_Reason Reason;
    volatile uint16_t Cancel; /* 后台请求，只有 ISR 可以撤销已就绪的在线 PI。 */
    uint32_t Run_Time; /* 请求所对应的 RUN 入态时刻，μs */
    uint16_t Owner;
    Enum_Drive_Cmd_Src e_Src;
    Struct_Axes Delta_Kp; /* V/A，未选的轴为零 */
    float Delta_Spd_Kp; /* N·m/(r/min) */
} Struct_Param_Calib_State;
typedef struct {
    uint32_t Load_ID, Clk; /* 必须与本拍请求的装载编号和时钟域配对。 */
    uint16_t PWM_Available_Mask; /* 低六位声明已配置的通道 */
    uint32_t Flt;          /* 入口已有的板级或采集错误 */
} Struct_Window_State;
typedef struct {
    Struct_Param_Bank Param_Bank;
    Struct_Param_Calib_State Param_Calib;
    Struct_Drive_State Drive;
    Struct_PWM PWM;
    /* 首帧等待起点（μs）、时钟域、最近准入事件和样本号、累计准入次数。 */
    uint32_t Start_Time, Clk, Evt, Sample, Calls;
    uint16_t Cnt;
    bool is_Init, is_Acquired, is_Spd_Due; /* is_Acquired 后 Evt 与 Sample 才有历史值 */
} Struct_Drive_RTE;

/**
 * @brief 取得本实例活动参数。仅在本次同步读段内借用，采用或重建后重新取址。
 * @param[in] RTE 已初始化的控制实例
 * @return 当前活动组的只读地址，不得随实例序列化。
 */
static inline const Struct_Drive_Param *Param_Active_Get(const Struct_Drive_RTE *RTE)
{
    return &RTE->Param_Bank.Param[RTE->Param_Bank.Active_Idx];
}

/**
 * @brief 建立整机调度实例，使用通用 PWM 计数范围。
 *
 * @param[out]  RTE   本实例的调度、控制与参数存储区
 * @param[in]   Cfg   产品原始配置
 * @param[in]   Inst  非零驱动实例号
 * @param[in]   Now   当前时刻，μs
 * @param[in]   Clk   非零时钟域标识
 *
 * @retval PE_OK       实例和 PWM 边界已建立。
 * @retval PE_INVALID  实例、时钟、配置或可用计数区间无效。
 *
 * @pre 冷建或完整重建期间独占实例。Now 与后续控制事件使用同一微秒时基。
 * @post 成功时活动参数从第 1 版开始，PWM 保持软件禁止，等待首帧。
 * @note 初始化时按 Cfg->e_Mtr 选定电机，停机、复位、标定及 ADC 重配均保持该型号。
 *       选用其他型号须结束原实例的使用，并按新配置完整初始化。
 */
Enum_Status Drive_RTE_Init(Struct_Drive_RTE *RTE, const Struct_Drive_Cfg *Cfg, uint32_t Inst,
                           uint32_t Now, uint32_t Clk);

/**
 * @brief 以一帧外部工程量执行一次双三相驱动调度。
 *
 * 帧准入时处理就绪参数，随后推进速度分频，再运行整机控制并交接两桥请求。
 *
 * @param[in,out]  RTE     当前实例的调度、参数与控制状态
 * @param[in]      In      本拍整机输入快照
 * @param[in]      Window  本拍装载标识、时钟域、通道可用性和入口故障
 * @param[out]     Out     本拍模式、故障、控制结果及两桥执行请求
 *
 * @retval PE_OK         本拍控制调用已完成，输出许可另查本拍状态。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  事件号与上次准入相同，本次无新门极请求。
 * @retval PE_REJECTED   首帧故障或执行窗口不合格，软件禁止 PWM。
 * @retval PE_INVALID    实例未初始化或缺少必要的调用参数。
 *
 * @pre 实例已初始化，输入、状态和输出互不重叠。返回前不得修改 In 和 Window。
 * @post 入口切版及复位授权仅改内部视图。PI 在出口为后续调用换版，保留当拍计算版，不回写输入。
 * @note 每次调用对应一个外部事件，时标与间隔以 μs 计。重复事件不推进采样和分频。
 *       无入口故障时清空本次 Out，保持积分、原软件禁止命令和比较计数。
 *       若重复事件带入口故障，仍撤权并将就绪的标定候选置为 PE_DENIED。
 * @warning PE_OK 不保证 PWM 已开放。须核对本拍故障、门极请求、软件禁止和板级保护。
 * @see Drive_RTE_Begin, Drive_RTE_Finish
 */
Enum_Status Drive_RTE_Step(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                           const Struct_Window_State *Window, Struct_Drive_Out *Out);

/**
 * @brief 进行分阶段调度的帧准入并准备本拍输入。
 *
 * @param[in,out]  RTE       当前实例的调度、参数与控制状态
 * @param[in]      In        本拍整机输入快照
 * @param[in]      Window    本拍装载标识、时钟域、通道可用性和入口故障
 * @param[out]     Out       本拍模式、控制结果、执行请求与故障记录
 * @param[out]     Prepared  供本拍应用层使用的独立输入快照
 *
 * @retval PE_OK         事件已准入，可以继续执行应用层控制。
 * @retval PE_WAIT       等待首帧条件，或首帧前复位成功后重新等待。
 * @retval PE_DUPLICATE  与上一次准入的事件号相同，未重复执行控制。
 * @retval PE_REJECTED   首帧故障或执行窗口不合格。
 * @retval PE_INVALID    实例未初始化或缺少必要的调用参数。
 *
 * @pre 与整拍入口二选一。Prepared 与 In 分离，本拍结束前独占准备区和输出区。
 * @post 仅 PE_OK 写入 Prepared。此时已推进准入和分频，须对同一事件执行一次 ASW 和一次收尾。
 * @note 重复事件与拒绝时的输出、保持和撤权规则同 Drive_RTE_Step。未准入时不得调用收尾。
 * @see Drive_RTE_Step, Drive_Ctrl_Step, Drive_RTE_Finish
 */
Enum_Status Drive_RTE_Begin(Struct_Drive_RTE *RTE, const Struct_Drive_In *In,
                            const Struct_Window_State *Window, Struct_Drive_Out *Out,
                            Struct_Drive_In *Prepared);

/**
 * @brief 根据应用层结果交接本拍 PWM 命令。
 *
 * @param[in,out]  RTE       当前实例的调度、参数与控制状态
 * @param[in]      Prepared  本次准入准备的快照，当前收尾逻辑未读取
 * @param[in]      Window    本拍装载标识、时钟域、通道可用性和入口故障
 * @param[in,out]  Out       应用层结果，缺少 PWM 通道时可能撤销自举请求
 * @param[in]      e_Status  应用层调用状态
 *
 * @return 原样返回 e_Status，执行许可另查 PWM.is_Inhibit_Cmd 和门极模式。
 *
 * @pre 分阶段调用时，使用本次成功准入的实例、窗口和 ASW 输出，仅收尾一次。
 * @post 应用层失败时直接返回。普通 PWM 仅在无故障、请求获准且六通道齐备时解除软件禁止。
 * @note 本函数以软件许可为 PI 迁移的最终判据。板端另在 F28335_Target_Finish 复核出口跳闸后交接。
 * @see Drive_RTE_Begin
 */
Enum_Status Drive_RTE_Finish(Struct_Drive_RTE *RTE, const Struct_Drive_In *Prepared,
                             const Struct_Window_State *Window, Struct_Drive_Out *Out,
                             Enum_Status e_Status);

/**
 * @brief 撤销本拍软件 PWM 许可并锁存故障。
 *
 * @param[in,out]  RTE    当前实例的调度、参数与控制状态
 * @param[in,out]  Out    本拍模式、控制结果、执行请求与故障记录
 * @param[in]      Cause  待锁存的故障位掩码
 * @param[in]      Evt    本拍控制事件号
 *
 * @post 首次进入故障态时复位运行组，保留已生成的请求和计算记录供诊断。
 * @note 调用方仍需执行板级禁止，不能仅凭留存的请求判断输出许可。
 */
void Drive_RTE_Inhibit(Struct_Drive_RTE *RTE, Struct_Drive_Out *Out, uint32_t Cause, uint32_t Evt);

/**
 * @brief 冻结单个授权标定请求或返回已有回执。
 *
 * @param[in,out]  RTE          当前实例的调度、参数与控制状态
 * @param[in]      Param_Calib  含请求号、基准版本、操作和载荷的标定请求
 *
 * @retval PE_QUEUED       请求已在队列中。
 * @retval PE_DENIED       请求不符合受理条件或已有拒绝回执。
 * @retval PE_IDLE         同号请求已完成草稿操作。
 * @retval PE_READY        同号请求已生成候选。
 * @retval PE_APPLIED      同号请求已生效。
 * @retval PE_UNSUPPORTED  同号请求的动作不受支持。
 *
 * @pre 同一实例只由一个后台写者提交请求。请求号递增，基准版对应活动参数。
 * @post 新请求先复制载荷再置 PE_QUEUED。同号同动作、同基准版返回已有状态，不替换载荷。
 * @see Param_Calib_Idle_Step
 */
Enum_Param_Calib_Status Param_Calib_Req(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib);

/**
 * @brief 在后台处理排队请求，准备草稿或待采用的参数组。
 *
 * @param[in,out]  RTE  当前实例的调度、参数与控制状态
 *
 * @retval PE_IDLE         已编辑、恢复默认值或丢弃草稿。
 * @retval PE_READY        候选已就绪，按动作等待帧准入或控制出口。
 * @retval PE_DENIED       动作、参数或当前状态不满足要求。
 * @retval PE_UNSUPPORTED  不支持持久化保存。
 *
 * @pre 仅由同一后台写者在 PE_QUEUED 时调用，轮询时直接读取 Param_Calib.e_Status。
 * @post 不改写活动版。PE_READY 后保持候选只读，停机和斜率在准入采用，在线 PI 在合格出口提交。
 */
Enum_Param_Calib_Status Param_Calib_Idle_Step(Struct_Drive_RTE *RTE);

/**
 * @brief 在两次控制事件之间同步提交并处理标定请求。
 *
 * @param[in,out]  RTE          当前实例的调度、参数与控制状态
 * @param[in]      Param_Calib  含请求号、基准版本、操作和载荷的标定请求
 *
 * @return 同步处理后的标定状态或已有回执，含义见 Param_Calib_Req 和 Param_Calib_Idle_Step。
 *
 * @pre 无并发后台处理或控制调度。
 * @note 返回 PE_READY 时尚未切换活动版本，采用事件见 Applied_Evt。
 * @see Param_Calib_Req, Param_Calib_Idle_Step
 */
Enum_Param_Calib_Status Param_Calib_Step(Struct_Drive_RTE *RTE, Struct_Param_Calib Param_Calib);

#endif
