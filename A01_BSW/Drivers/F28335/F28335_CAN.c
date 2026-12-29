/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file F28335_CAN.c
 * @brief F28335 eCAN-A 邮箱配置、中断收帧与后台发送。
 */

#include "DSP28x_Project.h"
#include "F28335_Drv_Internal.h"

#define CAN_RX_MASK 2UL
static volatile struct MBOX *const CAN_Tx[PE_CAN_COUNT] = {
    &ECanaMboxes.MBOX31, &ECanaMboxes.MBOX30, &ECanaMboxes.MBOX28, &ECanaMboxes.MBOX27,
    &ECanaMboxes.MBOX26, &ECanaMboxes.MBOX25, &ECanaMboxes.MBOX24
};
static const uint16_t CAN_Box[PE_CAN_COUNT] = {31,30,28,27,26,25,24};

/**
 * @brief 有界轮询 eCAN 配置模式确认位。
 *
 * @param[in]  Expected  掩码后的 CCE 期望值，置位为 16，清零为 0
 *
 * @retval true   本轮读取命中期望位型。
 * @retval false  未命中且已等待至少 1000 μs，或已完成 4096 次轮询。
 *
 * @note 先读确认位再检查时间，轮询次数上限也覆盖计时器停转的情况。
 */
static bool CAN_CCE_Wait(uint32_t Expected)
{
    const uint32_t Start = F28335_Timer_Read();
    for (uint16_t i = 0; i < 4096U; ++i) {
#ifdef PE_TEST_REGISTERS_H
        Test_CAN_CCE();
#endif
        if ((ECanaRegs.CANES.all & 16UL) == Expected) return true;
        if (F28335_Timer_Read() - Start >= 1000UL) break;
    }
    return false;
}

/** @brief 用 CCE 握手包围位时序配置，再启用命令和反馈邮箱。 */
bool F28335_CAN_Init(void)
{
    /* SPRUI07 §13，控制寄存器均用 32 位访问。时钟 75 MHz / 5 / (1+8+6)。 */
    const uint32_t MC = (1UL << 13) | (1UL << 10) | (1UL << 7); /* eCAN、DBO、ABO */
    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.ECANAENCLK = 1;
    GpioCtrlRegs.GPAPUD.all &= ~0xc0000000UL;
    GpioCtrlRegs.GPAQSEL2.bit.GPIO30 = 3;
    GpioCtrlRegs.GPAMUX2.bit.GPIO30 = 1;
    GpioCtrlRegs.GPAMUX2.bit.GPIO31 = 1;
    ECanaRegs.CANTIOC.all = 8U;
    ECanaRegs.CANRIOC.all = 8U;
    ECanaRegs.CANGIM.all = 0;
    ECanaRegs.CANME.all = 0;
    ECanaRegs.CANMC.all = MC | (1UL << 12);
    EDIS;
    if (!CAN_CCE_Wait(16U)) return false;
    EALLOW;
    ECanaRegs.CANBTC.all = (4UL << 16) | (1UL << 8) | (7UL << 3) | 5UL;
    ECanaRegs.CANMC.all = MC;
    EDIS;
    if (!CAN_CCE_Wait(0)) return false;
    EALLOW;
    ECanaRegs.CANMD.all = CAN_RX_MASK;
    ECanaMboxes.MBOX1.MSGID.all = 0x010UL << 18;
    ECanaMboxes.MBOX1.MSGCTRL.all = 4U;
    for (uint16_t i = 0; i < PE_CAN_COUNT; ++i) {
        const uint32_t ID = i < PE_CAN_F0 ? 0xe0UL+i : 0xf0UL+i-PE_CAN_F0;
        CAN_Tx[i]->MSGID.all = ID << 18;
        CAN_Tx[i]->MSGCTRL.all = i == PE_CAN_E1 ? 4U : 8U;
    }
    ECanaRegs.CANTRR.all = CAN_TX_MASK;
    ECanaRegs.CANTA.all = CAN_TX_MASK;
    ECanaRegs.CANRMP.all = CAN_RX_MASK;
    ECanaRegs.CANRML.all = CAN_RX_MASK;
#ifdef PE_TEST_REGISTERS_H
    ECanaRegs.CANRMP.all = ECanaRegs.CANRML.all = 0;
#endif
    ECanaRegs.CANOPC.all = 0;
    ECanaRegs.CANMIL.all = 0;
    ECanaRegs.CANMIM.all = CAN_RX_MASK;
    ECanaRegs.CANME.all = CAN_RX_MASK | CAN_TX_MASK;
    ECanaRegs.CANGIM.all = 1U;
    EDIS;
    return true;
}

/** @brief 只将稳定帧发布到双槽队列。邮箱复制时被覆盖则换时标重读一次，再次覆盖时保留待收标志。 */
void F28335_CAN_Read(volatile Struct_CAN_FIFO *Rx, uint32_t Rx_us)
{
    if (!(ECanaRegs.CANRMP.all & CAN_RX_MASK)) return;
    for (unsigned i = 0; i < 2U; ++i) {
        if (ECanaRegs.CANRML.all & CAN_RX_MASK) {
            ++Rx->Lost;
#ifdef PE_TEST_REGISTERS_H
            ECanaRegs.CANRML.all &= ~CAN_RX_MASK;
#else
            ECanaRegs.CANRML.all = CAN_RX_MASK;
#endif
        }
        /* 仅清本邮箱。复制中被覆盖则重取一次，仍不稳定就留给下一次中断。 */
#ifdef PE_TEST_REGISTERS_H
        ECanaRegs.CANRMP.all &= ~CAN_RX_MASK;
#else
        ECanaRegs.CANRMP.all = CAN_RX_MASK;
#endif
        Struct_CAN_Rx Frame;
        Frame.Rx_us = i ? F28335_Timer_Read() : Rx_us;
        Frame.ID = ECanaMboxes.MBOX1.MSGID.all;
        Frame.Ctrl = ECanaMboxes.MBOX1.MSGCTRL.all;
        Frame.MDL = ECanaMboxes.MBOX1.MDL.all;
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
        IT_CAN_Preempt(1, Rx->Write);
#endif
#ifdef PE_TEST_REGISTERS_H
        Test_CAN_Overwrite();
#endif
        if (ECanaRegs.CANRMP.all & CAN_RX_MASK) {
            ++Rx->Unstable;
            continue;
        }
        const uint16_t Write = Rx->Write;
        if ((uint16_t)(Write - Rx->Read) == 2U) ++Rx->Overflow;
        else {
            Rx->Slot[Write & 1U] = Frame;
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
            IT_CAN_Preempt(2, Rx->Write);
#endif
            Rx->Write = (uint16_t)(Write + 1U);
#if PE_INTEGRATION_TEST && defined(PE_TEST_REGISTERS_H)
            IT_CAN_Preempt(3, Rx->Write);
#endif
        }
        return;
    }
}

/** @brief 写入前检查待发位和总线状态，再按索引请求对应邮箱发送。 */
bool F28335_CAN_Send(uint16_t Index, const Struct_CAN_Data *Data)
{
    const uint32_t Mask = 1UL << CAN_Box[Index];
    if ((ECanaRegs.CANTRS.all & Mask) || (ECanaRegs.CANES.all & CAN_BO)) return false;
    CAN_Tx[Index]->MDL.all = Data->MDL;
    CAN_Tx[Index]->MDH.all = Data->MDH;
    ECanaRegs.CANTA.all = Mask;
#ifdef PE_TEST_REGISTERS_H
    ECanaRegs.CANTRS.all |= Mask;
#else
    ECanaRegs.CANTRS.all = Mask;
#endif
    return true;
}
