# 海马 W10 报文矩阵（基于 W10_ComMatrix V2.1 - 20260717）

> DBC：`线控底盘对外释放矩阵/*/W10_ComMatrix_- ═Γ┴⌠┐╪╓╞╢╦┐┌_V2.1 -20260717.dbc`（43KB，V2.1，20260717， cantools 43.0.0 可解析）
> 结论：20 条 `BO_`，全部 DLC=8，**全部标准帧（无扩展帧）**；无 `Alive/Life`，校验统一为 `RollCnt(4bit, bit48-51) + Checksum(8bit, byte7)`；**Checksum 算法 DBC 未给出，待实车 candump 反推**。
> 接收超时统一取 10 倍周期。

## 1. 上位机发 → 底盘（Tx=MOD，共 5 条）

| ID | 报文名 | 周期 | 关键信号（scale/offset，量程） | 说明 |
|----|--------|------|-------------------------------|------|
| 115 (0x73) | MOD_BrakeCmd | 20ms | `MOD_Brk_Active` bit7.7 上升沿激活；`MOD_Brk_CtrlMode` bit7.6-6：0=踏板%/1=压力bar；`MOD_Brk_TgtPedpos` byte1 (0.4,0) 0-102%；`MOD_Brk_TgtPress` byte2-3 (0.01,0) 0-655.35bar | 制动。自动模式用踏板%：CtrlMode=0 |
| 116 (0x74) | MOD_ParkCmd | 20ms | `MOD_Prk_Active` bit7.7 上升沿激活；`MOD_Prk_Enable` bit7.6 | 驻车/EPB。P 档独立于此帧（与 N 分开） |
| 117 (0x75) | MOD_SteerCmd | 20ms | `MOD_Str_Active` bit7.7；`MOD_Str_CtrlMode` bit7.6-6：0=角度；`MOD_Str_TgtAngle` byte1-2 (0.005,-90) -90~237.675deg（**前轮角**）；`MOD_Str_TgtAngleSpd` byte5 (0.2,0) 0-51degps | 转向。DBC 注释明确"目标前轮转角"，无需转向比换算 |
| 118 (0x76) | MOD_DriveCmd0 | 20ms | `MOD_Drv_Active` bit7.7；`MOD_Drv_CtrlMode` bit7.6-6：0=油门/1=车速；`MOD_Drv_TgtGear` bit0.1-0：0=N/1=D/2=R；`MOD_Drv_TgtPedpos` byte1 (1,-100) -100~155%（支持负值做反拖）；`MOD_Drv_TgtVehSpd0` byte2-3 (0.01,-100) -100~555.35kmph；`MOD_Drv_VehSpdLimit` byte5 (0.4,0)；`MOD_USR_Cmd` bit6.5-4；`MOD_Drive_TakeoverConfirm` bit6.7 | 驱动。电车速度模式：CtrlMode=1，P 不在此帧（无 P 档编码） |
| 368 (0x170) | MOD_BodyCmd | 100ms | `MOD_LampCmd_Active` + 12 路灯指令（大灯/双闪/左右转/倒车/日行/刹车/雾/示宽/远光/自动/展示模式） | 车身灯控。首版不接，预留 |

## 2. 底盘 → 上位机收（Tx=VCU，共 15 条）

| ID | 报文名 | 周期 | 关键信号 | 说明 |
|----|--------|------|----------|------|
| 80 (0x50) | VCU_General_Status_1 | 20ms | `VehRdySts`（Ready）、`VehHVSts`（高压）、`BcuChrgMod/Sts`（充电模式/状态 0-10）、`Towingmode`、`Startswitch` | 整车 Ready/高压/充电状态 |
| 497 (0x1F1) | CGW_DriveStatus0 | 20ms | `CGW_MCU_WorkMode`（0=Standby/2=Remote/3=Automatic）、`CGW_MCU_GearAct` 0=N/1=D/2=R、`CGW_MCU_RunDir` 0=停/1=前/2=后、`CGW_MCU_ThrotAct` 实际油门%、`CGW_MCU_MtrCurt` 电机电流 (0.1,0)A、`CGW_MCU_MtrSpd` 电机转速 rpm | 驱动反馈：实际档位/油门/电机转速 |
| 644 (0x284) | CGW_DriveStatus1 | 20ms | `CGW_MCU_MtrTorqueAct/Peak/MtrTorque` (0.01,-300)Nm | 电机扭矩反馈 |
| 505 (0x1F9) | CGW_ParkStatus | 20ms | `CGW_Park_WorkMode`、`CGW_Park_St` 0=Released/1=Normal/2=Emergency、`CGW_ParkRelseSwh_St` 解驻车开关 | EPB 状态反馈 |
| 506 (0x1FA) | CGW_SteerStatus | 20ms | `CGW_EPS_WorkMode`、`CGW_EPS_StrTrq` 手力矩 (0.1,-12.8)Nm、`CGW_EPS_StrWhlAngle` **实际前轮转角** (0.005,-90)deg、`CGW_EPS_WhlSpd` 转向角速度 (0.01,-180)degps | 转向反馈（DBC 注释"实际前轮转角"） |
| 709 (0x2C5) | CGW_BrakeStatus | 20ms | `CGW_EHB_WorkMode`、`CGW_EHB_BrkPresur` 实际压力 bar、`CGW_EHB_BrkPedpos` 实际踏板% (0.4,0)、TCS/ABS 状态 | 制动反馈 |
| 693 (0x2B5) | CGW_VehDyncState | 20ms | `CGW_Veh_LongtdnalSpd` 纵向车速 (0.0039063,0) kmph、`CGW_Veh_LongtdnalAccSpd` 纵向加速度 (0.01,-40) m/s²、`CGW_Veh_Curvture` 曲率 (0.0001,-3) 1/m、`CGW_Veh_RunDir` 行驶方向 | **主车速源**（带加速度+曲率） |
| 710 (0x2C6) | CGW_VehFrWhlSpd | 20ms | 左/右前轮速 (0.01,0) kmph + Valid 位 | 轮速备份/比对 |
| 711 (0x2C7) | CGW_VehRrWhlSpd | 20ms | 左/右后轮速 (0.01,0) kmph + Valid 位 | 轮速备份/比对 |
| 570 (0x23A) | CGW_VehState | 100ms | `CGW_Veh_RunMode` 整车模式、`CGW_Veh_RunLockRsn` 0=无/1=**充电中锁定**/2=碰撞、`CGW_VehEmgcySwh_St` 急停开关、`CGW_Bat_LowSOC`、BMS/MCU/EHB/EPS/EPB/PDU/Veh 各故障等级、`CGW_CANBusOff_St`、`CGW_ChgInhibit_Flt`、`CGW_PwrUpInhibit_Flt`、`CGW_ADEmgcyStop_St` 远程急停 | **整车模式 + 全套故障字 + 充电锁定原因** |
| 554 (0x22A) | CGW_BatStatus | 100ms | `CGW_LvBat_Volt` 12V、`CGW_BMS_VehBatSOC` (0.4,0)%、`CGW_BMS_BatSOH`、`CGW_BMS_BatVolt` (2,0)V、`CGW_BMS_BatCurt` A、`CGW_BMS_BatTemp` (1,-50)°C、`CGW_BMS_ChgSt`、`CGW_BMS_DisChgSt`、`CGW_BMS_ChgConnectSt` **充电枪连接** | BMS + 充电枪 |
| 522 (0x20A) | CGW_BodyStatus | 100ms | 各灯状态 + `CGW_ExhbtnMode_St` 展示模式 | 车身反馈，首版不接 |
| 586 (0x24A) | CGW_FtTireState | 500ms | 前轮胎压/温 | 非必需 |
| 673 (0x2A1) | CGW_RrTireState | 500ms | 后轮胎压/温 | 非必需 |
| 618 (0x26A) | CGW_TotalTripMeter | 1000ms | 剩余里程/总里程 | 非必需 |

## 3. 收发对照（main.cpp 映射）

| 功能 | 发 | 收 | 语义 |
|------|-----|-----|------|
| 驱动 | 118 MOD_DriveCmd0（CtrlMode=1 速度模式） | 497 GearAct/MtrSpd + 693 车速 | 目标车速 kmph；档位 N/D/R |
| 制动 | 115 MOD_BrakeCmd（CtrlMode=0 踏板%） | 709 BrkPedpos/BrkPresur | 踏板 % 为主 |
| 转向 | 117 MOD_SteerCmd（角度模式，前轮角） | 506 StrWhlAngle/WhlSpd | 前轮角，无换算 |
| 驻车 | 116 MOD_ParkCmd（P 请求） | 505 Park_St | P 独立于 N/D/R |
| 状态 | — | 80 Ready/高压 + 570 模式/故障/充电锁定 + 554 SOC/充电枪 | 使能门 + 互锁 |

## 4. 关键枚举（VAL_）

* 工作模式族（EHB/Park/EPS/MCU/AcostOptic/RunMode 通用）：`0=Standby 1=Invalid 2=Remote 3=Automatic 4=Emergency 5=Cloud`
* 档位（`MOD_Drv_TgtGear` / `CGW_MCU_GearAct`）：`0=N 1=D 2=R 3=保留`（**无 P，P 走 116**）
* `CGW_Park_St`：`0=Released 1=NormalPark 2=EmergencyPark`
* `CGW_Veh_RunLockRsn`：`0=None 1=Charging 2=CrashStActive`
* `MOD_Drv_CtrlMode`：`0=Throttle 1=Speed`；`MOD_Brk_CtrlMode`：`0=PedalPos 1=Pressure`
* `MOD_Str_CtrlMode`：`0=Angle 1=保留(Curvature)`
* `MOD_USR_Cmd`：`0=Disable 1=Standby 2=AEBEnable 3=VirCrshEnable`
* `MOD_Drive_TakeoverConfirm`：`0=NotTakeover 1=TakeoverConfirmed`（碰撞后同向驶离接管确认）

## 5. 校验规则（已确认，2026-09-13）

* 每条报文 byte6 高 4 位 = `RollCnt`（0-15 循环），byte7 = `Checksum`。
* **算法已确认**：xlsx `矩阵` 表 col23 全 20 条统一为 `Checksum:Sum(Byte0:Byte6)^0xFF`，即 `byte7 = (byte0+...+byte6) ^ 0xFF`（与 s120c/nissan_z9 同式、与 S3 占位实现一致，**无需反推、无需回填**）。
* S3/S5 校验逻辑保持现状；L5 实车可直接收发验证，不再需要“只收不发等待回填”前置条件（仍按 §7 流程先只收后发）。

## 6. 使能/互锁信号（保守占位，待实车确认）

* 使能门：`CGW_Veh_RunMode==3(Automatic)` 且 80 帧 `VehRdySts==1` 且各路状态帧新鲜（10 倍周期）。
* 充电互锁：`CGW_BMS_ChgConnectSt==1` 或 `CGW_BMS_ChgSt==1` 或 `CGW_Veh_RunLockRsn==1` 或 `BcuChrgSts∈{1,2,3}` → 目标速度清零 + 档位锁 N + 不发驱动 Active。
* P 档：`MOD_ParkCmd` Active+Enable 拉起 EPB；N/D/R 走 118，不拉 116。
* D↔R 切换：先回 N + 刹车 20%，等 `CGW_MCU_GearAct` 回 N 再发新方向。
