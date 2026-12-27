# EC-A8112 双 CAN 多电机测试工程

RoboMaster C 板，STM32F407IGHx，ENCOS V1.7 问答模式，标准帧，1 Mbps。每路可登记 8 个电机，默认 CAN1 和 CAN2 都登记十进制 ID 1–8。可以只接一部分。上电约 5.2 秒后按表逐个查询，未下达试转命令时不会发运动指令。

## 先分配 ID，再接线

同一路的 ID 必须唯一。CAN1 的 ID 2 和 CAN2 的 ID 2 可以分别控制。若两台出厂 ID 一样，先按下文的“单机查号和改号”逐台操作。同一路同 ID 的两个电机可能同时响应和转动，程序无法可靠分辨这类冲突。

- 断电后接线。CAN1 的所有电机接同一条 CAN1 总线，CAN2 的所有电机接另一条总线。各路 H 接 H、L 接 L，保持两条总线分开。核对设备线序、地参考和终端配置。CAN1 对应 PD0/PD1，CAN2 对应 PB5/PB6，使用板上的 CAN 接口。
- 请用独立的空载电机测试。固定外壳，卸掉轮子和连杆，清空输出端周围，准备能切断电机供电的开关。先逐台确认 ID 与实际电机的对应关系，再尝试并发。单台故障或停止不会使其他电机联动停止。试转中不要暂停调试器或插拔 CAN。
- C 板和各电机按各自规格供电，考虑多台同时启动的电流和回馈能量。[大疆 C 板](https://www.robomaster.com/zh-CN/products/components/general/development-board-type-c)输入为 8–28 V。随附因克斯 V3.7 数据手册第 4 章所列 EC-A8112-P1-18 额定 48 V。严禁将 48 V 接入 C 板。不要用板上电源口给电机供电。

## Keil 快速启动

1. 打开 `MDK-ARM/EC_A8112.uvprojx`。工程使用 ARM Compiler 5 和 STM32F4xx_DFP 2.17.1。Options for Target → Debug 中选实际的 ST-Link 或 J-Link，Settings 选 SW。若提示缺少 Flash 算法，添加对应 STM32F4xx 的 1 MB Flash 算法，起始 0x08000000。
2. F7 编译，F8 下载，Ctrl+F5 进入调试，F5 全速运行。在 View → Watch Windows → Watch 1 添加 `ec`、`ec2`、`ec_stop_request`。打开 Periodic Window Update，建议用十进制显示。HEX 文件在 `MDK-ARM/Objects/EC_A8112.hex`。
3. 等约 6 秒。CAN1 看 `ec.online_count`，CAN2 看 `ec2.online_count`。展开 `motor[0]` 至 `motor[7]`。每行的 `id` 是登记地址，`online = 1` 才说明收到最近的有效速度反馈。未接电机的槽位显示离线，超时计数会增加。
4. 例如测试 CAN1 上的 ID 2，默认对应 `ec.motor[1]`。先检查该行 `ready = 1` 和 `error = 0`。然后按顺序写 `ec.id = 2`、`ec.test_rpm = 5`、`ec.cmd = 3`。等约 2 秒看 `ec.motor[1].result` 和 `ec.motor[1].stop_confirmed`。
5. 例如测试 CAN2 上的 ID 2 反转，检查 `ec2.motor[1].ready`，依次写 `ec2.id = 2`、`ec2.test_rpm = -3`、`ec2.cmd = 3`。也可在同一路切换目标 ID 后再发试转命令。已启动的电机保留各自目标和时间。

**新版变量含义**　`ec.id` 和 `ec2.id` 是用来发命令的目标 ID。每台电机的反馈和结果在 `motor[槽号]` 中。槽号从 0 开始，自定义 ID 后应以该行的 `id` 为准。请勿直接改写 motor 内的状态字段。

## Watch 操作表

参数先填，最后写 cmd。命令自动清零，收到命令后再写下一个。下表以 CAN1 为例，CAN2 将 `ec.` 换成 `ec2.`。

| 操作 | 写入顺序 |
| --- | --- |
| 选择 ID 3，空载试转 | `ec.id = 3` → `ec.test_rpm = 5` → `ec.cmd = 3` |
| 停止 ID 3 的试转 | `ec.id = 3` → `ec.cmd = 4` |
| 停止 CAN1 全部试转 | `ec.cmd = 5` |
| 两路全停 | 全局变量 `ec_stop_request = 1` |
| 临时将 CAN1 第 8 个槽位从 ID 8 换到 ID 42 | 在该路所有测试结束后写 `ec.slot = 7` → `ec.id = 42` → `ec.cmd = 6` |
| 临时停用第 8 个槽位 | `ec.slot = 7` → `ec.id = 0` → `ec.cmd = 6` |

`cmd = 6` 只修改 C 板内存中的轮询表，重启后恢复默认值。它不改变电机里保存的 ID。允许 1–2046，同一路重复登记会返回 EC_CONFLICT。长期使用请修改 `application/ec_a8112.c` 顶部的 `default_ids` 两行，第一行 CAN1，第二行 CAN2，未用的槽位填 0，再编译下载。多机模式只轮询表内的 ID，不会自动扫描所有可能的地址。

## 单机查号和改号

1. 断电，目标总线上物理只留一台电机。若不确定原 ID，务必按此方式逐台识别。软件只能检查已知在线电机和部分异常回包，无法保证总线上只有一台。
2. 重新上电、运行，等约 6 秒。写 `ec.single = 1`，等 `ec.state = EC_SERVICE`。该路暂停多机轮询。写 `ec.cmd = 1`，确认 `ec.result = EC_ID_OK`，读取 `ec.found_id`。再次查号请间隔至少 1.2 秒。
3. 如需将这台改为 ID 3，确认目标 ID 空闲、转轴静止，写 `ec.new_id = 3`，再写 `ec.cmd = 2`。程序检查速度、写入一次，等待至少 1.2 秒再查询验证。等待 `EC_WRITE_OK` 且 `ec.found_id = 3`。写入期间不要断电。`write_ack` 为 0 表示未收到明确应答，1 为接受，2 为拒绝。
4. 写 `ec.single = 0` 恢复多机轮询。若新 ID 不在登记表，按上表登记。建议断电后重新单独上电核对保存结果，确认各台 ID 唯一后再并到同一路。

## 测试结果和异常

每次试转约 0.8 秒。目标为整数 ±1 至 ±5 rpm，默认 +5 rpm，电流阈值 1 A，目标发送周期 10 ms。正负号代表相反方向。程序先确认超时保护处于 50–500 ms、速度绝对值低于 0.5 rpm 且无故障。随后执行试转、零速、零电流和停稳复查。软件停止只针对本程序发起的测试，无法替代断电开关。

`ec.result` 显示最近一次 Watch 命令状态。并发时分别检查各行的 `result`。**通过条件为 EC_PASS 且 stop_confirmed = 1**。要求至少 30 次反馈在目标转速的 ±40% 内，最后 100 ms 内仍有达标反馈，最终速度绝对值低于 0.5 rpm。请同时观察实物。该测试仅检查低速空载表现。

- `rpm`、`current_a`、`position_deg` 分别为输出转速、相电流和角度。运行中主要更新速度、电流和 `temperature_c`，位置由空闲轮询更新。失联后可能保留旧读数。
- EC_BAD_ID / EC_CONFLICT / EC_SINGLE_ONLY 表示目标不在表内、配置冲突或需要单机模式。EC_BAD_RPM 表示试转速度越界。
- EC_NOT_READY / EC_WATCHDOG 表示尚未满足启动条件。核对问答模式以及速度 E0 02 和保护时间 E0 1F 查询。程序不会替你关闭保护。
- EC_LINK_LOST / EC_ABNORMAL / EC_FAULT 表示丢失反馈、运行异常或电机报错。查对应行的 `timeouts`、`tx_failed`、`error`、`test_error` 和该路 `can_esr`。若未确认停稳或实际动作异常，立即切断电机电源。
- EC_NO_MOTION 表示没有持续达到目标速度，可能与限流、静摩擦、负载或供电有关。EC_STOP_UNCONFIRMED 表示未能确认停车。
- 电机故障码 1 过热，2 过流，3 欠压，4 编码器错误，6 刹车电压过高，7 驱动错误。

## 在自己的代码中按 ID 调用

头文件为 `application/ec_a8112.h`。在主循环持续执行 `ec_task()`。下面为函数示例，每次由按键或其他明确事件调用一次。不要在循环内无条件重复调用试转函数。所有 API 仅在主循环上下文使用。

```c
#include "ec_a8112.h"

void test_two_motors_once(void)
{
    const volatile EcMotor *a = ec_get(BUS_CAN1, 2);
    const volatile EcMotor *b = ec_get(BUS_CAN1, 3);
    if (a && a->ready) ec_jog(BUS_CAN1, 2, 5);
    if (b && b->ready) ec_jog(BUS_CAN1, 3, -3);
}

void stop_id_2(void)
{
    ec_stop(BUS_CAN1, 2);
}
```

`ec_jog` 返回 EC_BUSY 表示本次请求已接受，后续查看 `ec_get` 返回的电机状态。其他接口包括 `ec_bind(BUS_CAN2, 7, 42)` 和 `ec_stop_all()`。调用时使用 BUS_CAN1 或 BUS_CAN2 枚举常量。

## 验证

依据随附《ENCOS 技术文档 V1.7》第 3.4、5.3、8.1、9.1.3、9.1.4、9.3、10.3、10.5 节。主机测试使用模拟 CAN，不含实物、供电或总线电气验证。在工程根目录的 PowerShell 运行以下命令。

```powershell
gcc -std=c99 -Wall -Wextra -Werror -O2 -Iapplication -Ibsp/boards tests/test_ec.c application/ec_a8112.c -o tests/test_ec.exe
.\tests\test_ec.exe
```
