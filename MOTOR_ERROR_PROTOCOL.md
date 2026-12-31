# STM32 ↔ 上位机 电机错误反馈与清错通信协议

本文档对应固件 `CtrBoard-H7_ALL_dev`（STM32H723VGT6，USB CDC 虚拟串口 `/dev/stm32`）。  
与现有下行控制帧（`0x01`~`0x06`）**完全向后兼容**；上位机 `sc_connect` 节点会将 STM32 上行字节流直接发布到 `/sc_connect_node/read`（`std_msgs/msg/UInt8MultiArray`）。

---

## 1. 上行帧（STM32 → 上位机）：电机错误与状态总报（`0x81`）

- **发送时机**：
  - 稳态周期：**5 Hz（每 200 ms）** 主动上报一帧；
  - 事件驱动：当任意电机的故障/警告/掉线/错误码/EMCY/Bus-Off 状态发生变化时 **立即上报**（最小间隔 50 ms，限速 ≤ 20 Hz）；
- **单包直发**：总长固定 **50 字节**（`< 64 B` USB Bulk 包长，不拆包、不阻塞控制循环）。

### 1.1 帧结构（固定 50 字节，多字节均采用小端序 Little-Endian）

| 偏移 | 长度 | 字段名 | 类型 | 说明 |
|---|---:|---|---|---|
| `0..1` | 2 B | `HEADER` | `uint8[2]` | 固定 `0xFF, 0xEE` |
| `2` | 1 B | `FUNC_CODE` | `uint8` | 固定 `0x81`（电机错误与状态总报） |
| `3` | 1 B | `PAYLOAD_LEN` | `uint8` | 固定 `44` (`0x2C`) |
| `4` | 1 B | `seq` | `uint8` | 递增帧序号（`0..255` 循环，用于检测丢包/心跳） |
| `5` | 1 B | `sys_flags` | `uint8` | 系统总标志位图：<br>`bit0`: 任意电机 Fault<br>`bit1`: 任意电机 Warning<br>`bit2`: 任意电机掉线<br>`bit3`: 上位机通信超时（>500 ms）<br>`bit4`: FDCAN1 曾触发 Bus-Off<br>`bit5`: FDCAN2 曾触发 Bus-Off<br>`bit6`: 底盘使能标志<br>`bit7`: 机械臂使能标志 |
| `6` | 1 B | `can1_busoff_cnt` | `uint8` | FDCAN1 Bus-Off 累计次数（饱和上限 255） |
| `7` | 1 B | `can2_busoff_cnt` | `uint8` | FDCAN2 Bus-Off 累计次数（饱和上限 255） |
| `8` | 1 B | `motor_fault_mask` | `uint8` | 7 台电机故障位图：<br>`bit0`~`bit3`: 底盘轮 1~4（XLC ID=1..4）<br>`bit4`: 水泵（XLC ID=6）<br>`bit5`: 机械臂 Pitch（DM ID=1）<br>`bit6`: 机械臂 Roll（DM ID=2）<br>`bit7`: 水泵使能状态 |
| `9` | 1 B | `motor_offline_mask` | `uint8` | 7 台电机掉线位图（`bit0`~`bit6` 顺序同上，`1`=掉线、`0`=在线；`bit7`=0） |
| `10..15` | 6 B | `xlc[0]` | 6 B | 底盘轮 1（FDCAN1, Node-ID=1） |
| `16..21` | 6 B | `xlc[1]` | 6 B | 底盘轮 2（FDCAN1, Node-ID=2） |
| `22..27` | 6 B | `xlc[2]` | 6 B | 底盘轮 3（FDCAN1, Node-ID=3） |
| `28..33` | 6 B | `xlc[3]` | 6 B | 底盘轮 4（FDCAN1, Node-ID=4） |
| `34..39` | 6 B | `xlc[4]` | 6 B | 水泵（FDCAN1, Node-ID=6） |
| `40..43` | 4 B | `dm[0]` | 4 B | 机械臂 Pitch（FDCAN2, CAN ID=1） |
| `44..47` | 4 B | `dm[1]` | 4 B | 机械臂 Roll（FDCAN2, CAN ID=2） |
| `48` | 1 B | `CRC8` | `uint8` | 标准 CRC-8（多项式 `0x07`，初值 `0x00`，无反转/异或），覆盖 `Byte[2..47]`（共 46 字节） |
| `49` | 1 B | `TAIL` | `uint8` | 固定 `0xFF` |

### 1.2 单台新力川 DS2-C 伺服块格式（6 字节，共 5 台）

| 相对偏移 | 长度 | 字段名 | 类型 | 说明 |
|---|---:|---|---|---|
| `+0` | 1 B | `flags` | `uint8` | `bit0`: online（`1`=在线，超过 500 ms 无 CAN 反馈置 `0`）<br>`bit1`: op_enabled（`6041h` Bit2）<br>`bit2`: fault（`6041h` Bit3 或非零 EMCY）<br>`bit3`: warning（`6041h` Bit7，DS2-C 手册报警/警告位）<br>`bit4`: emcy_active（收到非零 `0x080+ID` 紧急报文）<br>`bit5`: sdo_abort（曾收到 SDO `0x80` 异常响应） |
| `+1` | 1 B | `err_reg` | `uint8` | CANopen 对象 `1001h` 错误寄存器（`b0`通用/`b1`电流/`b2`电压/`b3`温度/`b4`通信/`b5`设备行规/`b7`厂商） |
| `+2..3` | 2 B | `error_code` | `uint16` LE | 对象 `603Fh` 驱动器故障码（由 TPDO2 每 20 ms 实时上报，故障/警告时自动 SDO 兜底补读） |
| `+4..5` | 2 B | `emcy_code` | `uint16` LE | CANopen EMCY（`0x080 + Node-ID`）紧急报文错误码（`0x0000` 表示无/已消除） |

> **DS2-C 常见故障码参考（《DS2-C 用户使用手册》第 5 章）**：  
> - 不可复位故障：`Er.101/104/105/108/111`(参数/内部故障)、`Er.120/122`(型号不匹配)、`Er.201`(过流)、`Er.208`(采样超时)、`Er.210`(对地短路)、`Er.220`(相序错)、`Er.234`(飞车)、`Er.740/A33/A34/A35`(编码器故障)  
> - 可复位故障：`Er.400`(母线过压)、`Er.410`(母线欠压)、`Er.500`(超速)、`Er.610`(驱动器过载)、`Er.620`(电机过载)、`Er.630`(电机堵转)、`Er.650`(散热器过热)、`Er.731/733/735`(绝对编码器电池/多圈)、`Er.B00`(位置偏差过大)  
> - 警告代码：`Er.900`(DI 紧急刹车)、`Er.909`(电机过载警告)、`Er.920`(制动电阻过载)、`Er.939`(动力线断线)、`Er.950/952`(正/负超程警告)

### 1.3 单台达妙 DM 电机块格式（4 字节，共 2 台）

| 相对偏移 | 长度 | 字段名 | 类型 | 说明 |
|---|---:|---|---|---|
| `+0` | 1 B | `flags` | `uint8` | `bit0`: online（`1`=在线，超过 1000 ms 无状态反馈置 `0`；失能态下 STM32 自动 5 Hz 问询）<br>`bit1`: enabled（`ERR == 0x1`）<br>`bit2`: fault（`ERR >= 0x2`）<br>`bit3`: param_synced（上电成功读回 `PMAX/VMAX/TMAX`） |
| `+1` | 1 B | `err_code` | `uint8` | 达妙反馈帧 `D[0] >> 4` 原值（`0x0`~`0xE`） |
| `+2` | 1 B | `temp_mos` | `int8` | 驱动 MOS 平均温度（℃） |
| `+3` | 1 B | `temp_rotor` | `int8` | 电机内部线圈平均温度（℃） |

> **达妙 `err_code` 对照表（合并 DM-J4340-2EC V1.1 & DM-J10422P-2EC 说明书）**：  
> `0x0`=失能（正常） | `0x1`=使能（正常） | `0x2`=电机侧编码器未识别 | `0x3`=输出轴编码器/校准异常 | `0x4`=传感器输出异常 | `0x5`=电机编码器校准/读取错误 | `0x7`=读取编码器错误 | `0x8`=超压 | `0x9`=欠压 | `0xA`=过电流 | `0xB`=MOS 过温 | `0xC`=电机线圈过温 | `0xD`=通讯丢失 | `0xE`=过载

---

## 2. 下行预留帧（上位机 → STM32）：清除电机错误（`0x07`）

- **帧格式（固定 5 字节）**：`0xFF, 0xEE, 0x07, [mask], 0xFF`
- **`mask`（1 字节，非 0 有效）**：
  - `bit0`~`bit3`：底盘轮 1~4（XLC 发 `6040h = 0x0080` 复位报警，若底盘处于使能态则自动重走 `6 → 7 → 15` 使能）
  - `bit4`：水泵（XLC ID=6 发 `6040h = 0x0080`）
  - `bit5`：机械臂 Pitch（DM ID=1 发 `0xFB` 清错）
  - `bit6`：机械臂 Roll（DM ID=2 发 `0xFB` 清错）
  - `0x7F` 或 `0xFF`：一键清除全部 7 台电机故障

---

## 3. 上位机解析参考代码（C++ / Python）

### C++（ROS 2 `sc_connect` 或独立监控节点）

```cpp
uint8_t calc_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                               : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}

// 收到 50 字节帧 buf 后校验：
bool valid = (buf.size() == 50 &&
              buf[0] == 0xFF && buf[1] == 0xEE &&
              buf[2] == 0x81 && buf[3] == 44 &&
              buf[49] == 0xFF &&
              calc_crc8(&buf[2], 46) == buf[48]);
```

### Python（快速串口验证）

```python
import struct

def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc

def parse_motor_error_frame(frame: bytes):
    assert len(frame) == 50 and frame[:4] == b'\xff\xee\x81\x2c' and frame[49] == 0xFF
    assert crc8(frame[2:48]) == frame[48], "CRC mismatch"
    seq, sys_flags, c1_bo, c2_bo, fault_mask, offline_mask = struct.unpack_from('<BBBBBB', frame, 4)
    xlcs = [struct.unpack_from('<BBHH', frame, 10 + i * 6) for i in range(5)]  # (flags, err_reg, err_603f, emcy)
    dms  = [struct.unpack_from('<BBbb', frame, 40 + j * 4) for j in range(2)]  # (flags, err, t_mos, t_rotor)
    return dict(seq=seq, sys_flags=sys_flags, can1_bo=c1_bo, can2_bo=c2_bo,
                fault_mask=fault_mask, offline_mask=offline_mask, xlcs=xlcs, dms=dms)
```
