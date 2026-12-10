/* ============================================================
 * 珠海莎尔注射泵 - 手机控制端 (PWA)
 * Web Bluetooth + MODBUS-RTU 协议
 * 与电脑版 (app/modbus_rtu.py + converter.py) 参数完全一致
 * ============================================================ */

// ---------- 换算常量（与电脑版 converter.py 一致） ----------
const PULSES_PER_MM = 1600;           // 8微步，200步×8=1600脉冲/圈，1圈=1mm
const SCREW_PITCH_MM = 1.0;

// 注射器预设（名称 -> 内径 mm）
const SYRINGE_PRESETS = {
  '1 mL': 4.70,
  '2.5 mL': 9.00,
  '5 mL': 12.40,
  '10 mL': 14.70,   // 用户实测 14.7mm
  '20 mL': 20.10,
  '30 mL': 22.00,
  '50 mL': 26.70,
  '60 mL': 28.00,
};

// ---------- MODBUS 寄存器地址（与电脑版 REG 一致） ----------
const REG = {
  mode: 0x0000,
  cw_pulse_low: 0x0001,
  cw_pulse_high: 0x0002,
  cw_speed: 0x0003,
  ccw_pulse_low: 0x0004,
  ccw_pulse_high: 0x0005,
  ccw_speed: 0x0006,
  cycles: 0x0007,
  pulse_per_rev: 0x0010,
  run_status: 0x001A,
  run_dir: 0x001B,
  total_pulse_low: 0x001E,
  total_pulse_high: 0x001F,
  limit_switch: 0x0024,
  run_cmd: 0x0030,
};

const RUN_CMD = { cw: 0x01, ccw: 0x02, stop: 0x03 };

const STATUS = {
  0x00: '停止',
  0x01: '加速状态',
  0x02: '减速状态',
  0x03: '匀速状态',
};
const STATUS_EN = {
  0x00: 'Stop',
  0x01: 'Accel',
  0x02: 'Decel',
  0x03: 'Constant',
};
const DIRECTION = { 0x00: '正转', 0x01: '反转' };
const DIRECTION_EN = { 0x00: 'CW', 0x01: 'CCW' };

// ---------- 换算函数 ----------
function syringeArea(idMm) {
  const r = idMm / 2.0;
  return Math.PI * r * r;
}
function pulsesToMm(pulses) {
  return pulses / PULSES_PER_MM;
}
function mmToPulses(mm) {
  return Math.round(mm * PULSES_PER_MM);
}
function mmMinToRpm(mmMin) {
  return mmMin / SCREW_PITCH_MM;
}
function pulsesToVolumeUl(pulses, idMm) {
  return pulsesToMm(pulses) * syringeArea(idMm);
}
function flowToUlMin(flow, flowUnit) {
  if (flowUnit === 'ul_min') return flow;
  if (flowUnit === 'ml_min') return flow * 1000.0;
  if (flowUnit === 'ml_h') return flow / 60.0 * 1000.0;
  return flow;
}
function flowToMmMin(flow, idMm, flowUnit) {
  return flowToUlMin(flow, flowUnit) / syringeArea(idMm);
}
function rpmToFlowUlMin(rpm, idMm) {
  return rpm * SCREW_PITCH_MM * syringeArea(idMm);
}
function dispenseDurationSeconds(volumeUl, rpm, idMm) {
  return volumeUl / rpmToFlowUlMin(rpm, idMm) * 60.0;
}

// 校正系数 = 实测实际量 / 理论指令量。
// 要得到目标实际量，控制器指令量必须除以系数，而不是乘以系数。
function calibratedCommandVolumeUl(targetVolumeUl, factor) {
  if (!Number.isFinite(targetVolumeUl) || targetVolumeUl <= 0) {
    throw new Error('目标量必须大于 0');
  }
  if (!Number.isFinite(factor) || factor <= 0) {
    throw new Error('校正系数必须是大于 0 的有效数值');
  }
  return targetVolumeUl / factor;
}
function volumeToPulses(targetVolumeUl, idMm, factor = 1.0) {
  const commandVolumeUl = calibratedCommandVolumeUl(targetVolumeUl, factor);
  return mmToPulses(commandVolumeUl / syringeArea(idMm));
}
function calibratedDispenseDurationSeconds(targetVolumeUl, rpm, idMm, factor = 1.0) {
  const commandVolumeUl = calibratedCommandVolumeUl(targetVolumeUl, factor);
  return dispenseDurationSeconds(commandVolumeUl, rpm, idMm);
}

// ---------- CRC16（MODBUS，低字节在前） ----------
function crc16(data) {
  let crc = 0xFFFF;
  for (let i = 0; i < data.length; i++) {
    crc ^= data[i];
    for (let j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return [crc & 0xFF, (crc >> 8) & 0xFF];
}

// ---------- 速度防护（NaN/越界绝不静默写 0） ----------
// 线速度软硬限制：螺距 1.0 mm，线速度(mm/min) 数值上等于转速(r/min)。
const LINEAR_SPEED_MIN_MM_MIN = 0.1;   // 线速度下限 0.1 mm/min（软件层硬性限制）
const LINEAR_SPEED_MAX_MM_MIN = 200.0; // 线速度上限 200 mm/min（软件层硬性限制）

const RPM_MIN = 0.1;     // 速度寄存器分辨率：0.1 r/min（寄存器值 = rpm × 10）
const RPM_MAX = 999.9;   // 速度寄存器硬件上限 r/min（仅作最后兜底，正常被 200 软上限拦截）

function sanitizeRpm(rpm) {
  if (!Number.isFinite(rpm)) {
    throw new Error('速度值无效（NaN）：请检查输入与注射器内径');
  }
  if (rpm <= 0) {
    throw new Error('速度必须大于 0');
  }
  if (rpm < RPM_MIN) {
    throw new Error(`速度过低：最小有效速度为 ${RPM_MIN} r/min`);
  }
  // 软件层硬性上限：线速度 200 mm/min（即 200 r/min），优先于硬件极限 999.9。
  // 硬性限制——直接抛错，不允许静默夹紧，让用户明确知道自己超限。
  if (rpm > LINEAR_SPEED_MAX_MM_MIN) {
    throw new Error(`速度过高：线速度上限为 ${LINEAR_SPEED_MAX_MM_MIN} mm/min（对应转速 ${LINEAR_SPEED_MAX_MM_MIN} r/min）`);
  }
  return rpm;
}

// 根据注射器内径换算流量(μL/min)上下限：流量 = 线速度 × 截面积。
function flowLimitUlMin(idMm) {
  const area = syringeArea(idMm);
  return {
    min: LINEAR_SPEED_MIN_MM_MIN * area,
    max: LINEAR_SPEED_MAX_MM_MIN * area,
  };
}

// ---------- 国际化 ----------
const I18N = {
  zh: {
    dash_pos: '位置', dash_status: '状态', dash_dispensed: '已注射量', dash_conn: '连接',
    conn_group: '蓝牙连接', connect: '连接蓝牙', disconnect: '断开',
    syringe_group: '注射器', syringe: '规格', syringe_id: '内径(mm)',
    speed_group: '速度/流量', linear: '线速度 mm/min', flow: '流量', flow_unit: '单位', speed_val: '数值',
    flow_correction_factor: '校正系数',
    ctrl_group: '运动控制', cw: '正转', ccw: '反转', stop: '停止/匀速', home: '回零',
    dispense_group: '定量注射', volume: '目标量', start: '开始注射',
    multi_group: '多段行程', multi_add: '添加段', multi_clear: '清空', multi_run: '执行',
    multi_vol: '体积', multi_flow: '流量', multi_dir: '方向', multi_syringe: '注射器内径',
    calib_group: '流量校正', calib_expected: '期望量(μL)', calib_actual: '实际量(μL)',
    calib_go: '开始校正推出', calib_compute: '计算并启用',
    calib_usage: '校正推出始终使用基准行程；定量/多段自动套用当前注射器的校正系数。',
    status_group: '状态详情', status: '状态', direction: '方向', position: '位置', pulses: '脉冲', limit: '限位',
    log_group: '日志',
    nav_control: '控制', nav_dispense: '定量', nav_multi: '多段', nav_calib: '校正', nav_settings: '设置',
    connected: '已连接', disconnected: '未连接', connecting: '连接中...',
    reconnecting: '重连中...', reconn_started: '蓝牙意外断开，正在尝试自动重连...',
    reconnect_ok: '已自动重新连接', reconnect_fail: '自动重连失败，请手动点击「连接蓝牙」',
    dispense_done: '注射完成', dispense_error: '注射出错', start_dispense: '开始注射',
    seg: '段', seg_vol: '体积μL', seg_flow: '流量', seg_dir: '方向',
    calib_done: '校正推出完成，请称量实际量', calib_result: '校正系数',
    err_not_connected: '请先连接蓝牙', err_bt_unsupported: '当前浏览器不支持蓝牙',
    overflow: '超出最大行程 100mm', stopped: '已停止',
  },
  en: {
    dash_pos: 'Position', dash_status: 'Status', dash_dispensed: 'Dispensed', dash_conn: 'Connection',
    conn_group: 'Bluetooth', connect: 'Connect', disconnect: 'Disconnect',
    syringe_group: 'Syringe', syringe: 'Type', syringe_id: 'ID(mm)',
    speed_group: 'Speed/Flow', linear: 'Linear mm/min', flow: 'Flow', flow_unit: 'Unit', speed_val: 'Value',
    flow_correction_factor: 'Calibration factor',
    ctrl_group: 'Control', cw: 'CW', ccw: 'CCW', stop: 'Stop/Const', home: 'Home',
    dispense_group: 'Dispense', volume: 'Volume', start: 'Start',
    multi_group: 'Multi-step', multi_add: 'Add', multi_clear: 'Clear', multi_run: 'Run',
    multi_vol: 'Volume', multi_flow: 'Flow', multi_dir: 'Dir', multi_syringe: 'Syringe ID',
    calib_group: 'Calibration', calib_expected: 'Expected(μL)', calib_actual: 'Actual(μL)',
    calib_go: 'Dispense', calib_compute: 'Compute & Apply',
    calib_usage: 'Calibration dispense always uses baseline travel; dispense/multi apply the factor for the current syringe.',
    status_group: 'Status', status: 'Status', direction: 'Dir', position: 'Pos', pulses: 'Pulses', limit: 'Limit',
    log_group: 'Log',
    nav_control: 'Control', nav_dispense: 'Dispense', nav_multi: 'Multi', nav_calib: 'Calib', nav_settings: 'Settings',
    connected: 'Connected', disconnected: 'Disconnected', connecting: 'Connecting...',
    reconnecting: 'Reconnecting...', reconn_started: 'Bluetooth dropped, auto-reconnecting...',
    reconnect_ok: 'Reconnected automatically', reconnect_fail: 'Auto-reconnect failed, tap Connect manually',
    dispense_done: 'Done', dispense_error: 'Error', start_dispense: 'Start',
    seg: 'Step', seg_vol: 'Vol μL', seg_flow: 'Flow', seg_dir: 'Dir',
    calib_done: 'Dispense done, weigh actual', calib_result: 'Factor',
    err_not_connected: 'Connect Bluetooth first', err_bt_unsupported: 'Bluetooth not supported',
    overflow: 'Overflow 100mm', stopped: 'Stopped',
  },
};

// ============================================================
// 蓝牙 + MODBUS 通信层
// ============================================================
// BLE 透传模块（ZK-BT3）的服务/特征 UUID
const SPP_SERVICE_UUID = '0000fff0-0000-1000-8000-00805f9b34fb'; // 服务 UUID（实测 ZK-BT3 广播）
const BLE_TX_UUID     = '0000fff1-0000-1000-8000-00805f9b34fb'; // 透传特征（Write Without Response + Notify）
const BLE_RX_UUID     = '0000fff1-0000-1000-8000-00805f9b34fb'; // 同一特征，双向：写 + 通知
const TARGET_DEVICE_NAME = 'WuzhiMotor';

// ---------- 通信时序常量（集中管理，便于按实际 BLE 连接参数调整） ----------
const FRAME_GAP_MS = 50;        // 帧间隔：一条命令完成后，隔多久再发下一条
const REPLY_TIMEOUT_MS = 900;   // 响应超时：等控制器回包的最长时间
const WRITE_TIMEOUT_MS = 400;   // BLE 写超时：写入蓝牙特征的最长时间
const DRAIN_WAIT_MS = 20;       // drain 轮询等待队列清空的间隔

// ---------- 业务时序常量 ----------
const POLL_INTERVAL_MS = 500;            // 状态轮询间隔
const WAIT_STOP_POLL_MS = 120;           // 等待停止的轮询间隔
const WAIT_STOP_TIMEOUT_MS = 60000;      // 等待停止的总超时
const DISPENSE_START_SETTLE_MS = 300;    // 定量启动后等控制器进入运行态的时间
const EST_TIMER_MS = 50;                 // 已注射量估算刷新间隔（纯 UI）
const RECONNECT_MAX_ATTEMPTS = 5;        // 断线自动重连最大尝试次数
const RECONNECT_BACKOFF_MS = 1000;       // 重连基础间隔（指数退避：1s,2s,4s,8s,16s）
const RECONNECT_ATTEMPT_TIMEOUT_MS = 10000; // 单次 GATT 连接/特征初始化超时
const WAIT_STOP_GRACE_MS = 30000;        // 长时间注射在预计时长外预留的停止判定余量

class PumpController {
  constructor() {
    this.device = null;
    this.txChar = null;
    this.rxChar = null;
    this.slaveAddr = 1;
    // 严格串行命令队列：任何时刻最多一条命令在等响应（契合 MODBUS 半双工本质）
    // 队列本身即保证"响应归属"——响应回来时，_current 就是唯一的等待者。
    this._queue = [];        // 待发送请求 [{id,pdu,expectReply,resolve,reject,timer}]
    this._current = null;    // 当前在飞、正在等响应的请求（最多一个）
    this._seq = 0;           // 请求序号（日志调试用）
    this._rxbuf = [];        // 接收字节缓冲（MODBUS 帧解析用）
    this._dataListener = (event) => this._onData(event); // 固定引用，重连时可移除旧监听
    // 断线自动重连状态
    this._manualDisconnect = false;   // 用户主动断开标志（true 时不自动重连）
    this._reconnecting = false;       // 是否有重连循环在进行
    this._reconnectEpoch = 0;         // 重连代次号：手动连接/断开时 +1，使旧循环静默退出
  }

  get isConnected() {
    return this.txChar !== null;
  }

  // 连接：按 BLE 透传服务 UUID (FFF0) 过滤（WuzhiMotor），失败则列出所有设备
  async connect() {
    if (!navigator.bluetooth) {
      throw new Error('err_bt_unsupported');
    }
    this._manualDisconnect = false;
    this._abortReconnect();   // 手动连接时，使进行中的自动重连循环静默退出
    this._clearCharacteristics(); // 清除旧引用，连接失败时不得残留“已连接”状态
    const options = {
      filters: [{ services: [SPP_SERVICE_UUID] }],
      optionalServices: [SPP_SERVICE_UUID],
    };
    try {
      this.device = await navigator.bluetooth.requestDevice(options);
    } catch (e) {
      // 用户取消或失败
      throw e;
    }

    this.device.addEventListener('gattserverdisconnected', () => this._onDisconnect());

    // 名字兜底校验：新模块配对名为 WuzhiMotor，名字不符就提醒（可能连错设备）
    const devName = (this.device.name || '').trim();
    if (devName && devName !== TARGET_DEVICE_NAME) {
      console.warn(`设备名不匹配：期望 ${TARGET_DEVICE_NAME}，实际 ${devName}`);
    }

    const chars = await this._setupCharacteristics();
    this._activateCharacteristics(chars);
    return true;
  }

  // 连接 GATT 并获取透传特征 + 开通知（首次连接与自动重连共用）。
  // 只返回局部结果，不直接写 this.txChar/rxChar：避免超时或已取消的旧连接晚到后覆盖新状态。
  async _setupCharacteristics() {
    const server = await this.device.gatt.connect();
    const service = await server.getPrimaryService(SPP_SERVICE_UUID);
    const chars = await service.getCharacteristics();
    let txChar = null;
    let rxChar = null;

    // 透传模块特征匹配（ZK-BT3：FFF1 是双向透传特征，可写+可通知）
    // 1) 按 UUID 精确匹配；2) 回退：按属性挑「可写」当发送、「可通知」当接收
    for (const c of chars) {
      const u = c.uuid.toLowerCase();
      if (!txChar && u === BLE_RX_UUID) txChar = c;
      if (!rxChar && u === BLE_TX_UUID) rxChar = c;
    }
    for (const c of chars) {
      if (!txChar && (c.properties.write || c.properties.writeWithoutResponse)) txChar = c;
      if (!rxChar && (c.properties.notify || c.properties.indicate)) rxChar = c;
    }
    if (!txChar) throw new Error('未找到可写的蓝牙串口特征');
    if (!rxChar) throw new Error('未找到可通知的蓝牙串口特征');

    // 通知是 MODBUS 响应通道，订阅失败必须让连接失败，不能假报成功。
    await rxChar.startNotifications();
    rxChar.addEventListener('characteristicvaluechanged', this._dataListener);
    return { txChar, rxChar };
  }

  _activateCharacteristics(chars) {
    this.txChar = chars.txChar;
    this.rxChar = chars.rxChar;
  }

  _releaseCharacteristics(chars, force = false) {
    // 若同一特征已被新连接激活，旧连接的迟到清理不得移除新监听。
    if (!force && chars && chars.rxChar && chars.rxChar === this.rxChar) return;
    if (chars && chars.rxChar && typeof chars.rxChar.removeEventListener === 'function') {
      chars.rxChar.removeEventListener('characteristicvaluechanged', this._dataListener);
    }
  }

  _clearCharacteristics() {
    this._releaseCharacteristics({ rxChar: this.rxChar }, true);
    this.txChar = null;
    this.rxChar = null;
  }

  _isReconnectActive(epoch) {
    return epoch === this._reconnectEpoch && !this._manualDisconnect;
  }

  // 给单次连接加超时；若底层连接在超时后才完成，只清理监听，绝不激活旧特征。
  async _setupCharacteristicsWithTimeout() {
    const setupPromise = this._setupCharacteristics();
    let timer = null;
    try {
      return await Promise.race([
        setupPromise,
        new Promise((_, reject) => {
          timer = setTimeout(() => reject(new Error('单次自动重连超时')), RECONNECT_ATTEMPT_TIMEOUT_MS);
        }),
      ]);
    } catch (e) {
      setupPromise.then((chars) => {
        this._releaseCharacteristics(chars);
        if (this._manualDisconnect && !this.txChar && this.device && this.device.gatt && this.device.gatt.connected) {
          this.device.gatt.disconnect();
        }
      }).catch(() => {});
      throw e;
    } finally {
      if (timer) clearTimeout(timer);
    }
  }

  // 断线自动重连：指数退避尝试；每次 await 后都核对代次，防止旧连接晚到复活。
  async _tryReconnect() {
    if (this._reconnecting) return;
    this._reconnecting = true;
    const myEpoch = ++this._reconnectEpoch;
    try {
      for (let i = 1; i <= RECONNECT_MAX_ATTEMPTS; i++) {
        await new Promise((r) => setTimeout(r, RECONNECT_BACKOFF_MS * Math.pow(2, i - 1)));
        if (!this._isReconnectActive(myEpoch)) return;
        try {
          const chars = await this._setupCharacteristicsWithTimeout();
          if (!this._isReconnectActive(myEpoch)) {
            this._releaseCharacteristics(chars);
            if (this._manualDisconnect && !this.txChar && this.device.gatt.connected) {
              this.device.gatt.disconnect();
            }
            return;
          }
          this._activateCharacteristics(chars);
          log(`自动重连成功（第 ${i} 次尝试）`);
          if (window._onBtReconnect) window._onBtReconnect();
          return;
        } catch (e) {
          if (!this._isReconnectActive(myEpoch)) return;
          log(`自动重连 ${i}/${RECONNECT_MAX_ATTEMPTS} 失败: ${e.message || e}`);
        }
      }
      if (this._isReconnectActive(myEpoch) && window._onBtReconnectFail) {
        window._onBtReconnectFail();
      }
    } finally {
      // 旧循环不得修改新一轮重连的状态。
      if (myEpoch === this._reconnectEpoch) this._reconnecting = false;
    }
  }

  // 取消进行中的自动重连（手动连接/主动断开时调用）
  _abortReconnect() {
    this._reconnectEpoch++;
    this._reconnecting = false;
  }

  _onDisconnect() {
    this._clearCharacteristics();
    // 断线时主动清理：立即终止在飞请求 + 清空待发队列，避免残留命令悬挂等待
    if (this._current) {
      if (this._current.timer) clearTimeout(this._current.timer);
      this._current.reject(new Error('蓝牙已断开'));
      this._current = null;
    }
    while (this._queue.length) {
      const req = this._queue.shift();
      if (req.timer) clearTimeout(req.timer);
      req.reject(new Error('蓝牙已断开'));
    }
    this._rxbuf = [];
    if (this._manualDisconnect) {
      // 用户主动断开：不重连，走原有回调
      if (window._onBtDisconnect) window._onBtDisconnect();
    } else if (this.device) {
      // 意外掉线（息屏/超出范围）：提示 + 自动重连
      if (window._onBtDisconnectedUnexpected) window._onBtDisconnectedUnexpected();
      this._tryReconnect();
    } else {
      if (window._onBtDisconnect) window._onBtDisconnect();
    }
  }

  // 接收数据（蓝牙通知）：进缓冲 + 尝试解析完整 MODBUS 帧
  _onData(event) {
    const bytes = new Uint8Array(event.target.value.buffer);
    this._rxbuf.push(...Array.from(bytes));
    const hex = Array.from(bytes).map(b => b.toString(16).padStart(2, '0')).join(' ');
    log('RX: ' + hex);
    this._parseRx();
  }

  // 入队一条 MODBUS 命令，返回 Promise（收到响应 / 超时 / 出错才 settle）
  _enqueue(pdu, expectReply = true) {
    return new Promise((resolve, reject) => {
      const req = { id: ++this._seq, pdu, expectReply, resolve, reject, timer: null };
      this._queue.push(req);
      this._process();
    });
  }

  // 严格串行处理器：仅在"没有在飞请求"时才发下一条
  async _process() {
    if (this._current) return;                 // 有命令在等响应，排队等待
    const req = this._queue.shift();
    if (!req) return;
    if (!this.txChar) { req.reject(new Error('未连接')); return this._process(); }

    this._current = req;
    const frame = new Uint8Array(req.pdu.length + 3);
    frame[0] = this.slaveAddr;
    frame.set(req.pdu, 1);
    const crc = crc16(frame.subarray(0, frame.length - 2));
    frame[frame.length - 2] = crc[0];
    frame[frame.length - 1] = crc[1];

    const hex = Array.from(frame).map(b => b.toString(16).padStart(2, '0')).join(' ');
    try {
      const writeTask = this.txChar.properties.writeWithoutResponse
        ? this.txChar.writeValueWithoutResponse(frame)
        : this.txChar.writeValue(frame);
      await Promise.race([
        writeTask,
        new Promise((_, rej) => setTimeout(() => rej(new Error('写超时')), WRITE_TIMEOUT_MS)),
      ]);
      log(`TX[#${req.id}]: ` + hex);
    } catch (err) {
      // 写失败：明确报错并结束当前命令，绝不"假装发完"继续（避免幽灵命令乱序）
      log(`TX[#${req.id}]失败: ` + (err && err.message ? err.message : err));
      req.reject(err);
      return this._finishCurrent();
    }

    if (req.expectReply) {
      // 启动响应超时，响应由 _parseRx → _deliverResponse 交付
      req.timer = setTimeout(() => this._onTimeout(req), REPLY_TIMEOUT_MS);
    } else {
      this._finishCurrent();
    }
  }

  _onTimeout(req) {
    if (this._current !== req) return;
    log(`RX[#${req.id}] 响应超时`);
    req.reject(new Error('响应超时'));
    this._finishCurrent();
  }

  // 结束当前命令：清超时、清空在飞标记，隔 FRAME_GAP_MS 再处理下一条
  _finishCurrent() {
    if (this._current && this._current.timer) clearTimeout(this._current.timer);
    this._current = null;
    setTimeout(() => this._process(), FRAME_GAP_MS);
  }

  // 解析到一条完整响应帧时调用：交付给当前在飞的请求（严格串行下即唯一等待者）
  _deliverResponse(fn, frame) {
    const req = this._current;
    if (!req) { log('RX: 无等待者，丢弃迟到帧'); return; }
    if (fn & 0x80) {                           // MODBUS 异常响应
      const code = frame[2];
      req.reject(new Error(`MODBUS异常 fn=${fn & 0x7F} code=${code}`));
    } else {
      req.resolve(frame);
    }
    this._finishCurrent();
  }

  // MODBUS 帧解析：从接收缓冲切出完整帧，CRC 校验后交付
  _parseRx() {
    while (this._rxbuf.length >= 5) {
      // 帧头 = 从机地址（可配置，不再硬编码 0x01）
      const idx = this._rxbuf.indexOf(this.slaveAddr);
      if (idx < 0) { this._rxbuf = []; return; }
      if (idx > 0) this._rxbuf.splice(0, idx);

      const fn = this._rxbuf[1];
      const baseFn = fn & 0x7F;
      let frameLen = 0;
      if (fn & 0x80) {
        frameLen = 5;                          // 异常响应：地址+功能码+错误码+CRC(2)
      } else if (baseFn === 0x03 || baseFn === 0x04) {
        if (this._rxbuf.length < 3) return;
        frameLen = 3 + this._rxbuf[2] + 2;     // 地址+功能码+字节数+数据+CRC(2)
      } else if (baseFn === 0x06 || baseFn === 0x10) {
        frameLen = 8;                          // 地址+功能码+寄存器(2)+值(2)+CRC(2)
      } else {
        this._rxbuf.splice(0, 1);              // 未知功能码，丢一字节继续找
        continue;
      }
      if (this._rxbuf.length < frameLen) return;

      const frame = this._rxbuf.slice(0, frameLen);
      this._rxbuf.splice(0, frameLen);
      const crc = crc16(frame.slice(0, frameLen - 2));
      if (crc[0] !== frame[frameLen - 2] || crc[1] !== frame[frameLen - 1]) {
        continue;                              // CRC 不符，丢弃该帧
      }
      this._deliverResponse(fn, frame);
    }
  }

  // 等队列清空（关键操作前调用，确保从干净状态启动）
  async drain() {
    while (this._current || this._queue.length) {
      await new Promise((r) => setTimeout(r, DRAIN_WAIT_MS));
    }
  }

  // 读保持寄存器（功能码 03），返回寄存器值数组
  async readRegs(addr, count) {
    const pdu = new Uint8Array(5);
    pdu[0] = 0x03;
    pdu[1] = (addr >> 8) & 0xFF;
    pdu[2] = addr & 0xFF;
    pdu[3] = (count >> 8) & 0xFF;
    pdu[4] = count & 0xFF;
    const frame = await this._enqueue(pdu, true);
    const byteCount = frame[2];
    const data = frame.slice(3, 3 + byteCount);
    const regs = [];
    for (let i = 0; i + 1 < data.length; i += 2) {
      regs.push((data[i] << 8) | data[i + 1]);
    }
    return regs;
  }

  // 写单个寄存器（功能码 06），校验回显后返回
  async writeReg(addr, value) {
    const pdu = new Uint8Array(5);
    pdu[0] = 0x06;
    pdu[1] = (addr >> 8) & 0xFF;
    pdu[2] = addr & 0xFF;
    pdu[3] = (value >> 8) & 0xFF;
    pdu[4] = value & 0xFF;
    const frame = await this._enqueue(pdu, true);
    // 回显校验：寄存器地址 + 值应与请求一致
    const echoAddr = (frame[2] << 8) | frame[3];
    const echoVal = (frame[4] << 8) | frame[5];
    if (echoAddr !== addr || echoVal !== (value & 0xFFFF)) {
      throw new Error(`写回显不符 addr=${echoAddr} val=${echoVal}`);
    }
    return true;
  }

  // 运行命令
  async run(cmd) {
    await this.writeReg(REG.run_cmd, RUN_CMD[cmd]);
  }

  // 速度最终防线：NaN/非正数抛错（绝不静默写 0），超上限夹紧到硬件极限
  async setCwSpeed(rpm) {
    const v = Math.round(sanitizeRpm(rpm) * 10);
    await this.writeReg(REG.cw_speed, v & 0xFFFF);
  }
  async setCcwSpeed(rpm) {
    const v = Math.round(sanitizeRpm(rpm) * 10);
    await this.writeReg(REG.ccw_speed, v & 0xFFFF);
  }
  async setCwPulses(pulses) {
    await this.writeReg(REG.cw_pulse_low, pulses & 0xFFFF);
    await this.writeReg(REG.cw_pulse_high, (pulses >> 16) & 0xFFFF);
  }
  async setCcwPulses(pulses) {
    await this.writeReg(REG.ccw_pulse_low, pulses & 0xFFFF);
    await this.writeReg(REG.ccw_pulse_high, (pulses >> 16) & 0xFFFF);
  }

  async disconnect() {
    this._manualDisconnect = true;   // 主动断开：不触发自动重连
    this._abortReconnect();         // 取消进行中的自动重连
    if (this.device && this.device.gatt && this.device.gatt.connected) {
      this.device.gatt.disconnect();
    }
    this._clearCharacteristics();
  }
}

// ============================================================
// 应用主逻辑
// ============================================================
const controller = new PumpController();

// 应用状态
let lang = 'zh';
let syringeIdMm = 14.70;
let calibFactor = 1.0;
let calibFactors = {};   // 按注射器内径保存：{ "14.70": 0.965 }
const CALIBRATION_STORAGE_KEY = 'shar-pump-calibration-v1';
let dispenseActive = false;
let dispenseStartTime = 0;
let dispenseDuration = 0;
let dispenseTargetUl = 0;
let multiSteps = [];   // [{vol, flow, flowUnit, dir, id}]
let pollTimer = null;
let estTimer = null;

// ---------- 校正系数持久化（按注射器内径区分） ----------
function calibrationKey(idMm) {
  return Number(idMm).toFixed(2);
}
function getCalibFactor(idMm) {
  const factor = calibFactors[calibrationKey(idMm)];
  return Number.isFinite(factor) && factor > 0 ? factor : 1.0;
}
function loadCalibrationFactors() {
  try {
    const saved = JSON.parse(localStorage.getItem(CALIBRATION_STORAGE_KEY) || '{}');
    if (!saved || typeof saved !== 'object' || Array.isArray(saved)) return;
    for (const [key, value] of Object.entries(saved)) {
      if (Number.isFinite(value) && value > 0) calibFactors[key] = value;
    }
  } catch (e) {
    calibFactors = {};
  }
}
function saveCalibFactor(idMm, factor) {
  calibFactors[calibrationKey(idMm)] = factor;
  try {
    localStorage.setItem(CALIBRATION_STORAGE_KEY, JSON.stringify(calibFactors));
    return true;
  } catch (e) {
    return false;   // 当前页面仍启用；浏览器禁止存储时仅不跨刷新保留
  }
}

// ---------- DOM 引用 ----------
function $(id) { return document.getElementById(id); }

// ---------- 国际化 ----------
function t(key) {
  return (I18N[lang] && I18N[lang][key]) || key;
}
function applyI18n() {
  document.querySelectorAll('[data-i18n]').forEach(el => {
    el.textContent = t(el.getAttribute('data-i18n'));
  });
  // 更新动态文案
  if (controller.isConnected) {
    setConnState(t('connected'), true);
  } else {
    setConnState(t('disconnected'), false);
  }
  updateCalibDisplays();
}

function updateCalibDisplays() {
  const factorText = calibFactor.toFixed(4);
  if ($('calibResult')) {
    $('calibResult').textContent = lang === 'zh'
      ? `${t('calib_result')} = ${factorText}（已启用）`
      : `${t('calib_result')} = ${factorText} (active)`;
  }
  if ($('dispenseCalibHint')) {
    $('dispenseCalibHint').textContent = lang === 'zh'
      ? `当前校正系数 ${factorText}：定量/多段按“目标量 ÷ 系数”补偿行程`
      : `Factor ${factorText}: dispense/multi travel = target / factor`;
  }
  syncFlowCorrectionDisplay();
}

function syncFlowCorrectionDisplay() {
  // 控制页的流量修正系数为只读，直接展示校正页算出的校正系数。
  const el = $('inpFlowCorrectionFactor');
  if (el) el.value = calibFactor.toFixed(4);
}

// ---------- 日志 ----------
function log(msg) {
  const box = $('logBox');
  const time = new Date().toTimeString().slice(0, 8);
  box.textContent += `[${time}] ${msg}\n`;
  box.scrollTop = box.scrollHeight;
}

// ---------- 连接状态显示 ----------
function setConnState(text, connected) {
  $('connState').textContent = text;
  $('dashConn').textContent = connected ? 'COM-BT' : text;
  $('dashConn').className = 'dash-value' + (connected ? ' connected' : '');
  $('connState').className = 'hint' + (connected ? ' connected' : '');
}

// ---------- 读状态（直接 await 读寄存器，响应归属由通信层严格串行保证） ----------
async function readStatusAsync() {
  // 001A状态 001B方向 001C型号 001D固件 001E脉冲低 001F脉冲高（连续 6 个寄存器）
  const regs = await controller.readRegs(REG.run_status, 6);
  if (regs.length < 6) throw new Error('响应长度不足');
  return {
    status: regs[0],
    dir: regs[1],
    total_pulse: ((regs[5] << 16) | regs[4]) >>> 0,
  };
}

// ---------- 状态轮询 ----------
function startPolling() {
  if (pollTimer) return;
  pollTimer = setInterval(pollStatus, POLL_INTERVAL_MS);
}
function stopPolling() {
  if (pollTimer) { clearInterval(pollTimer); pollTimer = null; }
}

// 重入保护：上一次轮询未完成则跳过本次，避免响应慢时请求在队列里堆积
let polling = false;
async function pollStatus() {
  if (!controller.isConnected || polling) return;
  polling = true;
  try {
    const st = await readStatusAsync();
    const statusTxt = (lang === 'zh' ? STATUS : STATUS_EN)[st.status] || String(st.status);
    const dirTxt = (lang === 'zh' ? DIRECTION : DIRECTION_EN)[st.dir] || String(st.dir);
    const posMm = pulsesToMm(st.total_pulse);
    $('valStatus').textContent = statusTxt;
    $('valDir').textContent = dirTxt;
    $('valPos').textContent = posMm.toFixed(3) + ' mm';
    $('valPulse').textContent = String(st.total_pulse);
    $('dashStatus').textContent = statusTxt;
    $('dashPos').textContent = posMm.toFixed(3) + ' mm';
  } catch (e) {
    // 轮询失败静默
  } finally {
    polling = false;
  }
}

// ---------- 定量注射（模式4：转指定脉冲自动停） ----------
async function dispenseMode4(targetPulses, direction) {
  // 0. 先清空队列里残留的命令（如轮询读），确保从干净状态启动
  await controller.drain();
  // 1. 模式 4
  await controller.writeReg(REG.mode, 4);
  await controller.writeReg(REG.cycles, 1);
  // 2. 写脉冲数
  if (direction === 'ccw') {
    await controller.setCcwPulses(targetPulses);
    await controller.setCwPulses(0);
  } else {
    await controller.setCwPulses(targetPulses);
    await controller.setCcwPulses(0);
  }
  // 3. 启动
  await controller.run(direction);
  // 4. 启动后等一拍，让控制器真正进入运行态，避免 waitForStop 读到启动前残留的停止态
  await sleep(DISPENSE_START_SETTLE_MS);
}

function stopWaitTimeoutMs(durationSeconds) {
  if (!Number.isFinite(durationSeconds) || durationSeconds < 0) {
    throw new Error('无法计算有效的注射时长');
  }
  // 慢速长注射按预计时长 + 余量等待，不再被固定 60s 提前截断。
  return Math.max(WAIT_STOP_TIMEOUT_MS, Math.ceil(durationSeconds * 1000) + WAIT_STOP_GRACE_MS);
}

async function waitForStop(timeoutMs = WAIT_STOP_TIMEOUT_MS) {
  // 单纯轮询"等停止"：连续读到 status==0 两次判定停止。
  // dispenseMode4 启动后已等 DISPENSE_START_SETTLE_MS，避免读到启动前残留的 0。
  const t0 = Date.now();
  let stopCount = 0;
  while (Date.now() - t0 < timeoutMs) {
    try {
      const st = await readStatusAsync();
      if (st.status === 0) {
        stopCount++;
        if (stopCount >= 2) return true;
      } else {
        stopCount = 0;
      }
    } catch (e) { stopCount = 0; }
    await sleep(WAIT_STOP_POLL_MS);
  }
  throw new Error('等待停止超时：泵可能仍在运行，请检查状态；后续流程已中止');
}

function sleep(ms) { return new Promise(r => setTimeout(r, ms)); }

// ---------- 时间匀速估算 ----------
function startEstTimer() {
  if (estTimer) clearInterval(estTimer);
  estTimer = setInterval(updateEstDispensed, EST_TIMER_MS);
}
function updateEstDispensed() {
  if (!dispenseActive) { clearInterval(estTimer); estTimer = null; return; }
  if (dispenseDuration <= 0) return;
  const elapsed = (Date.now() - dispenseStartTime) / 1000.0;
  const ratio = Math.min(elapsed / dispenseDuration, 1.0);
  const estUl = dispenseTargetUl * ratio;
  $('dashDispensed').textContent = estUl.toFixed(1) + ' μL';
  if (ratio >= 1.0) finishDispense();
}
function finishDispense() {
  if (!dispenseActive) return;
  dispenseActive = false;
  if (estTimer) { clearInterval(estTimer); estTimer = null; }
  $('dashDispensed').textContent = dispenseTargetUl.toFixed(1) + ' μL';
}

// ---------- 速度设置 ----------
// 单位统一为 μL/min（线速度 mm/min 与流量 μL/min 二选一，不再提供其他流量单位）。
const FLOW_UNIT = 'ul_min';

function flowToRpm(flow, idMm, unit) {
  const mmMin = flowToMmMin(flow, idMm, unit);
  return mmMinToRpm(mmMin);
}
function isFlowCorrectionEnabled(isLinear, unit) {
  return !isLinear && unit === 'ul_min';
}
// 校验线速度或流量输入是否落在 [0.1, 200] mm/min 线速度区间内（流量按内径换算）。
function assertSpeedWithinLimits(speed, isLinear, idMm, unit) {
  if (isLinear) {
    // 线速度直接按 mm/min 校验
    if (speed < LINEAR_SPEED_MIN_MM_MIN) {
      throw new Error(`线速度过低：下限为 ${LINEAR_SPEED_MIN_MM_MIN} mm/min`);
    }
    if (speed > LINEAR_SPEED_MAX_MM_MIN) {
      throw new Error(`线速度过高：上限为 ${LINEAR_SPEED_MAX_MM_MIN} mm/min`);
    }
  } else {
    // 流量按内径换算回线速度再校验
    const area = syringeArea(idMm);
    const mmMin = flowToUlMin(speed, unit) / area;
    if (mmMin < LINEAR_SPEED_MIN_MM_MIN) {
      throw new Error(`流量过低：对应线速度 ${mmMin.toFixed(3)} mm/min，低于下限 ${LINEAR_SPEED_MIN_MM_MIN} mm/min`);
    }
    if (mmMin > LINEAR_SPEED_MAX_MM_MIN) {
      throw new Error(`流量过高：对应线速度 ${mmMin.toFixed(3)} mm/min，高于上限 ${LINEAR_SPEED_MAX_MM_MIN} mm/min`);
    }
  }
}
function correctedCommandFlowUlMin(targetFlowUlMin, factor) {
  if (!Number.isFinite(targetFlowUlMin) || targetFlowUlMin <= 0) {
    throw new Error('目标流量必须大于 0');
  }
  if (!Number.isFinite(factor) || factor <= 0) {
    throw new Error('流量修正系数必须是大于 0 的有效数值');
  }
  return targetFlowUlMin / factor;
}
function resolveSpeedRpm(speed, isLinear, idMm, unit, flowCorrectionFactor = 1.0) {
  let rpm;
  if (isLinear) {
    rpm = mmMinToRpm(speed);
  } else {
    // 仅流量 + μL/min 使用新系数；其他单位与多段旧调用保持原行为。
    const commandFlow = isFlowCorrectionEnabled(isLinear, unit)
      ? correctedCommandFlowUlMin(speed, flowCorrectionFactor)
      : speed;
    rpm = flowToRpm(commandFlow, idMm, unit);
  }
  return sanitizeRpm(rpm);
}
function readControlSpeedRpm() {
  const speed = parseFloat($('inpSpeed').value);
  if (!Number.isFinite(speed) || speed <= 0) {
    throw new Error('速度输入无效：请输入大于 0 的数值');
  }
  const isLinear = $('radLinear').checked;
  const unit = FLOW_UNIT;   // 单位固定为 μL/min
  // 软件层硬性限制：先对用户输入做线速度/流量上下限校验。
  assertSpeedWithinLimits(speed, isLinear, syringeIdMm, unit);
  const correctionEnabled = isFlowCorrectionEnabled(isLinear, unit);
  // 流量修正系数不可人工修改，直接使用校正页算出的校正系数（calibFactor）。
  const factor = correctionEnabled ? calibFactor : 1.0;
  const rpm = resolveSpeedRpm(speed, isLinear, syringeIdMm, unit, factor);
  if (correctionEnabled) {
    const commandFlow = correctedCommandFlowUlMin(speed, factor);
    log(`流量修正：目标 ${speed.toFixed(3)} μL/min ÷ 校正系数 ${factor.toFixed(4)} = 指令 ${commandFlow.toFixed(3)} μL/min，转速 ${rpm.toFixed(3)} r/min`);
  }
  return rpm;
}
function updateFlowCorrectionVisibility() {
  const visible = isFlowCorrectionEnabled($('radLinear').checked, FLOW_UNIT);
  $('flowCorrectionRow').style.display = visible ? 'flex' : 'none';
  if (visible) syncFlowCorrectionDisplay();
}
// 数值输入的单位提示随线速度/流量切换：线速度 → mm/min，流量 → μL/min。
function updateSpeedUnitDisplay() {
  const isLinear = $('radLinear') ? $('radLinear').checked : true;
  const unitEl = $('speedUnit');
  if (unitEl) unitEl.textContent = isLinear ? 'mm/min' : 'μL/min';
}
async function applySpeed(rpm) {
  // 调用方只计算一次最终 rpm；此处仅下发，避免定量时长与实际速度不一致。
  await controller.setCwSpeed(rpm);
  await controller.setCcwSpeed(rpm);
}

// ---------- 事件绑定 ----------
function bindEvents() {
  // 语言切换
  $('langZh').onclick = () => { lang = 'zh'; $('langZh').className = 'lang-btn active'; $('langEn').className = 'lang-btn'; applyI18n(); };
  $('langEn').onclick = () => { lang = 'en'; $('langEn').className = 'lang-btn active'; $('langZh').className = 'lang-btn'; applyI18n(); };

  // 底部导航
  document.querySelectorAll('.nav-item').forEach(btn => {
    btn.onclick = () => switchPage(btn.getAttribute('data-page'));
  });

  // 蓝牙连接
  $('btnConnect').onclick = async () => {
    try {
      setConnState(t('connecting'), false);
      await controller.connect();
      setConnState(t('connected'), true);
      log('蓝牙已连接');
      startPolling();
      // 写入电机身份参数（与电脑版一致）——写失败不阻断连接状态
      try {
        await controller.writeReg(REG.pulse_per_rev, PULSES_PER_MM);
      } catch (err) {
        log('写电机参数失败: ' + (err.message || err));
      }
    } catch (e) {
      if (e.name === 'NotFoundError') {
        setConnState(t('disconnected'), false);
        log('未选择设备');
      } else if (e.message === 'err_bt_unsupported') {
        alert(t('err_bt_unsupported'));
        setConnState(t('disconnected'), false);
      } else {
        setConnState(t('disconnected'), false);
        log('连接失败: ' + (e.message || e));
      }
    }
  };

  $('btnDisconnect').onclick = async () => {
    await controller.disconnect();
    stopPolling();
    setConnState(t('disconnected'), false);
    log('已断开');
  };

  // 蓝牙断开回调（主动断开）
  window._onBtDisconnect = () => {
    stopPolling();
    setConnState(t('disconnected'), false);
    log('蓝牙连接断开');
  };

  // 蓝牙意外掉线（息屏/超出范围）：提示并等待自动重连
  window._onBtDisconnectedUnexpected = () => {
    stopPolling();
    setConnState(t('reconnecting'), false);
    log(t('reconn_started'));
  };

  // 自动重连成功：恢复轮询与显示
  window._onBtReconnect = () => {
    setConnState(t('connected'), true);
    startPolling();
    log(t('reconnect_ok'));
  };

  // 自动重连全部失败：引导手动连接
  window._onBtReconnectFail = () => {
    setConnState(t('disconnected'), false);
    log(t('reconnect_fail'));
    alert(t('reconnect_fail'));
  };

  // 流量修正输入项仅在「流量 + μL/min」时显示；单位随线速度/流量切换（mm/min ↔ μL/min）
  $('radLinear').addEventListener('change', () => {
    updateFlowCorrectionVisibility();
    updateSpeedUnitDisplay();
  });
  $('radFlow').addEventListener('change', () => {
    updateFlowCorrectionVisibility();
    updateSpeedUnitDisplay();
  });

  // 注射器选择
  $('selSyringe').onchange = () => {
    const v = $('selSyringe').value;
    if (v) syringeIdMm = parseFloat(v);
    $('inpId').value = syringeIdMm.toFixed(2);
    calibFactor = getCalibFactor(syringeIdMm);
    updateCalibDisplays();
  };
  $('inpId').onchange = () => {
    syringeIdMm = parseFloat($('inpId').value) || syringeIdMm;
    calibFactor = getCalibFactor(syringeIdMm);
    updateCalibDisplays();
  };

  // 点动（按住转，松开停）
  bindJog($('btnCw'), 'cw');
  bindJog($('btnCcw'), 'ccw');

  // 停止
  $('btnStop').onclick = async () => {
    if (!controller.isConnected) { alert(t('err_not_connected')); return; }
    try {
      await controller.run('stop');
      clearJogActive();
      if (dispenseActive) finishDispense();
      log(t('stopped'));
    } catch (e) { log('停止出错: ' + e.message); }
  };

  // 回零
  $('btnHome').onclick = async () => {
    if (!controller.isConnected) { alert(t('err_not_connected')); return; }
    try {
      await controller.writeReg(REG.mode, 3); // 连续模式
      await applySpeed(readControlSpeedRpm());
      await controller.run('cw');
      log('回零中...');
    } catch (e) { log('回零出错: ' + e.message); }
  };

  // 定量注射
  $('btnStart').onclick = async () => {
    if (!controller.isConnected) { alert(t('err_not_connected')); return; }
    const vol = parseFloat($('inpVolume').value) || 0;
    if (vol <= 0) return;
    // 系数 < 1 表示实际出量偏少，需增加指令行程：指令量 = 目标量 / 系数。
    const commandVol = calibratedCommandVolumeUl(vol, calibFactor);
    const mm = commandVol / syringeArea(syringeIdMm);
    if (mm > 100.0) { alert(t('overflow')); return; }
    // 流量修正后的最终 rpm 只计算一次，同时用于实际下发与预计完成时间。
    let actualRpm;
    try {
      actualRpm = readControlSpeedRpm();
    } catch (e) {
      alert(e.message || e);
      return;
    }
    dispenseTargetUl = vol;
    dispenseDuration = dispenseDurationSeconds(commandVol, actualRpm, syringeIdMm);
    dispenseStartTime = Date.now();
    dispenseActive = true;
    $('dashDispensed').textContent = '0 μL';
    startEstTimer();

    const pulses = mmToPulses(mm);
    log(t('start_dispense') + ' ' + vol + ' μL');
    if (calibFactor !== 1.0) {
      log(`校正已启用：系数 ${calibFactor.toFixed(4)}，指令换算量 ${commandVol.toFixed(3)} μL，脉冲 ${pulses}`);
    }
    stopPolling(); // 执行期间暂停轮询，让 waitForStop 独占读状态
    try {
      await applySpeed(actualRpm);
      await dispenseMode4(pulses, 'cw');
      await waitForStop(stopWaitTimeoutMs(dispenseDuration));
      finishDispense();
      log(t('dispense_done') + ' ' + vol + ' μL');
    } catch (e) {
      log(t('dispense_error') + ': ' + (e.message || e));
    }
    startPolling();
  };

  // 多段
  $('btnMultiAdd').onclick = () => {
    const vol = parseFloat($('inpMultiVol').value) || 0;
    const flow = parseFloat($('inpMultiFlow').value) || 0;
    const flowUnit = FLOW_UNIT;   // 单位固定为 μL/min
    const dir = $('selMultiDir').value;
    const id = parseFloat($('inpMultiId').value) || syringeIdMm;
    if (vol <= 0 || flow <= 0) { log('请输入有效的体积和流量'); return; }
    // 软件层硬性限制：流量按内径换算回线速度后校验上下限。
    try {
      assertSpeedWithinLimits(flow, false, id, flowUnit);
    } catch (e) {
      log(e.message || e);
      return;
    }
    multiSteps.push({ vol, flow, flowUnit, dir, id });
    renderMulti();
  };
  $('btnMultiClear').onclick = () => { multiSteps = []; renderMulti(); };
  $('btnMultiRun').onclick = async () => {
    if (!controller.isConnected) { alert(t('err_not_connected')); return; }
    if (!multiSteps.length) return;
    log(`执行 ${multiSteps.length} 段行程`);
    stopPolling(); // 执行期间暂停轮询，让 waitForStop 独占读状态
    let allCompleted = true;
    for (let i = 0; i < multiSteps.length; i++) {
      const s = multiSteps[i];
      const factor = getCalibFactor(s.id);
      const commandVol = calibratedCommandVolumeUl(s.vol, factor);
      const commandFlow = s.flow / factor;   // 流速同样除以校正系数，保证体积与流速同比例补偿、时长不变
      const mm = commandVol / syringeArea(s.id);
      const pulses = mmToPulses(mm);
      log(`${t('seg')} ${i + 1}: ${s.vol} μL @ ${s.flow} ${s.flowUnit} ${s.dir === 'cw' ? t('cw') : t('ccw')}`);
      if (factor !== 1.0) log(`校正已启用：系数 ${factor.toFixed(4)}，指令换算量 ${commandVol.toFixed(3)} μL，指令流量 ${commandFlow.toFixed(3)} ${s.flowUnit}`);
      try {
        // 使用最终实际 rpm 和校正后的指令量计算本段等待时间（体积、流速都除以系数，时长不变）。
        const rpm = resolveSpeedRpm(commandFlow, false, s.id, s.flowUnit);
        const durationSeconds = dispenseDurationSeconds(commandVol, rpm, s.id);
        if (s.dir === 'cw') {
          await controller.setCwSpeed(rpm);
        } else {
          await controller.setCcwSpeed(rpm);
        }
        await dispenseMode4(pulses, s.dir);
        await waitForStop(stopWaitTimeoutMs(durationSeconds));
      } catch (e) {
        allCompleted = false;
        log(`${t('seg')} ${i + 1} 出错: ${e.message}；后续段已中止`);
        break;
      }
    }
    startPolling();
    log(allCompleted ? '多段执行完成' : '多段执行已中止（后续段未执行）');
  };

  // 校正
  $('btnCalibGo').onclick = async () => {
    if (!controller.isConnected) { alert(t('err_not_connected')); return; }
    const exp = parseFloat($('inpCalibExp').value) || 0;
    if (exp <= 0) { alert('期望量必须大于 0'); return; }
    // 校正基准推出必须绕开旧体积系数，否则重复校正会不断叠加补偿。
    const mm = exp / syringeArea(syringeIdMm);
    const pulses = mmToPulses(mm);
    log(`开始校正推出 ${exp} μL（基准行程，不套用旧系数）`);
    stopPolling();
    try {
      const rpm = readControlSpeedRpm();
      const durationSeconds = dispenseDurationSeconds(exp, rpm, syringeIdMm);
      await controller.setCwSpeed(rpm);
      await dispenseMode4(pulses, 'cw');
      await waitForStop(stopWaitTimeoutMs(durationSeconds));
      log(t('calib_done'));
    } catch (e) { log('校正出错: ' + e.message); }
    startPolling();
  };

  $('btnCalibCompute').onclick = () => {
    const exp = parseFloat($('inpCalibExp').value) || 0;
    const act = parseFloat($('inpCalibAct').value) || 0;
    if (exp <= 0 || act <= 0) { alert('期望量和实际量都必须大于 0'); return; }
    calibFactor = act / exp;
    const saved = saveCalibFactor(syringeIdMm, calibFactor);
    updateCalibDisplays();
    log(`${t('calib_result')} = ${calibFactor.toFixed(4)}，定量/多段已启用${saved ? '，已保存' : '（浏览器未允许持久保存）'}`);
  };
}

// 点动激活状态（cw/ccw 哪个在转），供全局清除
const jogState = { cw: false, ccw: false };

function clearJogActive() {
  jogState.cw = false;
  jogState.ccw = false;
  const b1 = $('btnCw'), b2 = $('btnCcw');
  if (b1) b1.classList.remove('jog-active');
  if (b2) b2.classList.remove('jog-active');
}

function bindJog(btn, direction) {
  btn.addEventListener('click', async () => {
    if (!controller.isConnected) { alert(t('err_not_connected')); return; }
    if (jogState[direction]) {
      // 已在转 → 停止
      jogState[direction] = false;
      btn.classList.remove('jog-active');
      try { await controller.run('stop'); } catch (e) {}
      log(direction === 'cw' ? '正转停止' : '反转停止');
      startPolling();
    } else {
      // 未转 → 开始转
      clearJogActive(); // 先停另一方向
      jogState[direction] = true;
      btn.classList.add('jog-active');
      stopPolling();
      try {
        await controller.writeReg(REG.mode, 3); // 连续模式
        await applySpeed(readControlSpeedRpm());
        await controller.run(direction);
        log(direction === 'cw' ? '正转开始' : '反转开始');
      } catch (e) {
        log('点动出错: ' + e.message);
        jogState[direction] = false;
        btn.classList.remove('jog-active');
      }
    }
  });
}

function switchPage(page) {
  document.querySelectorAll('.page').forEach(p => p.classList.remove('active'));
  $('page-' + page).classList.add('active');
  document.querySelectorAll('.nav-item').forEach(n => {
    n.classList.toggle('active', n.getAttribute('data-page') === page);
  });
}

function renderMulti() {
  const list = $('multiList');
  list.innerHTML = '';
  multiSteps.forEach((s, i) => {
    const div = document.createElement('div');
    div.className = 'multi-item';
    const dirTxt = s.dir === 'cw' ? t('cw') : t('ccw');
    const id = (s.id != null ? s.id : syringeIdMm);
    div.textContent = `${t('seg')} ${i + 1}: ${s.vol} μL @ ${s.flow} ${s.flowUnit} ${dirTxt} (Ø${id}mm)`;
    list.appendChild(div);
  });
}

// ---------- 初始化 ----------
function init() {
  // 填充注射器预设
  const sel = $('selSyringe');
  for (const [name, idd] of Object.entries(SYRINGE_PRESETS)) {
    const opt = document.createElement('option');
    opt.value = idd;
    opt.textContent = `${name} (Ø${idd}mm)`;
    sel.appendChild(opt);
  }
  sel.value = '14.70';
  loadCalibrationFactors();
  calibFactor = getCalibFactor(syringeIdMm);

  applyI18n();
  bindEvents();
  updateFlowCorrectionVisibility();
  updateSpeedUnitDisplay();

  // 注册 Service Worker
  if ('serviceWorker' in navigator) {
    navigator.serviceWorker.register('sw.js').catch(() => {});
  }

  setConnState(t('disconnected'), false);
}

init();
