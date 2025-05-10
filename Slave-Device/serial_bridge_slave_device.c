/**
* @author Zheng Junzhe
* @version 1.1.0
* @brief 基础下传协议，仅包含需要高FPS发送的信息
* @warning 禁止更改
*
* @param INSTimeCost from BMI088_Read to CDC_Send2miniPC_Data Time cost, in milliseconds
* @param q_w Quaternion w
* @param q_x Quaternion x
* @param q_y Quaternion y
* @param q_z Quaternion z
* @param autoaim_mode 自瞄模式 (normal: 0x00, autoaim: 0x01, small_rune: 0x02, big_rune: 0x03)
 *
 * 一个通讯协议的例子
*/
typedef struct
{
 float   INSTimeCost;  // from BMI088_Read to CDC_Send2miniPC_Data Time cost, in milliseconds
 float   q_w;          // Quaternion w
 float   q_x;          // Quaternion x
 float   q_y;          // Quaternion y
 float   q_z;          // Quaternion z
 uint8_t autoaim_mode; // 自瞄模式
} __attribute__((__packed__)) UploadCMD_1;

typedef enum
{
  SOF_1 = 0xA5,
  SOF_2 = 0x5A,
  EOF_1 = 0xFF
} KeyFrame;

/**
 * @brief CRC16校验
 * @param data
 * @param len
 * @return CRC16校验值
 *
 * 使用直接法计算CRC16值
 */
uint16_t CRC16_Check(const uint8_t *data, uint8_t len)
{
  uint16_t crc_16 = 0xFFFF;
  for (uint8_t i = 0; i < len; ++i) {
    crc_16 ^= data[i];
    uint8_t state;
    for (uint8_t j = 0; j < 8; ++j) {
      state = crc_16 & 0x01;
      crc_16 >>= 1;
      if (state)
        crc_16 ^= 0xA001;
    }
  }
  return crc_16;
}

/**
 * @brief 将封装之后的数据包加入缓冲区
 * @param cmd
 * @param data
 * @param length
 * @param send_buffer
 * @param offset
 */
void addPacket2Buff(uint8_t cmd, const uint8_t *data, uint16_t length, uint8_t *send_buffer, uint16_t *offset)
{
  uint16_t head = *offset;
  send_buffer[(*offset)++] = SOF_1;
  send_buffer[(*offset)++] = SOF_2;
  send_buffer[(*offset)++] = length;
  send_buffer[(*offset)++] = cmd;

  for (uint16_t i = 0; i < length; ++i) {
    send_buffer[(*offset)++] = data[i];
  }
  uint16_t crc16 = CRC16_Check(send_buffer + head, length + 4);
  send_buffer[(*offset)++] = crc16 >> 8;
  send_buffer[(*offset)++] = crc16 & EOF_1;
  send_buffer[(*offset)++] = EOF_1;
}

/**
 * @brief 将封装之后的数据包直接发送
 * @param cmd
 * @param data
 * @param length
 * @param send_func 发送函数指针
 * @return Following USB Device status
 */
USBD_StatusTypeDef sendData_CDC(uint8_t cmd, const uint8_t *data, uint16_t length, uint8_t (*send_func)(uint8_t *Buf, uint16_t Len))
{
  static uint8_t send_buf[CDC_TX_BUF_SIZE];
  uint8_t cnt = 0;

  send_buf[cnt++] = SOF_1;
  send_buf[cnt++] = SOF_2;
  send_buf[cnt++] = length;
  send_buf[cnt++] = cmd;

  for (uint16_t i = 0; i < length; ++i) {
    send_buf[cnt++] = data[i]; // data
  }
  uint16_t crc16 = CRC16_Check(send_buf, length + 4);
  send_buf[cnt++] = crc16 >> 8;
  send_buf[cnt++] = crc16 & EOF_1;
  send_buf[cnt++] = EOF_1;

  return send_func(send_buf, cnt);
}

/**
 * @brief 数据解码
 * @param cmd
 * @param data_ptr
 * @param length
 */
void analysisData(uint8_t cmd, const uint8_t *data_ptr, uint8_t length)
{
  if (cmd == 1) {
    // TODO: 使用单片机相关报错处理
    if ((uint8_t)sizeof(DownloadCMD_1) != length)
      return;

    AimAssist.miniPC_Online = 1;
    CDC_Receive_Stamp = INS_GetTimeline();
    static DownloadCMD_1 CDCReceiveF_1 = {0};
    memcpy(&CDCReceiveF_1, data_ptr, length);

    AimAssist.Target_state = CDCReceiveF_1.target_state;
    AimAssist.Target_label = CDCReceiveF_1.target_label;
    AimAssist.YawPosition = CDCReceiveF_1.yaw * 180 / PI;
    AimAssist.PitchPosition = CDCReceiveF_1.pitch * 180 / PI;
    AimAssist.autoaim_debug_show = CDCReceiveF_1.autoaim_debug_show;
    ShootEvaluation.Allow_shoot = CDCReceiveF_1.allow_shoot;
    ShootEvaluation.Shoot_Freq = CDCReceiveF_1.shoot_frequency;
  }
}

typedef enum
{
  RS_SOF_1,
  RS_SOF_2,
  RS_DATA_LENGTH,
  RS_CMD,
  RS_DATA,
  RS_HIGH_EIGHT_CRC16,
  RS_LOW_EIGHT_CRC16,
  RS_EOF_1
} ReceiveState;

/**
 * @brief 接收串行数据流
 * @param byte_data
 * @param analysisData
 * @return
 */
int8_t receiveData_CDC(uint8_t byte_data, void (*analysisData)(uint8_t cmd, const uint8_t *data_ptr, uint8_t length))
{
  static ReceiveState state = RS_SOF_1;
  static uint8_t receive_buf[CDC_RX_BUF_SIZE] = {0};
  static uint8_t cnt = 0;
  static uint8_t length = 0;
  static uint8_t cmd = 0;
  static uint8_t *data_ptr = NULL;
  static uint16_t crc16 = 0;
  // 数据解析-状态机
  switch (state) {
    case RS_SOF_1:
      if (SOF_1 == byte_data) {
        cnt = 0;
        receive_buf[cnt++] = byte_data;
        state = RS_SOF_2;
      }
      break;
    case RS_SOF_2:
      if (SOF_2 == byte_data) {
        receive_buf[cnt++] = byte_data;
        state = RS_DATA_LENGTH;
      } else if (SOF_1 == byte_data) {
        state = RS_SOF_2;
      } else {
        state = RS_SOF_1;
      }
      break;
    case RS_DATA_LENGTH:
      receive_buf[cnt++] = byte_data;
      length = byte_data;
      state = RS_CMD;
      break;
    case RS_CMD:
      receive_buf[cnt++] = byte_data;
      cmd = byte_data;
      data_ptr = &receive_buf[cnt]; // Data First Byte Pointer
      state = RS_DATA;

      if (0 == length)
        state = RS_HIGH_EIGHT_CRC16;
      break;
    case RS_DATA:
      receive_buf[cnt++] = byte_data;
      if (data_ptr + length == &receive_buf[cnt])
        state = RS_HIGH_EIGHT_CRC16;
      break;
    case RS_HIGH_EIGHT_CRC16:
      crc16 = byte_data;
      state = RS_LOW_EIGHT_CRC16;
      break;
    case RS_LOW_EIGHT_CRC16:
      crc16 <<= 8;
      crc16 += byte_data;
      if (crc16 == CRC16_Check(receive_buf, cnt)) {
        state = RS_EOF_1;
      } else if (SOF_1 == byte_data) {
        state = RS_SOF_2;
      } else {
        state = RS_SOF_1;
      }
      break;
    case RS_EOF_1:
      if (EOF_1 == byte_data) {
        analysisData(cmd, data_ptr, length);
        data_ptr = NULL;
        length = 0;
        state = RS_SOF_1;
        return USBD_OK;
      } else if (SOF_1 == byte_data) {
        state = RS_SOF_2;
      } else {
        state = RS_SOF_1;
      }
      break;
    default:
      state = RS_SOF_1;
      break; // Protection
  }
  return USBD_FAIL;
}

/**
 * @brief 向 minipc 发送数据
 * @param INSTimeCost
 * @param q
 * @param autoaim_mode
 * @param my_team
 * @return 是否成功
 *
 * 一个例子
 */
uint8_t CDC_Send2miniPC_Data(float INSTimeCost, const float q[], uint8_t autoaim_mode, uint8_t my_team)
{
  static uint8_t cdc_send_buf[CDC_TX_BUF_SIZE] = {0}; // CDC 单次发送缓冲区
  uint16_t offset = 0;

  static_assert(sizeof(UploadCMD_1) == Upload_CMD_1_SIZE, "UploadCMD_1 cannot be modified");
  static UploadCMD_1 CDCSendF_1 = {0};
  CDCSendF_1.INSTimeCost = INSTimeCost * 1000.0f; // Unit: milliseconds
  CDCSendF_1.q_w = q[0];
  CDCSendF_1.q_x = q[1];
  CDCSendF_1.q_y = q[2];
  CDCSendF_1.q_z = q[3];
  CDCSendF_1.autoaim_mode = autoaim_mode;

  addPacket2Buff(1, (uint8_t *)&CDCSendF_1, sizeof(CDCSendF_1), cdc_send_buf, &offset);

  static uint16_t send_cnt = 0;
  if (++send_cnt % 100 == 0) {
    static_assert(sizeof(UploadCMD_3) <= Upload_CMD_3_MAX_SIZE, "The data frame size must be smaller than 200 bytes.");
    static UploadCMD_3 CDCSendF_3 = {0};
    CDCSendF_3.my_team = my_team;

    addPacket2Buff(3, (uint8_t *)&CDCSendF_3, sizeof(CDCSendF_3), cdc_send_buf, &offset);
  }

  return CDC_Transmit_FS(cdc_send_buf, offset) == CDC_OK;
}
