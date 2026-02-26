/*
 * rs485.c
 *
 *  Created on: Feb 10, 2026
 *      Author: Agent
 */

#include "usbd_cdc_if.h"
#include <input.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern char msg_buf[256];

// Global variables definitions
S_SMS_DATA_FRAME_T s_dataFrame;
S_SENSOR_CONTROL_T s_sensorControl;
S_OBJECT_CONTROL_T s_objectControl;
S_OBJECTS_T as_objects[NOF_OBJECTS];
S_PVR_T s_pvr;
U_TRIGGERS_T u_triggers;

static bool crc_tabccitt_init = false;
static uint16_t crc_tabccitt[256];

static void init_crcccitt_tab(void);

/** init the buffer and structures
 */
void init_rs485_decoding(void) {
  memset(&s_dataFrame, 0, sizeof(s_dataFrame));
  memset(&s_sensorControl, 0, sizeof(s_sensorControl));
  memset(&s_objectControl, 0, sizeof(s_objectControl));
  memset(&as_objects, 0, sizeof(as_objects));
  memset(&s_pvr, 0, sizeof(s_pvr));
  memset(&u_triggers, 0, sizeof(u_triggers));
}

/** Parse the Serial stream for the Startpattern and store the complete Frame in
 s_dataFrame

 Checked the CRC16 Header and CRC16 Payload if it correct

 param[in]*pu8_input_buffer: pointer to the read buffer
 param[in]u32_len: length of the data
 */
void parse_inputSMSProtocol(uint8_t *pu8_input_buffer, uint32_t u32_len) {
  uint16_t u16_i;
  uint16_t u16_crc16 = 0;

  static enum state_t s_state_Header = START_PATTERN;
  uint8_t u8_input = 0;

  for (u16_i = 0; u16_i < u32_len; u16_i++) {
    u8_input = pu8_input_buffer[u16_i];

    switch (s_state_Header) {
    case START_PATTERN:
      // Looking for the Startpattern
      if (u8_input == 0x7E) {
        memset(&s_dataFrame, 0,
               sizeof(s_dataFrame)); // reset the Structure at the beginning

        s_dataFrame.u16_startPattern = u8_input;
        s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;

        s_state_Header = PROTOCOLVERSION;
      }
      break;
    case PROTOCOLVERSION:
      // Protocol Version for Full Duplex is one
      if (u8_input == 0x1) {
        s_dataFrame.u8_protocolVersion = u8_input;
        s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
        s_state_Header = HEADERLENGTH;
      } else {
        s_state_Header = START_PATTERN;
      }
      break;
    case HEADERLENGTH:
      // store the Headerlength
      s_dataFrame.u8_headerLength = u8_input;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = PAYLOADLENGTH_H;
      break;
    case PAYLOADLENGTH_H:
      // store payload length high byte
      s_dataFrame.u16_payloadLength |= u8_input << 8;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = PAYLOADLENGTH_L;
      break;
    case PAYLOADLENGTH_L:
      // store payload length low byte
      s_dataFrame.u16_payloadLength |= u8_input;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = APPPROTOCOLTYPE;
      break;
    case APPPROTOCOLTYPE:
      // Application protocol type one = SMS CAN based data v1 (with byte
      // stuffing) Application protocol type four = SMS CAN based data v2
      // (without byte stuffing) App Protocol type 6 = Fault reports printf("App
      // Protocol ver=%d\n", u8_input);
      if ((u8_input == 0x1) || (u8_input == 0x4) || (u8_input == 6)) {
        s_dataFrame.u8_AppProtocolType = u8_input;
        s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
        s_state_Header = FLAG_1_H;
      } else {

        s_state_Header = START_PATTERN;
      }
      break;
    case FLAG_1_H:
      // store Flag
      s_dataFrame.u32_flags |= u8_input << 24;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = FLAG_1_L;
      break;
    case FLAG_1_L:
      // store Flag
      s_dataFrame.u32_flags |= u8_input << 16;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = FLAG_2_H;
      break;
    case FLAG_2_H:
      // store Flag
      s_dataFrame.u32_flags |= u8_input << 8;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = FLAG_2_L;
      break;
    case FLAG_2_L:
      // store Flag
      s_dataFrame.u32_flags |= u8_input;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      if (s_dataFrame.u8_headerLength > 12) {
        s_state_Header = MSG_COUNTER_1;
      } else {
        s_state_Header = CRC16HEADER_H;
      }
      break;
    case MSG_COUNTER_1:
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = MSG_COUNTER_2;
      break;
    case MSG_COUNTER_2:
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      if (s_dataFrame.u8_headerLength > 14) {
        s_state_Header = ADD_1;
      } else {
        s_state_Header = CRC16HEADER_H;
      }
      break;
    case ADD_1:
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = ADD_2;
      break;
    case ADD_2:
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      if (s_dataFrame.u8_headerLength > 16) {
        s_state_Header = ADD_3;
      } else {
        s_state_Header = CRC16HEADER_H;
      }
      break;
    case ADD_3:
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = ADD_4;
      break;
    case ADD_4:
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = CRC16HEADER_H;
      break;
    case CRC16HEADER_H:
      // store Header CRC16 High Byte
      s_dataFrame.u16_headerCRC16 |= u8_input << 8;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      s_state_Header = CRC16HEADER_L;
      break;
    case CRC16HEADER_L:
      // store Header CRC16 Low Byte
      s_dataFrame.u16_headerCRC16 |= u8_input;
      s_dataFrame.au8_Header[s_dataFrame.u16_indexHeader] = u8_input;
      // verify the Header
      u16_crc16 = crc_ccitt_generic(&s_dataFrame.au8_Header[0],
                                    s_dataFrame.u8_headerLength - CRC16_LENGTH,
                                    CRC_START_CCITT_FFFF);

      if (u16_crc16 == s_dataFrame.u16_headerCRC16) {
        s_state_Header = PAYLOAD_DATA;
      } else {
        // CRC16 Error Header
        s_state_Header = START_PATTERN;
      }
      break;
    case PAYLOAD_DATA:
      // store Payload
      if (s_dataFrame.u16_indexPayload <
          s_dataFrame.u16_payloadLength) // read all data into the
                                         // s_dataFrame.au8_Payload Buffer
      {
        s_dataFrame.au8_Payload[s_dataFrame.u16_indexPayload] = u8_input;
        s_dataFrame.u16_indexPayload++;
        if (s_dataFrame.u16_indexPayload >= s_dataFrame.u16_payloadLength) {
          if (s_dataFrame.u8_AppProtocolType != 6) {
            s_state_Header = PAYLOAD_CRC16_H;
          } else {
            // Fault report, skip
            s_state_Header = START_PATTERN;
          }
        }
      }
      break;
    case PAYLOAD_CRC16_H:
      s_dataFrame.u16_PayloadCRC16 |= u8_input << 8;
      s_dataFrame.au8_Payload[s_dataFrame.u16_indexPayload] = u8_input;

      s_dataFrame.u16_indexPayload++;
      s_state_Header = PAYLOAD_CRC16_L;
      break;
    case PAYLOAD_CRC16_L:
      s_dataFrame.u16_PayloadCRC16 |= u8_input;
      s_dataFrame.au8_Payload[s_dataFrame.u16_indexPayload] = u8_input;

      u16_crc16 = 0;
      u16_crc16 = crc_ccitt_generic(&s_dataFrame.au8_Payload[0],
                                    s_dataFrame.u16_payloadLength,
                                    CRC_START_CCITT_FFFF);

      if (u16_crc16 == s_dataFrame.u16_PayloadCRC16) {
        // Interpret Data
        parse_inputSMSPayload(/*&*/ s_dataFrame.au8_Payload,
                              s_dataFrame.u16_payloadLength);
      } else {
        // CRC16 Error Payload
      }
      s_dataFrame.u16_indexPayload++;
      s_state_Header = START_PATTERN;
      break;
    default:; // do nothing
      break;
    } // switch(s_state_Header)
    s_dataFrame.u16_indexHeader++;
  } // for
}

/** Parse the CAN Payload from the Serial Interface

 param[in]*pu8_input_buffer: pointer to the CAN Payload buffer
 param[in]u32_len: length of the CAN data
 */
void parse_inputSMSPayload(uint8_t *u8_input_buffer, int i32_len) {
  enum state_t s_state = IDLE;
  uint8_t u8_input = 0;
  int i32_i;

  // can-Data
  static int i32_can_len_counter = 0, i32_can_len = 0, i32_can_id = 0;
  static unsigned char au8_can_data[16] = {0, 0, 0, 0, 0, 0, 0, 0,
                                           0, 0, 0, 0, 0, 0, 0, 0};

  for (i32_i = 0; i32_i < i32_len; i32_i++) {
    u8_input = u8_input_buffer[i32_i];

    // State changes of the parsing state machine
    switch (s_state) {
    case IDLE:
      s_state = CAN_ID_H;
      break;
    case CAN_ID_H:
      s_state = CAN_ID_L;
      break;
    case CAN_ID_L:
      s_state = CAN_LEN;
      break;
    case CAN_LEN:
      s_state = CAN_PAYLOAD;
      break;
    case CAN_PAYLOAD:
      if (i32_can_len_counter >= i32_can_len) {
        s_state = CAN_ID_H;
      }
      break;
    default:
      break;
    } // switch

    // state dependant actions of the parsing state machine
    switch (s_state) {
    case CAN_ID_H:
      i32_can_id = 0;
      i32_can_id |= u8_input << 8;
      break;
    case CAN_ID_L:
      i32_can_id |= u8_input;
      break;
    case CAN_LEN:
      i32_can_len = u8_input;
      i32_can_len_counter = 0;
      break;
    case CAN_PAYLOAD:
      if ((i32_can_len_counter < 16) && (i32_can_len_counter <= i32_can_len)) {
        // the Byte order on the RS485 bus is reversed, hence the data is stored
        // reversed in au8_can_data[] to get the correct order
        au8_can_data[i32_can_len_counter] = u8_input;
      }
      i32_can_len_counter++;
      if (i32_can_len_counter >=
          i32_can_len) // Once the CAN packet is complete, parse it
      {
        parse_can_data_tm(i32_can_id, i32_can_len, au8_can_data);
      }
      break;
    default:; // don't do anything in states IDLE and Start_N
    } // switch
  } // for
}

/** Decode the CAN Payload

 param[in] u32_can_id: CAN Identifier
 param[in] i32_can_len: Payload length of the CAN Msg
 param[in] *au8_can_data: pointer to the CAN Payload
 */
void parse_can_data_tm(uint32_t u32_can_id, int i32_can_len,
                       uint8_t *au8_can_data) {
  uint8_t u8_pvrMessagePart = 0;
  // uint8_t tmp = 0; // Unused in original code

  switch (u32_can_id) // Interpret the different types of CAN messages
  {
  case 0x785:
    s_pvr.u8_numberOfCountedObjects = 0;
    s_pvr.u32_UnixTime = 0;
    s_pvr.u16_Milliseconds = 0;
    s_pvr.u8_SensorNetworkID = 0;

    u8_pvrMessagePart = (au8_can_data[0] & 0x1);
    if (u8_pvrMessagePart == 0) { // Part 1
      s_pvr.u8_numberOfCountedObjects = (au8_can_data[0] & 0xFE) >> 1;

      s_pvr.u32_UnixTime |= au8_can_data[4] << 24;
      s_pvr.u32_UnixTime |= au8_can_data[3] << 16;
      s_pvr.u32_UnixTime |= au8_can_data[2] << 8;
      s_pvr.u32_UnixTime |= au8_can_data[1];

      s_pvr.u16_Milliseconds |= (au8_can_data[6] & 0x3) << 8;
      s_pvr.u16_Milliseconds |= au8_can_data[5];

      s_pvr.u8_SensorNetworkID = (au8_can_data[6] & 0xC) >> 2;

    } else if (u8_pvrMessagePart == 1) { // Part 2
      s_pvr.u8_ObjectNumber = 0;
      s_pvr.u8_ObjectID = 0;
      s_pvr.i16_speed = 0;
      s_pvr.u8_class = 0;
      s_pvr.u8_mLineNumber = 0;
      s_pvr.u8_laneNumber = 0;

      s_pvr.u8_ObjectNumber = (au8_can_data[0] & 0xFE) >> 1;

      s_pvr.u8_ObjectID = au8_can_data[1];

      s_pvr.i16_speed |= (au8_can_data[3] & 0x7) << 8;
      s_pvr.i16_speed |= au8_can_data[2];
      s_pvr.i16_speed -= 1024; // Speed Offset

      s_pvr.u8_class = (au8_can_data[3] & 0x38) >> 3;

      s_pvr.u8_mLineNumber = (au8_can_data[3] & 0xC0) >> 6;

      s_pvr.u8_laneNumber = (au8_can_data[4] & 0x7) >> 3;
    }
    break;
  case 0x500:
    memset(&s_sensorControl, 0, sizeof(s_sensorControl));
    // printf("0x500 recv\n");
    s_sensorControl.u8_sensorStatus = au8_can_data[0];

    s_sensorControl.u8_InterfaceMode = (au8_can_data[1] & 0xF);

    s_sensorControl.u8_networkID = (au8_can_data[1] & 0xF0) >> 4;

    s_sensorControl.u8_diagnose = au8_can_data[2];

    s_sensorControl.u32_time |= au8_can_data[7] << 24;
    s_sensorControl.u32_time |= au8_can_data[6] << 16;
    s_sensorControl.u32_time |= au8_can_data[5] << 8;
    s_sensorControl.u32_time |= au8_can_data[4];
    break;
  case 0x501:
    memset(&s_objectControl, 0, sizeof(s_objectControl));
    s_objectControl.u8_numberOfObjects = au8_can_data[0];

    s_objectControl.u8_numberOfMessages = au8_can_data[1];

    s_objectControl.u8_cycleDuration = au8_can_data[2];

    s_objectControl.u8_objectData0Format = au8_can_data[3] & 0xF;

    s_objectControl.u8_objectData1Format = (au8_can_data[3] & 0xF0) >> 4;

    s_objectControl.u32_cycleCount |= au8_can_data[7] << 24;
    s_objectControl.u32_cycleCount |= au8_can_data[6] << 16;
    s_objectControl.u32_cycleCount |= au8_can_data[5] << 8;
    s_objectControl.u32_cycleCount |= au8_can_data[4];
    // printf("object control nof objects=%d\n",
    // s_objectControl.u8_numberOfObjects);
    break;
  case 0x783: // Trigger Zone Status Message
    u_triggers.bytes[0] = au8_can_data[0];
    u_triggers.bytes[1] = au8_can_data[1];
    u_triggers.bytes[2] = au8_can_data[2];
    u_triggers.bytes[3] = au8_can_data[3];
    u_triggers.bytes[4] = au8_can_data[4];
    u_triggers.bytes[5] = au8_can_data[5];
    u_triggers.bytes[6] = au8_can_data[6];
    u_triggers.bytes[7] = au8_can_data[7];
    break;
  } // switch

  if ((u32_can_id >= 0x502) && (u32_can_id <= 0x57F)) {
    uint16_t u16_objectIndex = (uint16_t)u32_can_id - 0x502;
    uint8_t u8_newObjectID =
        au8_can_data[7] &
        ((s_objectControl.u8_objectData0Format == 4) ? 0x7F : 0xFF);

    // Temporary variables to hold parsed data
    float temp_xPoint = 0, temp_SpeedAbs = 0;

    // Parse data based on format into temp variables
    if ((s_objectControl.u8_objectData0Format == 5) ||
        (s_objectControl.u8_objectData0Format == 7)) // x,y,heading
    {
      temp_xPoint = (float)((au8_can_data[1] & 0x3F) << 7);
      temp_xPoint += (float)(au8_can_data[0] >> 1);
      temp_xPoint -= 4096.0f;
      temp_xPoint *= 0.128f;

      temp_SpeedAbs = (float)(((au8_can_data[4] & 0x3F) << 5));
      temp_SpeedAbs += (float)(au8_can_data[3] >> 3);
      temp_SpeedAbs -= 1024.0f;
      temp_SpeedAbs *= 0.1f;

    } else if (s_objectControl.u8_objectData0Format == 4) { // with Update Flag
      temp_xPoint = (float)((au8_can_data[1] & 0x3F) << 7);
      temp_xPoint += (float)(au8_can_data[0] >> 1);
      temp_xPoint -= 4096.0f;
      temp_xPoint *= 0.128f;

      temp_SpeedAbs = (float)(au8_can_data[4] << 5);
      temp_SpeedAbs += (float)(au8_can_data[3] >> 3);
      temp_SpeedAbs -= 1024.0f;
      temp_SpeedAbs *= 0.1f;
    }

    // Distance Calculation & Checking Logic
    float distance = (temp_xPoint < 0) ? -temp_xPoint : temp_xPoint;
    float cycle_time = s_objectControl.u8_cycleDuration * 0.001f;

    // 1. Check if the object is within the defined target range
    if (distance <=
        (PHOTO_POINT_DISTANCE + (temp_SpeedAbs * (cycle_time * 1.5f)))) {

      // 2. Check if this is the FIRST time we see this object in range
      if (as_objects[u16_objectIndex].u8_objectID != u8_newObjectID ||
          (s_objectControl.u32_cycleCount >=
           as_objects[u16_objectIndex].u32_lastScanCycle + 5)) {

        // This is a NEW, valid detection. Save data to memory.
        as_objects[u16_objectIndex].e_status = OBJ_NEW;
        as_objects[u16_objectIndex].u8_objectID = u8_newObjectID;
        as_objects[u16_objectIndex].f_SpeedAbs = temp_SpeedAbs;

      } else {
        // Subsequent messages: Do NOT overwrite. Just mark as OLD.
        as_objects[u16_objectIndex].e_status = OBJ_OLD;
      }

      // Always update the heartbeat
      as_objects[u16_objectIndex].u32_lastScanCycle =
          s_objectControl.u32_cycleCount;

    } else {
      // Out of range: Skip saving.
      // You can optionally reset the ID or just ignore.
      // For now, we'll just ensure its status is not NEW if it was previously.
      // If it was previously NEW and now out of range, it should be considered
      // OLD or INACTIVE. The current logic implies that if it's out of range,
      // we don't update its data, so its status might remain whatever it was.
      // To explicitly mark it as OLD if it goes out of range:
      if (as_objects[u16_objectIndex].e_status == OBJ_NEW) {
        as_objects[u16_objectIndex].e_status = OBJ_OLD;
      }
    }
  }
  /**
  // DUY
  if ((u32_can_id >= 0x502) && (u32_can_id <= 0x57F)) {
    uint16_t idx = (uint16_t)u32_can_id - 0x502;

    // Format chuỗi hiển thị
    // [ID] | V: [Vận tốc]
    int len =
        sprintf(msg_buf, "ID:%03d | V:%d\r\n",
                as_objects[idx].u8_objectID, (int)as_objects[idx].f_SpeedAbs);

    // Gửi lên Virtual COM Port
    CDC_Transmit_FS((uint8_t *)msg_buf, len);
  }
  **/
}

/** CRC CCITT Generic Implementation **/

uint16_t crc_ccitt_generic(const unsigned char *input_str, size_t num_bytes,
                           uint16_t start_value) {

  uint16_t crc;
  uint16_t tmp;
  uint16_t short_c;
  const unsigned char *ptr;
  size_t a;

  if (!crc_tabccitt_init)
    init_crcccitt_tab();

  crc = start_value;
  ptr = input_str;

  if (ptr != NULL)
    for (a = 0; a < num_bytes; a++) {

      short_c = 0x00ff & (unsigned short)*ptr;
      tmp = (crc >> 8) ^ short_c;
      crc = (crc << 8) ^ crc_tabccitt[tmp];

      ptr++;
    }

  return crc;
}

static void init_crcccitt_tab(void) {

  uint16_t i;
  uint16_t j;
  uint16_t crc;
  uint16_t c;

  for (i = 0; i < 256; i++) {

    crc = 0;
    c = i << 8;

    for (j = 0; j < 8; j++) {

      if ((crc ^ c) & 0x8000)
        crc = (crc << 1) ^ CRC_POLY_CCITT;
      else
        crc = crc << 1;

      c = c << 1;
    }

    crc_tabccitt[i] = crc;
  }

  crc_tabccitt_init = true;
}
