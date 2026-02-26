/*
 * rs485.h
 *
 *  Created on: Feb 10, 2026
 *      Author: Agent
 */

#ifndef INPUT_H
#define INPUT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Buffer sizes
#define READ_BUFFER_SIZE 1024  // Buffer for Serial and Ethernet read function
#define CAN_BUFFER_SIZE 24     // send cmd Buffer
#define CAN_SMS_BUFFER_SIZE 25 // send cmd Buffer for sms transport protocol
#define NOF_OBJECTS 127        // Number of Objects for UMRR-0C

// CRC constants
#define CRC16_LENGTH 2
#define CRC16_START_VALUE 0xFFFF // Start value CRC16 CCITT
#define CRC_POLY_CCITT 0x1021
#define CRC_START_CCITT_FFFF 0xFFFF

typedef enum {
  OBJ_OLD = 0, // Đối tượng đã được xử lý hoặc mặc định
  OBJ_NEW      // Đối tượng mới xuất hiện hoặc ID bị tái sử dụng
} E_OBJECT_STATUS_T;
// Enums
enum state_t {
  IDLE,
  START_1,
  START_2,
  START_3,
  START_4,
  START_PATTERN,
  PROTOCOLVERSION,
  HEADERLENGTH,
  PAYLOADLENGTH_H,
  PAYLOADLENGTH_L,
  APPPROTOCOLTYPE,
  FLAG_1_H,
  FLAG_1_L,
  FLAG_2_H,
  FLAG_2_L,
  MSG_COUNTER_1,
  MSG_COUNTER_2,
  ADD_1,
  ADD_2,
  ADD_3,
  ADD_4,
  CRC16HEADER_H,
  CRC16HEADER_L,
  PAYLOAD_DATA,
  CAN_ID_H,
  CAN_ID_L,
  CAN_LEN,
  CAN_PAYLOAD,
  PAYLOAD_CRC16_H,
  PAYLOAD_CRC16_L
};

// Structs
typedef struct {
  uint8_t u8_numberOfCountedObjects;
  uint32_t u32_UnixTime;
  uint16_t u16_Milliseconds;
  uint8_t u8_SensorNetworkID;
  uint8_t u8_ObjectNumber;
  uint8_t u8_ObjectID;
  int16_t i16_speed;
  uint8_t u8_class;
  uint8_t u8_mLineNumber;
  uint16_t u8_laneNumber;
} S_PVR_T;

typedef struct {
  uint16_t u16_startPattern;
  uint8_t u8_protocolVersion;
  uint8_t u8_headerLength;
  uint16_t u16_payloadLength;
  uint8_t u8_AppProtocolType;
  uint32_t u32_flags;
  uint16_t u16_headerCRC16;
  uint8_t au8_Payload[1024];
  uint8_t au8_Header[1024];
  uint16_t u16_PayloadCRC16;
  uint16_t u16_indexHeader;
  uint16_t u16_indexPayload;
} S_SMS_DATA_FRAME_T;

typedef struct {
  uint8_t u8_sensorStatus;
  uint8_t u8_InterfaceMode;
  uint8_t u8_networkID;
  uint8_t u8_diagnose;
  uint32_t u32_time;
} S_SENSOR_CONTROL_T;

typedef struct {
  uint8_t u8_numberOfObjects;
  uint8_t u8_numberOfMessages;
  uint8_t u8_cycleDuration;
  uint8_t u8_objectData0Format;
  uint8_t u8_objectData1Format;
  uint32_t u32_cycleCount;
} S_OBJECT_CONTROL_T;

typedef struct {
  float f_SpeedAbs;
  uint8_t u8_objectID;
  E_OBJECT_STATUS_T e_status;
  uint32_t u32_lastScanCycle;
} S_OBJECTS_T;

typedef union {
  struct {
    unsigned int bit00 : 1;
    unsigned int bit01 : 1;
    unsigned int bit02 : 1;
    unsigned int bit03 : 1;
    unsigned int bit04 : 1;
    unsigned int bit05 : 1;
    unsigned int bit06 : 1;
    unsigned int bit07 : 1;
    unsigned int bit08 : 1;
    unsigned int bit09 : 1;
    unsigned int bit10 : 1;
    unsigned int bit11 : 1;
    unsigned int bit12 : 1;
    unsigned int bit13 : 1;
    unsigned int bit14 : 1;
    unsigned int bit15 : 1;
    unsigned int bit16 : 1;
    unsigned int bit17 : 1;
    unsigned int bit18 : 1;
    unsigned int bit19 : 1;
    unsigned int bit20 : 1;
    unsigned int bit21 : 1;
    unsigned int bit22 : 1;
    unsigned int bit23 : 1;
    unsigned int bit24 : 1;
    unsigned int bit25 : 1;
    unsigned int bit26 : 1;
    unsigned int bit27 : 1;
    unsigned int bit28 : 1;
    unsigned int bit29 : 1;
    unsigned int bit30 : 1;
    unsigned int bit31 : 1;
    unsigned int bit32 : 1;
    unsigned int bit33 : 1;
    unsigned int bit34 : 1;
    unsigned int bit35 : 1;
    unsigned int bit36 : 1;
    unsigned int bit37 : 1;
    unsigned int bit38 : 1;
    unsigned int bit39 : 1;
    unsigned int bit40 : 1;
    unsigned int bit41 : 1;
    unsigned int bit42 : 1;
    unsigned int bit43 : 1;
    unsigned int bit44 : 1;
    unsigned int bit45 : 1;
    unsigned int bit46 : 1;
    unsigned int bit47 : 1;
    unsigned int bit48 : 1;
    unsigned int bit49 : 1;
    unsigned int bit50 : 1;
    unsigned int bit51 : 1;
    unsigned int bit52 : 1;
    unsigned int bit53 : 1;
    unsigned int bit54 : 1;
    unsigned int bit55 : 1;
    unsigned int bit56 : 1;
    unsigned int bit57 : 1;
    unsigned int bit58 : 1;
    unsigned int bit59 : 1;
    unsigned int bit60 : 1;
    unsigned int bit61 : 1;
    unsigned int bit62 : 1;
    unsigned int bit63 : 1;
  } bits;
  unsigned char bytes[8];
} U_TRIGGERS_T;

// Global variables externs
extern S_SMS_DATA_FRAME_T s_dataFrame;
extern S_SENSOR_CONTROL_T s_sensorControl;
extern S_OBJECT_CONTROL_T s_objectControl;
extern S_OBJECTS_T as_objects[NOF_OBJECTS];
extern S_PVR_T s_pvr;
extern U_TRIGGERS_T u_triggers;

// Functions
void init_rs485_decoding(void);
void parse_inputSMSProtocol(uint8_t *pu8_input_buffer, uint32_t u32_len);
void parse_inputSMSPayload(uint8_t *u8_input_buffer, int i32_len);
void parse_can_data_tm(uint32_t u32_can_id, int i32_can_len,
                       uint8_t *au8_can_data);
uint16_t crc_ccitt_generic(const unsigned char *input_str, size_t num_bytes,
                           uint16_t start_value);

#endif /* INPUT_H */
