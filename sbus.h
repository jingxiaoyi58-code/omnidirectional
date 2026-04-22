#ifndef SBUS_H__
#define SBUS_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_SBUS_CHANNEL 16
#define SBUS_FRAME_SIZE  25

typedef enum {
    SBUS_DECODE_STATE_DESYNC = 0xFFF,
    SBUS_DECODE_STATE_SBUS_START = 0x2FF,
    SBUS_DECODE_STATE_SBUS1_SYNC = 0x00,
    SBUS_DECODE_STATE_SBUS2_SYNC = 0x1FF,
    SBUS_DECODE_STATE_SBUS2_RX_VOLTAGE = 0x04,
    SBUS_DECODE_STATE_SBUS2_GPS = 0x14,
    SBUS_DECODE_STATE_SBUS2_DATA1 = 0x24,
    SBUS_DECODE_STATE_SBUS2_DATA2 = 0x34
} SBUS_DECODE_STATE;

typedef struct {
    uint16_t rc_count;
    uint16_t max_channels;
    bool sbus_failsafe;
    bool sbus_frame_drop;
    uint32_t sbus_frame_drops;
    uint32_t partial_frame_count;
    uint32_t last_rx_time;
    uint32_t last_frame_time;
    bool sbus_data_ready;
    uint8_t sbus_lock;
    SBUS_DECODE_STATE sbus_decode_state;
    
    void* sbus_rb; // ??,????
    
    uint8_t sbus_frame[SBUS_FRAME_SIZE + (SBUS_FRAME_SIZE / 2)];
    uint16_t sbus_val[MAX_SBUS_CHANNEL]; // ?????????? (1000~2000)
} sbus_decoder_t;

int sbus_decoder_init(sbus_decoder_t* decoder);
bool sbus_parse(sbus_decoder_t* decoder, uint8_t* frame, unsigned len);

#ifdef __cplusplus
}
#endif

#endif /* SBUS_H__ */