#include "sbus.h"
#include "stm32h7xx_hal.h" // ?? HAL ???????
#include <string.h>

#ifndef GET_SYSTEM_TICK_MS
#define GET_SYSTEM_TICK_MS()  HAL_GetTick()  
#endif

#define SBUS_START_SYMBOL 0x0f

#define SBUS_INPUT_CHANNELS 16
#define SBUS_FLAGS_BYTE     23
#define SBUS_FAILSAFE_BIT   3
#define SBUS_FRAMELOST_BIT  2

#define SBUS_RANGE_MIN 200.0f
#define SBUS_RANGE_MAX 1800.0f
#define SBUS_TARGET_MIN 1000.0f
#define SBUS_TARGET_MAX 2000.0f

#define SBUS_SCALE_FACTOR ((SBUS_TARGET_MAX - SBUS_TARGET_MIN) / (SBUS_RANGE_MAX - SBUS_RANGE_MIN))
#define SBUS_SCALE_OFFSET (int)(SBUS_TARGET_MIN - (SBUS_SCALE_FACTOR * SBUS_RANGE_MIN + 0.5f))

struct sbus_bit_pick {
    uint8_t byte;
    uint8_t rshift;
    uint8_t mask;
    uint8_t lshift;
};

static const struct sbus_bit_pick sbus_decoder[SBUS_INPUT_CHANNELS][3] = 
	{
    { { 0, 0, 0xff, 0 }, { 1, 0, 0x07, 8 }, { 0, 0, 0x00, 0 } },
    { { 1, 3, 0x1f, 0 }, { 2, 0, 0x3f, 5 }, { 0, 0, 0x00, 0 } },
    { { 2, 6, 0x03, 0 }, { 3, 0, 0xff, 2 }, { 4, 0, 0x01, 10 } },
    { { 4, 1, 0x7f, 0 }, { 5, 0, 0x0f, 7 }, { 0, 0, 0x00, 0 } },
    { { 5, 4, 0x0f, 0 }, { 6, 0, 0x7f, 4 }, { 0, 0, 0x00, 0 } },
    { { 6, 7, 0x01, 0 }, { 7, 0, 0xff, 1 }, { 8, 0, 0x03, 9 } },
    { { 8, 2, 0x3f, 0 }, { 9, 0, 0x1f, 6 }, { 0, 0, 0x00, 0 } },
    { { 9, 5, 0x07, 0 }, { 10, 0, 0xff, 3 }, { 0, 0, 0x00, 0 } },
    { { 11, 0, 0xff, 0 }, { 12, 0, 0x07, 8 }, { 0, 0, 0x00, 0 } },
    { { 12, 3, 0x1f, 0 }, { 13, 0, 0x3f, 5 }, { 0, 0, 0x00, 0 } },
    { { 13, 6, 0x03, 0 }, { 14, 0, 0xff, 2 }, { 15, 0, 0x01, 10 } },
    { { 15, 1, 0x7f, 0 }, { 16, 0, 0x0f, 7 }, { 0, 0, 0x00, 0 } },
    { { 16, 4, 0x0f, 0 }, { 17, 0, 0x7f, 4 }, { 0, 0, 0x00, 0 } },
    { { 17, 7, 0x01, 0 }, { 18, 0, 0xff, 1 }, { 19, 0, 0x03, 9 } },
    { { 19, 2, 0x3f, 0 }, { 20, 0, 0x1f, 6 }, { 0, 0, 0x00, 0 } },
    { { 20, 5, 0x07, 0 }, { 21, 0, 0xff, 3 }, { 0, 0, 0x00, 0 } }
};

static bool sbus_decode(sbus_decoder_t* decoder, uint32_t frame_time)
{
    if ((decoder->sbus_frame[0] != SBUS_START_SYMBOL)) {
        decoder->sbus_frame_drops++;
        decoder->sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
        return false;
    }

    switch (decoder->sbus_frame[24]) {
    case 0x00:
        decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS1_SYNC;
        break;
    case 0x04:
        decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS2_RX_VOLTAGE;
        break;
    case 0x14:
        decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS2_GPS;
        break;
    case 0x24:
    case 0x34:
        decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS2_SYNC;
        break;
    default:
        decoder->sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
        return false;
    }

    decoder->last_frame_time = frame_time;
    unsigned chancount = (decoder->max_channels > SBUS_INPUT_CHANNELS) ? SBUS_INPUT_CHANNELS : decoder->max_channels;

    for (unsigned channel = 0; channel < chancount; channel++) {
        unsigned value = 0;
        for (unsigned pick = 0; pick < 3; pick++) {
            const struct sbus_bit_pick* decode = &sbus_decoder[channel][pick];
            if (decode->mask != 0) {
                unsigned piece = decoder->sbus_frame[1 + decode->byte];
                piece >>= decode->rshift;
                piece &= decode->mask;
                piece <<= decode->lshift;
                value |= piece;
            }
        }
        decoder->sbus_val[channel] = (uint16_t)(value * SBUS_SCALE_FACTOR + .5f) + SBUS_SCALE_OFFSET;
    }

    decoder->rc_count = chancount;

    if (decoder->sbus_frame[SBUS_FLAGS_BYTE] & (1 << SBUS_FAILSAFE_BIT)) {
        decoder->sbus_failsafe = true;
        decoder->sbus_frame_drop = true;
    } else if (decoder->sbus_frame[SBUS_FLAGS_BYTE] & (1 << SBUS_FRAMELOST_BIT)) {
        decoder->sbus_failsafe = false;
        decoder->sbus_frame_drop = true;
    } else {
        decoder->sbus_failsafe = false;
        decoder->sbus_frame_drop = false;
    }

    return true;
}

bool sbus_parse(sbus_decoder_t* decoder, uint8_t* frame, unsigned len)
{
    unsigned i;
    decoder->last_rx_time = GET_SYSTEM_TICK_MS();
    bool decode_ret = false;

    for (i = 0; i < len; i++) {
        if (decoder->partial_frame_count == sizeof(decoder->sbus_frame) / sizeof(decoder->sbus_frame[0])) {
            decoder->partial_frame_count = 0;
            decoder->sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
        }

        if (decoder->partial_frame_count == SBUS_FRAME_SIZE) {
            decoder->partial_frame_count = 0;
            decoder->sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
        }

        switch (decoder->sbus_decode_state) {
        case SBUS_DECODE_STATE_DESYNC:
            if (frame[i] == SBUS_START_SYMBOL) {
                decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS_START;
                decoder->partial_frame_count = 0;
                decoder->sbus_frame[decoder->partial_frame_count++] = frame[i];
            }
            break;

        case SBUS_DECODE_STATE_SBUS_START:
        case SBUS_DECODE_STATE_SBUS1_SYNC:
        case SBUS_DECODE_STATE_SBUS2_SYNC: {
            decoder->sbus_frame[decoder->partial_frame_count++] = frame[i];
            if (decoder->partial_frame_count < SBUS_FRAME_SIZE) {
                break;
            }

            decode_ret = sbus_decode(decoder, decoder->last_rx_time);
            unsigned start_index = 0;

            if (!decode_ret && decoder->sbus_decode_state == SBUS_DECODE_STATE_DESYNC) {
                for (unsigned j = 1; j < decoder->partial_frame_count; j++) {
                    if (decoder->sbus_frame[j] == SBUS_START_SYMBOL) {
                        start_index = j;
                        break;
                    }
                }
                if (start_index != 0) {
                    for (unsigned j = 0; j < decoder->partial_frame_count - start_index; j++) {
                        decoder->sbus_frame[j] = decoder->sbus_frame[j + start_index];
                    }
                    decoder->partial_frame_count -= start_index;
                    decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS_START;
                }
            }
            if (start_index == 0) {
                decoder->partial_frame_count = 0;
            }
        } break;

        case SBUS_DECODE_STATE_SBUS2_RX_VOLTAGE:
        case SBUS_DECODE_STATE_SBUS2_GPS:
            decoder->sbus_frame[decoder->partial_frame_count++] = frame[i];
            if (decoder->partial_frame_count == 1 && decoder->sbus_frame[0] == SBUS_START_SYMBOL) {
                decoder->sbus_decode_state = SBUS_DECODE_STATE_SBUS2_SYNC;
            }
            break;
            
        default:
            decode_ret = false;
        }
    }

    decoder->sbus_data_ready = decode_ret && !decoder->sbus_failsafe && !decoder->sbus_frame_drop;
    return decode_ret;
}

int sbus_decoder_init(sbus_decoder_t* decoder)
{
    if (decoder == NULL) {
        return -1;
    }
    memset(decoder, 0, sizeof(sbus_decoder_t));
    decoder->sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
    decoder->max_channels = MAX_SBUS_CHANNEL;
    return 0;
}
