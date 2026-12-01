#include "gamepad_frame.h"

static uint16_t crc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
    }
    return crc;
}

static void restart(gamepad_frame_parser_t *parser, uint8_t byte)
{
    parser->used = (byte == 0xa5) ? 1 : 0;
    parser->data[0] = byte;
}

static int8_t axis_value(uint8_t byte)
{
    return byte == 0x80 ? -127 : (int8_t)byte;
}

bool gamepad_frame_feed(gamepad_frame_parser_t *parser, uint8_t byte, hid_gamepad_report_t *report)
{
    uint8_t *frame = parser->data;
    if (parser->used < 2) {
        if (parser->used == 1 && byte == 0x5a) {
            frame[parser->used++] = byte;
        } else {
            restart(parser, byte);
        }
        return false;
    }

    frame[parser->used++] = byte;
    if (parser->used == 6 && (frame[2] != 0x01 || frame[3] != 0x31 || frame[5] != 12)) {
        restart(parser, byte);
        return false;
    }
    if (parser->used < sizeof(parser->data)) {
        return false;
    }

    uint16_t expected = frame[18] | ((uint16_t)frame[19] << 8);
    if (crc16(frame + 2, 16) != expected) {
        restart(parser, byte);
        return false;
    }
    parser->used = 0;

    *report = (hid_gamepad_report_t){0};
    uint8_t mask = frame[15];
    if (mask & 0x20) {
        if ((mask & 0xc0) == 0xc0) {
            report->x = axis_value(frame[12]);
            report->y = -axis_value(frame[13]);
        }
        // Report buttons in A, B, X, Y, START order.
        report->buttons = ((mask >> 2) & 0x01) | ((mask >> 3) & 0x02) |
                          ((mask >> 1) & 0x04) | ((mask << 2) & 0x08) |
                          ((mask << 4) & 0x10);
    }
    return true;
}
