#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int8_t x;
    int8_t y;
    uint8_t buttons;
} hid_gamepad_report_t;

typedef struct {
    uint8_t data[20];
    size_t used;
} gamepad_frame_parser_t;

bool gamepad_frame_feed(gamepad_frame_parser_t *parser, uint8_t byte, hid_gamepad_report_t *report);
