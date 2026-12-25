// Checks the CRSF decoder and every rule about who controls the glider.
#include "supervisor/supervisor.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;

#define CHECK(condition) check((condition), #condition, __LINE__)
static void check(bool ok, const char *what, int line) {
    if (ok) return;
    ++failures;
    printf("  FAIL line %d: %s\n", line, what);
}

enum { STEP_MS = 5, RADIO_PERIOD_MS = 20, AUTOPILOT_PERIOD_MS = 20 };
enum { LOW = 988, MID = 1500, HIGH = 2012 };

// A bench with a transmitter, a flight computer and a supervisor.
typedef struct {
    Supervisor s;
    SupervisorOutput out;
    uint32_t now;
    bool radio_on, autopilot_on, autopilot_frozen, autopilot_ready;
    uint16_t stick_us[CRSF_CHANNELS];
    uint16_t autopilot_us[6];
    uint16_t counter;
    uint16_t supply_mv;
} Bench;

static CrsfFrame channels_frame(const uint16_t raw[CRSF_CHANNELS]) {
    uint8_t wire[CRSF_CHANNELS_FRAME];
    crsf_encode_channels(raw, wire);
    CrsfParser parser;
    crsf_parser_init(&parser);
    CrsfFrame frame = {0};
    bool complete = false;
    for (int i = 0; i < CRSF_CHANNELS_FRAME; ++i) complete = crsf_parser_feed(&parser, wire[i], &frame);
    CHECK(complete);
    return frame;
}

static CrsfFrame quality_frame(uint8_t percent) {
    CrsfFrame frame = {.type = CRSF_TYPE_LINK_STATISTICS, .size = 10};
    frame.payload[2] = percent;
    return frame;
}

static Bench bench_at(bool autopilot_allowed, uint32_t start_ms) {
    SupervisorConfig config = supervisor_default_config();
    config.autopilot_allowed = autopilot_allowed;
    Bench b = {.now = start_ms, .supply_mv = 5000, .autopilot_ready = true};
    supervisor_init(&b.s, &config, b.now);
    for (int i = 0; i < CRSF_CHANNELS; ++i) b.stick_us[i] = MID;
    b.stick_us[2] = b.stick_us[4] = b.stick_us[5] = LOW;
    for (int i = 0; i < 6; ++i) b.autopilot_us[i] = 1600;
    return b;
}

static Bench bench(bool autopilot_allowed) { return bench_at(autopilot_allowed, 1000); }

static void run(Bench *b, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += STEP_MS) {
        b->now += STEP_MS;
        if (b->radio_on && t % RADIO_PERIOD_MS == 0) {
            uint16_t raw[CRSF_CHANNELS];
            for (int i = 0; i < CRSF_CHANNELS; ++i) raw[i] = crsf_us_to_raw(b->stick_us[i]);
            const CrsfFrame frame = channels_frame(raw);
            supervisor_radio_frame(&b->s, &frame, b->now);
        }
        if (b->autopilot_on && t % AUTOPILOT_PERIOD_MS == 0) {
            uint16_t raw[CRSF_CHANNELS] = {0};
            for (int i = 0; i < 6; ++i) raw[i] = crsf_us_to_raw(b->autopilot_us[i]);
            raw[14] = crsf_us_to_raw(b->autopilot_ready ? HIGH : LOW);
            if (!b->autopilot_frozen) b->counter = (uint16_t)((b->counter + 1) % 2048);
            raw[15] = b->counter;
            const CrsfFrame frame = channels_frame(raw);
            supervisor_autopilot_frame(&b->s, &frame, b->now);
        }
        b->out = supervisor_update(&b->s, b->supply_mv, b->now);
    }
}

static void arm(Bench *b) {
    b->radio_on = true;
    run(b, 500);
    b->stick_us[4] = HIGH;
    run(b, 100);
    CHECK(b->s.armed);
    b->stick_us[2] = 1700;
    run(b, 100);
}

static bool near_us(uint16_t a, uint16_t b) { return a <= b + 1 && b <= a + 1; }

static void crsf_round_trip(void) {
    uint16_t raw[CRSF_CHANNELS], back[CRSF_CHANNELS];
    for (int i = 0; i < CRSF_CHANNELS; ++i) raw[i] = (uint16_t)(i * 136 + 7);
    const CrsfFrame frame = channels_frame(raw);
    CHECK(crsf_decode_channels(&frame, back));
    CHECK(memcmp(raw, back, sizeof raw) == 0);
    CHECK(crsf_raw_to_us(172) == 988);
    CHECK(crsf_raw_to_us(992) == 1500);
    CHECK(crsf_raw_to_us(1811) == 2011);
    CHECK(crsf_raw_to_us(0) == 988 && crsf_raw_to_us(2047) == 2012);
    for (uint16_t us = 988; us <= 2011; ++us) CHECK(near_us(crsf_raw_to_us(crsf_us_to_raw(us)), us));
}

// A frame written out by hand, so that encoder and decoder cannot share a mistake:
// all channels at 992 (binary 01111100000), CRC computed separately.
static void crsf_known_frame(void) {
    const uint8_t wire[CRSF_CHANNELS_FRAME] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07,
                                               0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xE0, 0x03, 0x1F, 0xF8,
                                               0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD};
    CrsfParser parser;
    crsf_parser_init(&parser);
    CrsfFrame frame = {0};
    int found = 0;
    for (int i = 0; i < CRSF_CHANNELS_FRAME; ++i) found += crsf_parser_feed(&parser, wire[i], &frame);
    uint16_t raw[CRSF_CHANNELS];
    CHECK(found == 1);
    CHECK(crsf_decode_channels(&frame, raw));
    for (int i = 0; i < CRSF_CHANNELS; ++i) CHECK(raw[i] == 992);
}

static void crsf_recovers_from_damage(void) {
    uint16_t raw[CRSF_CHANNELS] = {992};
    uint8_t wire[CRSF_CHANNELS_FRAME];
    crsf_encode_channels(raw, wire);
    for (int damaged = 0; damaged < CRSF_CHANNELS_FRAME; ++damaged) {
        for (int bit = 0; bit < 8; ++bit) {
            CrsfParser parser;
            crsf_parser_init(&parser);
            CrsfFrame frame;
            int found = 0;
            for (int copy = 0; copy < 5; ++copy) {
                for (int i = 0; i < CRSF_CHANNELS_FRAME; ++i) {
                    uint8_t byte = wire[i];
                    if (copy == 0 && i == damaged) byte ^= (uint8_t)(1u << bit);
                    found += crsf_parser_feed(&parser, byte, &frame);
                }
            }
            // The damaged frame never counts and the undamaged ones are all found.
            CHECK(found == 4);
        }
    }
}

static void waits_for_radio(void) {
    Bench b = bench(true);
    b.autopilot_on = true;
    run(&b, 3000);
    CHECK(b.s.mode == MODE_WAITING);
    CHECK(b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
}

static void pilot_flies(void) {
    Bench b = bench(false);
    arm(&b);
    b.stick_us[0] = 1200, b.stick_us[1] = 1300, b.stick_us[3] = 1800;
    run(&b, 100);
    CHECK(b.s.mode == MODE_PILOT && b.out.light_pilot && !b.out.light_error);
    CHECK(near_us(b.out.motor_us, 1700));
    CHECK(near_us(b.out.servo_us[0], 1200));
    CHECK(near_us(b.out.servo_us[1], 1300));
    CHECK(near_us(b.out.servo_us[2], 1800));
}

static void arming_needs_low_throttle(void) {
    Bench b = bench(false);
    b.radio_on = true;
    b.stick_us[2] = 1400;
    run(&b, 500);
    b.stick_us[4] = HIGH;
    run(&b, 200);
    CHECK(!b.s.armed && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    b.stick_us[2] = LOW;  // lowering the throttle afterwards does not arm by itself
    run(&b, 200);
    CHECK(!b.s.armed);
    b.stick_us[4] = LOW;
    run(&b, 100);
    b.stick_us[4] = HIGH;
    run(&b, 100);
    CHECK(b.s.armed);
    b.stick_us[2] = 1500;
    run(&b, 100);
    b.stick_us[4] = LOW;
    run(&b, 40);
    CHECK(!b.s.armed && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
}

static void restart_with_arm_switch_on_keeps_motor_off(void) {
    Bench b = bench(false);
    b.radio_on = true;
    b.stick_us[4] = HIGH;
    run(&b, 1000);
    b.stick_us[2] = 1800;
    run(&b, 1000);
    CHECK(!b.s.armed && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    CHECK(b.s.mode == MODE_PILOT);  // the surfaces still work
}

static void radio_loss_without_autopilot(void) {
    Bench b = bench(false);
    b.autopilot_on = true;  // connected, but not allowed to steer
    arm(&b);
    b.radio_on = false;
    run(&b, 400);
    CHECK(b.s.mode == MODE_PILOT);  // short gaps are bridged
    run(&b, 200);
    CHECK(b.s.mode == MODE_FALLBACK && b.out.light_error);
    CHECK(b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    CHECK(b.out.servo_us[2] == 1511);
    b.radio_on = true;
    run(&b, 150);
    CHECK(b.s.mode == MODE_FALLBACK);  // a few frames are not a stable link
    run(&b, 200);
    // Steering returns, but the motor waits until the pilot lowers the throttle once.
    CHECK(b.s.mode == MODE_PILOT && b.s.armed);
    CHECK(b.out.servo_us[2] == 1500 && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    run(&b, 5000);
    CHECK(b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    b.stick_us[2] = LOW;
    run(&b, 40);
    b.stick_us[2] = 1700;
    run(&b, 40);
    CHECK(near_us(b.out.motor_us, 1700));
}

static void short_radio_gap_keeps_the_motor(void) {
    Bench b = bench(false);
    arm(&b);
    b.radio_on = false;
    run(&b, 400);
    b.radio_on = true;
    run(&b, 100);
    CHECK(b.s.mode == MODE_PILOT && near_us(b.out.motor_us, 1700));
}

static void receiver_that_repeats_stale_channels(void) {
    Bench b = bench(false);
    arm(&b);
    CrsfFrame frame = quality_frame(0);
    for (int i = 0; i < 6; ++i) {  // channels keep coming, but link quality is zero
        supervisor_radio_frame(&b.s, &frame, b.now);
        run(&b, 100);
    }
    CHECK(b.s.mode == MODE_FALLBACK);
    run(&b, 5000);  // the reports stop too: still no proof of a working link
    CHECK(b.s.mode == MODE_FALLBACK);
    frame = quality_frame(90);
    supervisor_radio_frame(&b.s, &frame, b.now);
    run(&b, 400);
    CHECK(b.s.mode == MODE_PILOT);
}

static void lost_statistics_do_not_block_pilot(void) {
    Bench b = bench(false);
    arm(&b);  // without any report
    const CrsfFrame frame = quality_frame(90);
    supervisor_radio_frame(&b.s, &frame, b.now);
    run(&b, 5000);
    CHECK(b.s.mode == MODE_PILOT && near_us(b.out.motor_us, 1700));
}

static void autopilot_needs_a_switch_movement(void) {
    Bench b = bench(true);
    b.stick_us[5] = HIGH;  // already on at power-up
    b.autopilot_on = true;
    arm(&b);
    run(&b, 500);
    CHECK(b.s.mode == MODE_PILOT);
    b.stick_us[5] = LOW;
    run(&b, 100);
    b.stick_us[5] = HIGH;
    run(&b, 100);
    CHECK(b.s.mode == MODE_AUTOPILOT && !b.out.light_pilot && !b.out.light_error);
    CHECK(near_us(b.out.motor_us, 1600) && near_us(b.out.servo_us[4], 1600));
    b.stick_us[5] = LOW;
    run(&b, 40);
    CHECK(b.s.mode == MODE_PILOT);
}

static void autopilot_not_allowed_or_not_ready(void) {
    Bench b = bench(false);
    b.autopilot_on = true;
    arm(&b);
    b.stick_us[5] = HIGH;
    run(&b, 500);
    CHECK(b.s.mode == MODE_PILOT);

    b = bench(true);
    b.autopilot_on = true;
    b.autopilot_ready = false;
    arm(&b);
    b.stick_us[5] = HIGH;
    run(&b, 500);
    CHECK(b.s.mode == MODE_PILOT);
    b.autopilot_ready = true;  // becoming ready later does not take control either
    run(&b, 500);
    CHECK(b.s.mode == MODE_PILOT);
}

static Bench flying_on_autopilot(void) {
    Bench b = bench(true);
    b.autopilot_on = true;
    arm(&b);
    b.stick_us[5] = HIGH;
    run(&b, 200);
    CHECK(b.s.mode == MODE_AUTOPILOT);
    return b;
}

static void arming_waits_until_the_pilot_flies(void) {
    Bench b = flying_on_autopilot();
    b.stick_us[2] = b.stick_us[4] = LOW;
    run(&b, 100);
    CHECK(!b.s.armed && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    b.stick_us[4] = HIGH;
    run(&b, 200);
    CHECK(b.s.mode == MODE_AUTOPILOT && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    b.stick_us[5] = LOW;
    run(&b, 100);
    CHECK(b.s.mode == MODE_PILOT && b.s.armed);
}

static void not_ready_report_counts_at_once(void) {
    Bench b = flying_on_autopilot();
    b.autopilot_ready = false;
    run(&b, 5);
    CHECK(b.s.mode == MODE_FALLBACK);
}

static void autopilot_stops(void) {
    // Silent, frozen on its last frame, or reporting a problem: all count as stopped.
    for (int kind = 0; kind < 3; ++kind) {
        Bench b = flying_on_autopilot();
        if (kind == 0) b.autopilot_on = false;
        if (kind == 1) b.autopilot_frozen = true;
        if (kind == 2) b.autopilot_ready = false;
        run(&b, 150);
        CHECK(b.s.mode == MODE_FALLBACK && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
        b.autopilot_on = b.autopilot_ready = true;
        b.autopilot_frozen = false;
        run(&b, 1000);
        CHECK(b.s.mode == MODE_FALLBACK);  // a restarted flight computer stays out
        if (kind == 0) b.stick_us[0] = 1700;  // the pilot takes over with a stick
        else b.stick_us[5] = LOW;             // or with the switch
        run(&b, 40);
        CHECK(b.s.mode == MODE_PILOT);
        run(&b, 500);
        CHECK(b.s.mode == MODE_PILOT && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
        b.stick_us[2] = LOW;
        run(&b, 40);
        b.stick_us[2] = 1700;
        run(&b, 40);
        CHECK(near_us(b.out.motor_us, 1700));
    }
}

static void autopilot_flies_home_after_radio_loss(void) {
    Bench b = bench(true);
    b.autopilot_on = true;
    arm(&b);
    b.radio_on = false;
    run(&b, 600);
    CHECK(b.s.mode == MODE_AUTOPILOT && near_us(b.out.motor_us, 1600));
    b.radio_on = true;
    run(&b, 400);
    // The glider may have landed meanwhile, so the motor waits for a lowered throttle.
    CHECK(b.s.mode == MODE_PILOT && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
    b.stick_us[2] = LOW;
    run(&b, 40);
    b.stick_us[2] = 1700;
    run(&b, 40);
    CHECK(near_us(b.out.motor_us, 1700));

    b.radio_on = false;
    run(&b, 600);
    b.autopilot_on = false;
    run(&b, 200);
    CHECK(b.s.mode == MODE_FALLBACK && b.out.motor_us == SUPERVISOR_MOTOR_OFF_US);
}

static void low_supply_only_warns(void) {
    Bench b = bench(false);
    arm(&b);
    b.supply_mv = 4200;
    run(&b, 50);
    CHECK(!b.s.low_supply);  // a short dip is normal when servos start
    run(&b, 100);
    CHECK(b.s.low_supply && b.s.mode == MODE_PILOT);
}

static void survives_timer_wrap(void) {
    Bench b = bench_at(false, UINT32_MAX - 900);
    arm(&b);
    run(&b, 1000);
    CHECK(b.now < 5000 && b.s.mode == MODE_PILOT && b.s.armed);
    b.radio_on = false;
    run(&b, 600);
    CHECK(b.s.mode == MODE_FALLBACK);
}

static void status_frame_reports_state(void) {
    Bench b = bench(true);
    arm(&b);
    uint8_t wire[CRSF_CHANNELS_FRAME];
    uint16_t raw[CRSF_CHANNELS], first = 0;
    for (int i = 0; i < 2; ++i) {
        supervisor_status_frame(&b.s, wire);
        CrsfParser parser;
        crsf_parser_init(&parser);
        CrsfFrame frame = {0};
        for (int k = 0; k < CRSF_CHANNELS_FRAME; ++k) crsf_parser_feed(&parser, wire[k], &frame);
        CHECK(crsf_decode_channels(&frame, raw));
        CHECK(raw[14] == (MODE_PILOT | 4 | 8));
        if (i == 0) first = raw[15];
    }
    CHECK(raw[15] == first + 1);
}

// Random switching, noise and failures. Whatever happens, these rules must hold.
static void random_events_never_break_the_rules(void) {
    uint32_t random = 12345;
    for (int flight = 0; flight < 200; ++flight) {
        Bench b = bench(flight % 2 == 0);
        bool lowered = true;  // the pilot lowered the throttle since the last fallback
        for (int i = 0; i < 400; ++i) {
            random = random * 1664525u + 1013904223u;
            const uint32_t r = random >> 8;
            switch (r % 9) {
                case 0: b.radio_on = !b.radio_on; break;
                case 1: b.autopilot_on = !b.autopilot_on; break;
                case 2: b.autopilot_frozen = !b.autopilot_frozen; break;
                case 3: b.autopilot_ready = !b.autopilot_ready; break;
                case 4: b.stick_us[4] = b.stick_us[4] == LOW ? HIGH : LOW; break;
                case 5: b.stick_us[5] = b.stick_us[5] == LOW ? HIGH : LOW; break;
                case 6: b.stick_us[2] = b.stick_us[2] == LOW ? 1700 : LOW; break;
                case 7: b.stick_us[r / 9 % 4] = (uint16_t)(988 + r / 36 % 1024); break;
                default: b.supply_mv = (uint16_t)(r % 6000); break;
            }
            run(&b, 10 + r / 9 % 300);
            const bool motor = b.out.motor_us != SUPERVISOR_MOTOR_OFF_US;
            if (b.s.mode == MODE_FALLBACK) lowered = false;
            else if (b.stick_us[2] <= 1051) lowered = true;
            CHECK(!motor || lowered);
            const bool flown = b.s.mode == MODE_PILOT || b.s.mode == MODE_AUTOPILOT;
            CHECK(!motor || (b.s.armed && flown));
            CHECK(b.s.config.autopilot_allowed || b.s.mode != MODE_AUTOPILOT);
            CHECK(b.s.mode != MODE_PILOT || b.s.radio.up);
            CHECK(b.s.mode != MODE_AUTOPILOT || b.s.autopilot.up);
            CHECK(b.out.motor_us >= 1000 && b.out.motor_us <= 2000);
            for (int k = 0; k < SUPERVISOR_SERVOS; ++k) {
                CHECK(b.out.servo_us[k] >= 988 && b.out.servo_us[k] <= 2012);
            }
        }
        // The pilot can always get control back: radio on, both switches off.
        b.radio_on = true;
        b.stick_us[4] = b.stick_us[5] = LOW;
        run(&b, 1500);
        CHECK(b.s.mode == MODE_PILOT);
    }
}

int main(void) {
    crsf_round_trip();
    crsf_known_frame();
    crsf_recovers_from_damage();
    waits_for_radio();
    pilot_flies();
    arming_needs_low_throttle();
    restart_with_arm_switch_on_keeps_motor_off();
    radio_loss_without_autopilot();
    short_radio_gap_keeps_the_motor();
    receiver_that_repeats_stale_channels();
    lost_statistics_do_not_block_pilot();
    autopilot_needs_a_switch_movement();
    autopilot_not_allowed_or_not_ready();
    arming_waits_until_the_pilot_flies();
    not_ready_report_counts_at_once();
    autopilot_stops();
    autopilot_flies_home_after_radio_loss();
    low_supply_only_warns();
    survives_timer_wrap();
    status_frame_reports_state();
    random_events_never_break_the_rules();
    printf("%d failures\n", failures);
    return failures != 0;
}
