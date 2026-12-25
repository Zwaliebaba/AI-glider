// Main loop of the supervisor: reads both serial links, decides, drives the outputs.
#include "hardware.h"

enum { UPDATE_MS = 5, STATUS_MS = 20, CONSOLE_MS = 200 };

static void console_number(const char *label, uint32_t value) {
    char text[11];
    char *p = text + sizeof text - 1;
    *p = '\0';
    do {
        *--p = (char)('0' + value % 10);
        value /= 10;
    } while (value);
    console_write(label);
    console_write(p);
}

static void console_status(const Supervisor *s, const SupervisorOutput *out, uint16_t supply_mv) {
    console_write(supervisor_mode_name(s->mode));
    console_write(s->armed ? " armed" : " disarmed");
    if (s->motor_locked) console_write(" motor-locked");
    console_write(s->radio.up ? " radio" : " no-radio");
    console_write(s->autopilot.up ? " autopilot" : " no-autopilot");
    console_number(" supply ", supply_mv);
    console_number(" motor ", out->motor_us);
    for (int i = 0; i < SUPERVISOR_SERVOS; ++i) console_number(i ? "," : " servos ", out->servo_us[i]);
    console_write("\r\n");
}

int main(void) {
    hardware_init();
    console_write(hardware_restarted_by_watchdog() ? "supervisor: restarted by the watchdog\r\n"
                                                   : "supervisor: started\r\n");

    static Supervisor supervisor;
    static CrsfParser parser[PORT_COUNT];
    const SupervisorConfig config = supervisor_default_config();
    uint32_t now = hardware_millis();
    supervisor_init(&supervisor, &config, now);
    for (int i = 0; i < PORT_COUNT; ++i) crsf_parser_init(&parser[i]);

    uint32_t last_update = now, last_status = now, last_console = now;
    for (;;) {
        now = hardware_millis();
        uint8_t byte;
        CrsfFrame frame;
        if (serial_read(PORT_RADIO, &byte) && crsf_parser_feed(&parser[PORT_RADIO], byte, &frame)) {
            supervisor_radio_frame(&supervisor, &frame, now);
        }
        if (serial_read(PORT_AUTOPILOT, &byte) &&
            crsf_parser_feed(&parser[PORT_AUTOPILOT], byte, &frame)) {
            supervisor_autopilot_frame(&supervisor, &frame, now);
        }
        console_poll();

        if (now - last_update < UPDATE_MS) continue;
        last_update = now;
        const uint16_t supply_mv = supply_millivolts();
        const SupervisorOutput out = supervisor_update(&supervisor, supply_mv, now);
        outputs_write(&out);
        hardware_feed_watchdog();  // only here, so any hang above restarts the processor

        if (now - last_status >= STATUS_MS) {
            last_status = now;
            uint8_t wire[CRSF_CHANNELS_FRAME];
            supervisor_status_frame(&supervisor, wire);
            serial_write(PORT_AUTOPILOT, wire, sizeof wire);
        }
        if (now - last_console >= CONSOLE_MS) {
            last_console = now;
            console_status(&supervisor, &out, supply_mv);
        }
    }
}
