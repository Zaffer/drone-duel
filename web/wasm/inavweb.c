// SPDX-License-Identifier: GPL-3.0-or-later
// drone-duels: INAV in the page. The harness of INAV 9.1's SITL target built to WebAssembly as
// the target SITL_WEB (scripts/inav-web.patch adds it; scripts/setup-web.sh copies this file
// into the checkout's src/main/target/SITL_WEB/). The page's worker (web/src/sim/inav.ts) is
// the other side of every function here.
//
// One module instance is one flight controller, on a virtual clock: it runs only inside
// inw_step, which runs INAV's scheduler a quantum at a time, as its main loop would on a
// clock that never waits. Stock SITL's parts that need an operating system are here instead:
// the clock, the UARTs (rings in memory, as in web/wasm/bfweb.c, in place of TCP ports), the
// eeprom (in memory: the page carries its image from instance to instance), and the simulator
// link: inw_exchange does what target/SITL/sim/xplane.c does with each X-Plane packet (the
// same datarefs, the same conversions, the same fake sensors, the attitude given by the
// simulator rather than estimated, as SITL without --useimu), and gives back what it would
// send: the throttle and the yokes, by the game's channel map (drone_duels.firmware.inav's
// CHANMAP, M01-01,S01-02,S02-03).
//
// So the game's native INAV and this one see the same numbers: the worker computes the
// datarefs as drone_duels.bridges.xplane does, and they go through the same code.

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

#include "common/maths.h"
#include "common/utils.h"

#include "config/config_streamer.h"

#include "drivers/accgyro/accgyro_fake.h"
#include "drivers/barometer/barometer_fake.h"
#include "drivers/compass/compass_fake.h"
#include "drivers/pitotmeter/pitotmeter_fake.h"
#include "drivers/pwm_mapping.h"
#include "drivers/rangefinder/rangefinder_virtual.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/timer.h"

#include "build/version.h"

#include "fc/fc_init.h"
#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/servos.h"

#include "io/gps.h"
#include "io/rangefinder.h"
#include "io/serial.h"

#include "rx/sim.h"

#include "scheduler/scheduler.h"

#include "sensors/acceleration.h"
#include "sensors/battery_sensor_fake.h"

#include "target/SITL/sim/simHelper.h"

#define INW_EXPORT(name) __attribute__((used, export_name(#name)))

// ===========================================================================
// The clock
// ===========================================================================

// Between runs of the scheduler, µs of the virtual clock: INAV's loop on a board spins on its
// scheduler with nothing between, so a task falls due at most this late.
#define INW_QUANTUM_US 10

static uint64_t clockUs;

timeUs_t micros(void)
{
    return (timeUs_t)clockUs;
}

uint64_t microsISR(void)
{
    return clockUs;
}

uint32_t millis(void)
{
    return (uint32_t)(clockUs / 1000);
}

// A wait moves the clock on: nothing else runs meanwhile, as on a board.
void delayMicroseconds(timeUs_t us)
{
    clockUs += us;
}

void delay(timeMs_t ms)
{
    clockUs += (uint64_t)ms * 1000;
}

// ===========================================================================
// The system, as target/SITL/target.c stubs it
// ===========================================================================

const int timerHardwareCount = 0;
timerHardware_t timerHardware[1];
uint32_t SystemCoreClock = 500 * 1e6;
char _estack = 0;
char _Min_Stack_Size = 0;

void systemInit(void)
{
    fprintf(stderr, "[SYSTEM] INAV %d.%d.%d in the page\n", FC_VERSION_MAJOR, FC_VERSION_MINOR, FC_VERSION_PATCH_LEVEL);
}

// A reboot (a save, the configurator's Save and Reboot): the module's instance ends, and the
// page boots a new one on the eeprom this one leaves (web/src/sim/inav.ts's FirmwareExit).
void systemReset(void)
{
    fprintf(stderr, "[SYSTEM] Reset\n");
    exit(0);
}

void systemResetToBootloader(void)
{
    fprintf(stderr, "[SYSTEM] Reset to bootloader\n");
    exit(0);
}

void failureMode(failureMode_e mode)
{
    fprintf(stderr, "[SYSTEM] failureMode %d\n", mode);
    exit(1);
}

uint32_t getEscUpdateFrequency(void)
{
    return 400;
}

pwmInitError_e getPwmInitError(void)
{
    return PWM_INIT_ERROR_NONE;
}

const char *getPwmInitErrorMessage(void)
{
    return "No error";
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
}

void timerInit(void)
{
}

bool isMPUSoftReset(void)
{
    return false;
}

// Single threaded: the simulator's values go in between runs of the scheduler.
bool lockMainPID(void)
{
    return true;
}

void unlockMainPID(void)
{
}

char *strnstr(const char *s, const char *find, size_t slen)
{
    const size_t len = strlen(find);
    if (len == 0) {
        return (char *)s;
    }
    for (; slen >= len && *s; s++, slen--) {
        if (*s == *find && strncmp(s, find, len) == 0) {
            return (char *)s;
        }
    }
    return NULL;
}

// SITL's serial proxy (a real board's UART passed through to SITL): none here.
bool serialFCProxy = false;
int serialUartIndex = -1;

void serialProxyInit(void)
{
}

void serialProxyStart(void)
{
}

void serialProxyProcess(void)
{
}

void serialProxyClose(void)
{
}

bool serialProxyIsConnected(void)
{
    return false;
}

// ===========================================================================
// UARTs, in place of SITL's TCP ports (io/serial.c's uartOpen calls tcpOpen)
// ===========================================================================

#define INW_RX_SIZE 4096    // to the flight controller
// From it: a whole HD OSD screen, and the CLI's `dump all` written in one go with nobody
// reading meanwhile (bfweb.c's reasoning; INAV's is larger still).
#define INW_TX_SIZE 262144

typedef struct {
    serialPort_t port;
    bool open;
    uint8_t rx[INW_RX_SIZE];
    uint8_t tx[INW_TX_SIZE];
} inwPort_t;

static inwPort_t ports[SERIAL_PORT_COUNT];

static uint32_t used(uint32_t head, uint32_t tail, uint32_t size)
{
    return head >= tail ? head - tail : size + head - tail;
}

static void inwWrite(serialPort_t *p, uint8_t ch)
{
    const uint32_t next = (p->txBufferHead + 1) % p->txBufferSize;
    if (next == p->txBufferTail) {
        return; // nobody reading: the oldest stays, as a full UART drops
    }
    p->txBuffer[p->txBufferHead] = ch;
    p->txBufferHead = next;
}

static void inwWriteBuf(serialPort_t *p, const void *data, int count)
{
    const uint8_t *bytes = data;
    for (int i = 0; i < count; i++) {
        inwWrite(p, bytes[i]);
    }
}

static uint32_t inwRxWaiting(const serialPort_t *p)
{
    return used(p->rxBufferHead, p->rxBufferTail, p->rxBufferSize);
}

static uint32_t inwTxFree(const serialPort_t *p)
{
    return p->txBufferSize - 1 - used(p->txBufferHead, p->txBufferTail, p->txBufferSize);
}

static uint8_t inwRead(serialPort_t *p)
{
    const uint8_t ch = p->rxBuffer[p->rxBufferTail];
    p->rxBufferTail = (p->rxBufferTail + 1) % p->rxBufferSize;
    return ch;
}

static void inwSetBaudRate(serialPort_t *p, uint32_t baudRate)
{
    p->baudRate = baudRate;
}

// The firmware's side is done with a byte once it is in the ring (a wire has no queue).
static bool inwTxEmpty(const serialPort_t *p)
{
    UNUSED(p);
    return true;
}

static void inwSetMode(serialPort_t *p, portMode_t mode)
{
    p->mode = mode;
}

static void inwSetOptions(serialPort_t *p, portOptions_t options)
{
    p->options = options;
}

// As a TCP port with its client connected: something is always there to hear it.
static bool inwIsConnected(const serialPort_t *p)
{
    UNUSED(p);
    return true;
}

static const struct serialPortVTable inwVTable = {
    .serialWrite = inwWrite,
    .serialTotalRxWaiting = inwRxWaiting,
    .serialTotalTxFree = inwTxFree,
    .serialRead = inwRead,
    .serialSetBaudRate = inwSetBaudRate,
    .isSerialTransmitBufferEmpty = inwTxEmpty,
    .setMode = inwSetMode,
    .setOptions = inwSetOptions,
    .isConnected = inwIsConnected,
    .writeBuf = inwWriteBuf,
    .beginWrite = NULL,
    .endWrite = NULL,
    .isIdle = NULL,
};

serialPort_t *tcpOpen(USART_TypeDef *USARTx, serialReceiveCallbackPtr callback, void *rxCallbackData, uint32_t baudRate, portMode_t mode, portOptions_t options)
{
    const uint32_t id = (uint32_t)(uintptr_t)USARTx;
    if (id < 1 || id > SERIAL_PORT_COUNT) {
        return NULL;
    }
    inwPort_t *s = &ports[id - 1];
    memset(&s->port, 0, sizeof(s->port));
    s->open = true;
    s->port.vTable = &inwVTable;
    s->port.identifier = id - 1;
    s->port.rxBuffer = s->rx;
    s->port.txBuffer = s->tx;
    s->port.rxBufferSize = INW_RX_SIZE;
    s->port.txBufferSize = INW_TX_SIZE;
    s->port.rxCallback = callback;
    s->port.rxCallbackData = rxCallbackData;
    s->port.baudRate = baudRate;
    s->port.mode = mode;
    s->port.options = options;
    return &s->port;
}

// ===========================================================================
// The simulator: target/SITL/sim/xplane.c's exchange, without the socket
// ===========================================================================

// The datarefs INAV subscribes to on plain X-Plane, in this order (web/src/sim/inav.ts's
// SIM_FIELDS): what drone_duels.bridges.xplane's `readings` gives, by name.
enum {
    SIM_LATITUDE,
    SIM_LONGITUDE,
    SIM_ELEVATION,
    SIM_AGL,
    SIM_LOCAL_VX,
    SIM_LOCAL_VY,
    SIM_LOCAL_VZ,
    SIM_GROUNDSPEED,
    SIM_TRUE_AIRSPEED,
    SIM_PHI,
    SIM_THETA,
    SIM_PSI,
    SIM_HPATH,
    SIM_G_AXIL,
    SIM_G_SIDE,
    SIM_G_NRML,
    SIM_P,
    SIM_Q,
    SIM_R,
    SIM_BARO_INHG,
    SIM_HAS_JOYSTICK,
    SIM_JOY_ROLL,
    SIM_JOY_PITCH,
    SIM_JOY_THROTTLE,
    SIM_JOY_YAW,
    SIM_JOY_CH5,
    SIM_JOY_CH6,
    SIM_JOY_CH7,
    SIM_JOY_CH8,
    SIM_FIELDS
};

#define JOYSTICK_AXES 8
#define OUT_THROTTLE 0
#define OUT_YOKES 1

static double simIn[SIM_FIELDS];
static double simOut[4];
static bool connected;

// The channel map: output 1 motor 1, outputs 2 and 3 servos 1 and 2 (bit 7 a motor), as
// target.c's parseMapping leaves "M01-01,S01-02,S02-03": it counts motors from 1 but takes a
// servo's number as its index, and the Chupito's mixer drives servos 1 and 2.
static const uint8_t pwmMapping[] = { 0x80 | 0, 1, 2 };

INW_EXPORT(inw_sim) double *inw_sim(void)
{
    return simIn;
}

INW_EXPORT(inw_sim_fields) uint32_t inw_sim_fields(void)
{
    return SIM_FIELDS;
}

// One packet's worth, both ways: first what INAV would send (from its mixer as it stands),
// into inw_outputs; then the datarefs in inw_sim, taken as xplane.c takes them. X-Plane's
// values travel as single-precision floats, so they are cut to that first.
INW_EXPORT(inw_exchange) void inw_exchange(void)
{
    float motorValue = 0;
    float yokeValues[3] = { 0 };
    int y = 0;
    for (unsigned i = 0; i < ARRAYLEN(pwmMapping); i++) {
        if (y > 2) {
            break;
        }
        if (pwmMapping[i] & 0x80) {
            motorValue = PWM_TO_FLOAT_0_1(motor[pwmMapping[i] & 0x7f]);
        } else {
            yokeValues[y] = PWM_TO_FLOAT_MINUS_1_1(servo[pwmMapping[i]]);
            y++;
        }
    }
    simOut[OUT_THROTTLE] = motorValue;
    for (int i = 0; i < 3; i++) {
        simOut[OUT_YOKES + i] = yokeValues[i];
    }

    float v[SIM_FIELDS];
    for (int i = 0; i < SIM_FIELDS; i++) {
        v[i] = (float)simIn[i];
    }
    float hpath = v[SIM_HPATH];
    float yaw = v[SIM_PSI];
    if (hpath < 0) {
        hpath += 3600;
    }
    if (yaw < 0) {
        yaw += 3600;
    }

    if (v[SIM_HAS_JOYSTICK] >= 1) {
        uint16_t channelValues[JOYSTICK_AXES];
        channelValues[0] = FLOAT_MINUS_1_1_TO_PWM(v[SIM_JOY_ROLL]);
        channelValues[1] = FLOAT_MINUS_1_1_TO_PWM(v[SIM_JOY_PITCH]);
        channelValues[2] = FLOAT_0_1_TO_PWM(v[SIM_JOY_THROTTLE]);
        channelValues[3] = FLOAT_MINUS_1_1_TO_PWM(v[SIM_JOY_YAW]);
        channelValues[4] = FLOAT_0_1_TO_PWM(v[SIM_JOY_CH5]);
        channelValues[5] = FLOAT_0_1_TO_PWM(v[SIM_JOY_CH6]);
        channelValues[6] = FLOAT_0_1_TO_PWM(v[SIM_JOY_CH7]);
        channelValues[7] = FLOAT_0_1_TO_PWM(v[SIM_JOY_CH8]);
        rxSimSetChannelValue(channelValues, JOYSTICK_AXES);
    }

    gpsFakeSet(
        GPS_FIX_3D,
        16,
        (int32_t)roundf(v[SIM_LATITUDE] * 10000000),
        (int32_t)roundf(v[SIM_LONGITUDE] * 10000000),
        (int32_t)roundf(v[SIM_ELEVATION] * 100),
        (int16_t)roundf(v[SIM_GROUNDSPEED] * 100), (int16_t)roundf(hpath * 10),
        0,
        0,
        0,
        0
    );

    // The height above the ground as a rangefinder, as xplane.c does on plain X-Plane.
    const int32_t altitudeOverGround = (int32_t)roundf(v[SIM_AGL] * 100);
    if (altitudeOverGround > 0 && altitudeOverGround <= RANGEFINDER_VIRTUAL_MAX_RANGE_CM) {
        fakeRangefindersSetData(altitudeOverGround);
    } else {
        fakeRangefindersSetData(-1);
    }

    const int16_t rollInav = v[SIM_PHI] * 10;
    const int16_t pitchInav = -v[SIM_THETA] * 10;
    const int16_t yawInav = yaw * 10;
    imuSetAttitudeRPY(rollInav, pitchInav, yawInav);
    imuUpdateAttitude(micros());

    fakeAccSet(
        constrainToInt16(-v[SIM_G_AXIL] * GRAVITY_MSS * 1000.0f),
        constrainToInt16(v[SIM_G_SIDE] * GRAVITY_MSS * 1000.0f),
        constrainToInt16(v[SIM_G_NRML] * GRAVITY_MSS * 1000.0f)
    );
    fakeGyroSet(
        constrainToInt16(v[SIM_P] * 16.0f),
        constrainToInt16(-v[SIM_Q] * 16.0f),
        constrainToInt16(-v[SIM_R] * 16.0f)
    );
    fakePitotSetAirspeed(v[SIM_TRUE_AIRSPEED] * 100.0f);
    fakeBaroSet((int32_t)roundf(v[SIM_BARO_INHG] * 3386.39f), DEGREES_TO_CENTIDEGREES(21));
    fakeBattSensorSetVbat(16.8f * 100);

    fpQuaternion_t quat;
    fpVector3_t north = { .x = 1.0f, .y = 0.0f, .z = 0.0f };
    computeQuaternionFromRPY(&quat, rollInav, pitchInav, yawInav);
    transformVectorEarthToBody(&north, &quat);
    fakeMagSet(
        constrainToInt16(north.x * 1024.0f),
        constrainToInt16(north.y * 1024.0f),
        constrainToInt16(north.z * 1024.0f)
    );

    // The first packet: xplane.c's INIT_CONNECTION.
    if (!connected) {
        connected = true;
        ENABLE_ARMING_FLAG(SIMULATOR_MODE_SITL);
        ENABLE_STATE(ACCELEROMETER_CALIBRATED);
    }
}

// What INAV sent on the last exchange: the throttle (0..1), then the three yokes (-1..1).
INW_EXPORT(inw_outputs) double *inw_outputs(void)
{
    return simOut;
}

// ===========================================================================
// The page's side
// ===========================================================================

// Bytes cross here: the page writes what it sends before the call, and reads what a call
// returns after it.
#define INW_IO_SIZE 65536
static uint8_t io[INW_IO_SIZE];

INW_EXPORT(inw_io) uint8_t *inw_io(void)
{
    return io;
}

INW_EXPORT(inw_io_size) uint32_t inw_io_size(void)
{
    return INW_IO_SIZE;
}

// Boot: the firmware's own init (main.c's; its loopback is for a board's soft serial), on the eeprom as it is in memory (zeroed: its
// defaults, which it writes there).
INW_EXPORT(inw_boot) void inw_boot(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    init();
}

INW_EXPORT(inw_eeprom) uint8_t *inw_eeprom(void)
{
    return eepromData;
}

INW_EXPORT(inw_eeprom_size) uint32_t inw_eeprom_size(void)
{
    return EEPROM_SIZE;
}

// The firmware on by `us` µs of its own clock: main.c's loop, a quantum at a time.
INW_EXPORT(inw_step) void inw_step(uint32_t us)
{
    static uint64_t target;
    if (target < clockUs) {
        target = clockUs;
    }
    target += us;
    while (clockUs < target) {
        clockUs += INW_QUANTUM_US;
        scheduler();
    }
}

INW_EXPORT(inw_micros) double inw_micros(void)
{
    return (double)clockUs;
}

INW_EXPORT(inw_armed) uint32_t inw_armed(void)
{
    return ARMING_FLAG(ARMED) ? 1 : 0;
}

// INAV's armingFlags (fc/runtime_config.h): what blocks arming, bit by bit, as
// MSP2_INAV_STATUS gives them.
INW_EXPORT(inw_arming_flags) uint32_t inw_arming_flags(void)
{
    return armingFlags;
}

// To UART `uart` (1 is UART1): the `len` bytes in inw_io. Returns how many it took.
INW_EXPORT(inw_serial_write) uint32_t inw_serial_write(uint32_t uart, uint32_t len)
{
    if (uart < 1 || uart > SERIAL_PORT_COUNT || !ports[uart - 1].open) {
        return 0;
    }
    serialPort_t *p = &ports[uart - 1].port;
    uint32_t n = 0;
    for (; n < len && n < INW_IO_SIZE; n++) {
        if (p->rxCallback) {
            p->rxCallback(io[n], p->rxCallbackData);
            continue;
        }
        const uint32_t next = (p->rxBufferHead + 1) % p->rxBufferSize;
        if (next == p->rxBufferTail) {
            break;
        }
        p->rxBuffer[p->rxBufferHead] = io[n];
        p->rxBufferHead = next;
    }
    return n;
}

// From UART `uart`: what the firmware has sent since the last read, into inw_io. Returns how
// many bytes.
INW_EXPORT(inw_serial_read) uint32_t inw_serial_read(uint32_t uart)
{
    if (uart < 1 || uart > SERIAL_PORT_COUNT || !ports[uart - 1].open) {
        return 0;
    }
    serialPort_t *p = &ports[uart - 1].port;
    uint32_t n = 0;
    while (p->txBufferTail != p->txBufferHead && n < INW_IO_SIZE) {
        io[n++] = p->txBuffer[p->txBufferTail];
        p->txBufferTail = (p->txBufferTail + 1) % p->txBufferSize;
    }
    return n;
}
