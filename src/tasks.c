// Tasks.c
//Andrew Espinoza

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target Platform: EK-TM4C123GXL
// Target uC:       TM4C123GH6PM
// System Clock:    80 MHz

// Hardware configuration:
// nRF24L01+ Wireless Transceiver Module on Spi2

/*
 * Sources:
 *  Mathematical Model of an IMU - nitinjsanket:
 *      https://nitinjsanket.github.io/tutorials/attitudeest/madgwick#madgwickfilt
 *
 *  Madgwick_Filter - bjohnsonfl:
 *      https://github.com/bjohnsonfl/Madgwick_Filter/blob/master/madgwickFilter.c
 *      - Using for fast-computation of the marg ahrs update
 *      - see my TM4C-Modules/9dof repo to see my SLOW easier to understand version:
 *      https://github.com/Kyojin-743/TM4C-Modules/blob/main/9dof/main.c
 *
 *  Notes:
 *      With the clock at 80Mhz, trying to run the ahrs and pid both at 1kHz, that leaves 80k total clocks in 1kHz
 *
 */

//-----------------------------------------------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

//C-Std Lib.
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>

//TM4C-Core
#include "tm4c123gh6pm.h"
#include "wait.h"
#include "asm.h"

//TM4C-Peripheral drivers
#include "nvic.h"
#include "uart0.h"
#include "gpio.h"
#include "i2c1.h"
#include "spi2.h"

//Device Drivers
#include "shell.h"
#include "kernel.h"
#include "tasks.h"
#include "nrf24l01.h"
#include "mpu6050.h"
#include "quaternion.h"
#include "qmc5883p.h"
#include "bme280.h"

//Drone Libraries
#include "dshot.h"
#include "wireless.h"

#define DEBUG_SERIAL_PRINTING 1

#define NRF24L01_CE     PORTA,2
#define NRF24L01_CSN    PORTA,3
#define NRF24L01_INT    PORTA,4

//#define I2C1SCL PORTA,6
//#define I2C1SDA PORTA,7

//#define SSI2CLK PORTB,4     // Clock
//#define SSI2FSS PORTB,5     // Frame/chip select
//#define SSI2RX  PORTB,6     // Receive
//#define SSI2TX  PORTB,7     // Transmit

#define MOTOR_FRONT_LEFT    PORTC,4 //M0PWM6 : M0 PWM3 GENA 1
#define MOTOR_FRONT_RIGHT   PORTC,5 //M0PWM7 : M0 PWM3 GENB 2
#define MOTOR_BACK_LEFT     PORTD,0 //M1PWM0 : M0 PWM0 GENA 3
#define MOTOR_BACK_RIGHT    PORTD,1 //M1PWM1 : M0 PWM0 GENB 4

#define MPU6050_INT     PORTE,4

#define RED_LED         PORTF,1
#define BLUE_LED        PORTF,2
#define HEARTBEAT       PORTF,3

#define ARM_STATE_UNARMED   0
#define ARM_STATE_ARMING    1
#define ARM_STATE_ARMED     2

//Number packets to receive while joystick is in a held postion for state transition before changing state
//Because packets are received at 1Hz, this count roughly maps to seconds held
#define ARMING_DEBOUNCE     5
#define ARMED_DEBOUNCE      4
#define UNARMED_DEBOUNCE    10

#define ARMING_OFF_POS      0
#define ARMING_REST_POS     128
#define ARMING_ON_POS       150

#define PID_INT_MIN         -50
#define PID_INT_MAX         50

#define CORRECTION_GAIN     0.5f
#define CORRECTION_MIN      -100
#define CORRECTION_MAX      100

#define LINEAR_REMAP(x,min_a,max_a,min_b,max_b) \
    ( ((x) - (min_a)) * ((max_b) - (min_b)) / ((max_a)-(min_a)) + (min_b) )

//-----------------------------------------------------------------------------
// Structs and Enums
//-----------------------------------------------------------------------------

typedef struct { float pitch, roll, yaw; } Attitude;
typedef struct { float x, y, z; } MagData;
typedef struct { float x, y, z; } BaroData;

typedef struct {
    float kp, ki, kd;
    float integral, prev_diff;
    float min, max;
} PidController;

//-----------------------------------------------------------------------------
// Globals
//-----------------------------------------------------------------------------
NRF_Packet g_packet = {0};

//-----------------------------------------------------------------------------
// (Private) Sub-Routine Prototypes
//-----------------------------------------------------------------------------

void gpioBIsr(void);
void gpioEIsr(void);
float minf(float a, float b);
float maxf(float a, float b);
float clampf(float x, float min, float max);
float deltaSeconds(void);
Vec3f gyroOffsets(void);
Vec3f correct(Vec3f raw, float A[3][3], float b[3]);
Vec3f sliding_window(Vec3f window[], Vec3f new_data, uint8_t size, uint8_t *window_idx);
Vec3f MARG_AHRS_update(Quaternion *q_est, const Vec3f *a, const Vec3f *g, const Vec3f *m, float dt_s);
Vec3f IMU_AHRS_update(Quaternion *q_est, const Vec3f *a, const Vec3f *g, float dt_s);
float pid_update(PidController *pid, float setpoint, float current, float dt);
void getSetpoints(float setpoints[4], const NRF_Packet *packet);
void mix(uint16_t speeds[4], const float corrections[4]);
int16_t joystick_2_pwm(uint8_t input);
void _arm_seq(void);
void _disarm_seq(void);
void MadgwickQuaternionUpdate(float q[4], float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz, float deltat);

void log_delta(float dt) {
    __asm(" SVC #0xD");
}


extern void svcThrottle(const uint16_t speeds[4]);
//-----------------------------------------------------------------------------
// Tasks
//-----------------------------------------------------------------------------


/* ============================================================================
 *  ESTIMATE ATTITUDE   (1kHz)          (Priority: 0)
 * ============================================================================
 *  Description: This process will read the sensors, update attitude, and run the pid loop for the motors
 *
 *  Control Flow:
 *      Wait on Mpu data ready semaphore (yields to other tasks while waiting), that is posted by interrupt
 *      reads mpu data
 *      polls qmc data ready (no interrupt)
 *      if qmc -> read qmc & marg ahrs
 *      else -> imu_ahrs
 *      pid update (with updated attitude and current setpoint)
 *      send motor control
 *
 *  Notes:
 *      no sleeping as the wait on data will provide the other tasks with time to run
 *      the mpu thus governs the speed in which this task runs (mpu6050 set at 1khz datarate)
 * */

#define WINDOW_SIZE 4
void task_ahrs_pid(void) {
    //Variables defined before main loop are inherently 'static'
    float mag_A[3][3]   =  {{0.00861610, 0.00195565, 0.00083649},
                           {0.00195565, 10.99483483, -0.22468925},
                           {0.00083649, -0.22468925, 10.5611354}};
    float mag_b [3]     =  {178.46403898, -0.03880254, -0.03374748};
    float accel_A[3][3] =  {{1.00550042, -0.00211106, -0.00102880},
                           {-0.00211106, 1.00552839, 0.00102497},
                           {-0.00102880, 0.00102497, 0.98906820}};
    float accel_b[3]    =  {0.02526037, 0.00277766, 0.01647459};
    float setpoints[4] = {0}, corrections[4] = {0};
    uint16_t speeds[4] = {0};
    Vec3f g_ofs = gyroOffsets();
    Vec3f window_a[WINDOW_SIZE] = {0};
    Vec3f window_g[WINDOW_SIZE] = {0};
    Vec3f window_m[WINDOW_SIZE] = {0};
    uint8_t idx_a = 0, idx_g = 0, idx_m = 0;
    float dt_marg_s = 0.0f;
    Quaternion q_est = {1.0f, 0.0f, 0.0f, 0.0f};
    PidController pitch_pid = {
                               .kp=.5f, .ki=.5f, .kd=.05f,
                               .integral=0.0f, .prev_diff=0.0f,
    };
    PidController roll_pid  = {
                               .kp=.5f, .ki=.5f, .kd=.05f,
                               .integral=0.0f, .prev_diff=0.0f,
    };
    PidController yaw_pid   = {
                               .kp=.5f, .ki=.5f, .kd=.05f,
                               .integral=0.0f, .prev_diff=0.0f,
    };
    Vec3f euler = {0};
    Vec3f gyro = {0};

    bool _armed = false;

    for(;;) {
        //===============
        // Read controller msg
        //===============

        NRF_Packet packet = {0};
        NRF_Packet last_valid;
        atomic_read(&g_packet, &packet, sizeof(NRF_Packet));

        //===============
        // Arming-Block
        //===============

        bool valid_packet = validate(&packet);

        if(valid_packet) {
            last_valid = packet;
            char buffer[50];
            usprintf(buffer, "P:%5d|R:%5d|Y:%5d|T:%5d|Z:%5d|F:%5d|C:%5d\n",
                     packet.pitch, packet.roll, packet.yaw, packet.throttle, packet.zero, packet.flags, packet.crc);
            putsUart0(buffer);
        }

        if(!_armed){    //PROFILE: on idle route 1135 clks (~14us)
            setPinValue(BLUE_LED, 1);
            //if button not pressed sleep
            if(!(packet.flags & WIRELESS_FLAG_BUTTON_0 && valid_packet)) {
                sleep(50);//idle
                continue;//skip ahrs
            }//PROFILE: arming seq + following 2707 clks (~33us)
            _arm_seq();//tell esc to arm motors
            _armed = true;
            pitch_pid.integral = 0.0f; pitch_pid.prev_diff = euler.x;
            roll_pid.integral  = 0.0f; roll_pid.prev_diff  = euler.y;
            yaw_pid.integral   = 0.0f; yaw_pid.prev_diff   = gyro.z;
            //else send arming sequence and start ahrs and pid loops
            mpu_read();//clear interrupts on mpu side
            clearPinInterrupt(MPU6050_INT);
            enablePinInterrupt(MPU6050_INT);//allow mpu to signal data ready
        } else {//armed
            setPinValue(BLUE_LED, 0);
            if(packet.flags & WIRELESS_FLAG_BUTTON_0 && valid_packet) {
                _disarm_seq();//tell esc to disarm motors
                _armed = false;
                clearPinInterrupt(MPU6050_INT);
                disablePinInterrupt(MPU6050_INT);//prevent from posting semaphores and accumulating
                continue;//was armed but now is not -> skip ahrs
            }
        }

        //===============
        // Gather sensor data
        //===============

        //Once armed => start reading sensors and motor control
        wait(semaphore_mpu_data_ready);
        uint8_t data = readI2c1Register(QMC5883P_ADDR, QMC5883P_STAT_R);

        //Read MPU
        MpuData mpu = mpu_read();//21000 clks
        Vec3f accel = (Vec3f){mpu.a.x, mpu.a.y, mpu.a.z};
        gyro  = (Vec3f){mpu.g.x - g_ofs.x, mpu.g.y - g_ofs.y, -(mpu.g.z - g_ofs.z)};
        Vec3f mag = {0};
        accel = correct(accel, accel_A, accel_b);
        accel = sliding_window(window_a, accel, WINDOW_SIZE, &idx_a);
        gyro  = sliding_window(window_g, gyro, WINDOW_SIZE, &idx_g);

        //if MAG ready -> read it
        if(data & QMC5883P_STAT_DRDY) {
            mag = qmc_read();//20000 clks
            float t = mag.x;
            mag.x = mag.y;
            mag.y = -t;
            mag = correct(mag, mag_A, mag_b);
            mag = sliding_window(window_m, mag, WINDOW_SIZE, &idx_m);
        }

        //===============
        // AHRS Step
        //===============

        float dt_s = deltaSeconds();
        log_delta(dt_s);
        dt_marg_s += dt_s;
        //Run the Full 9DOF MARG AHRS Update
        if(data & QMC5883P_STAT_DRDY && !(data & QMC5883P_STAT_OVFL)) {
            setPinValue(RED_LED, 1);
            euler = MARG_AHRS_update(&q_est, &accel, &gyro, &mag, dt_marg_s); // ~3000 clks (func alone)
            dt_marg_s = 0;
        }
        //Run the Partial 6DOF IMU AHRS Update
        else {
            setPinValue(RED_LED, 0);
            euler = IMU_AHRS_update(&q_est, &accel, &gyro, dt_s);
            //dt_s 'auto' zeros after function scope ends
        }

        //===============
        // Map joystick to angles
        //===============
        //need to convert 0-255 joystick range to floating point angle range of -90, +90 degrees
        // that coorespond to set-points which are in degrees
        getSetpoints(setpoints, &last_valid);

        //===============
        // PID Step
        //===============
        //calculates the (arbitrary) magnitude and direction (+/-) of the correction needed
        // in order to correct the difference between current attitude and set-point

        //each pid update ~1000 clks
        corrections[PITCH] = pid_update(&pitch_pid, setpoints[PITCH], euler.x, dt_s);   //target orientation
        corrections[ROLL] = pid_update(&roll_pid, setpoints[ROLL], euler.y, dt_s);      //target orientation
        corrections[YAW] = pid_update(&yaw_pid, setpoints[YAW], gyro.z, dt_s);          //target rate
        corrections[THROTTLE] = setpoints[THROTTLE];                                    //setpoint final

        //===============
        // Mix
        //===============
        //map the correction values to motor speeds
        mix(speeds, corrections);

        //===============
        // Send to ESC
        //===============

        svcThrottle(speeds);//3000 clks

    }//END FOR LOOP     //PROFILE: from wait data received (marg loop route) = ~50000clks (625us)
}//END TASK


/* ============================================================================
 * RC INPUT             (50hz)          (Priority: 1)
 * ============================================================================
 *  Description: Receive Controller Input update PID setpoints
 *
 *  Control Flow:
 *      Sleep 200ms (50hz)
 *      read from nrf
 *
 * */
void task_receive_input(void) {
    NRF_Packet pack = {0};

    for(;;) {
        sleep(10); //PROFILE: 64148 clks (~800us)
        lock(mutex_bus_spi);
        nrfSetRxMode();
        togglePinValue(HEARTBEAT);  //900
        uint8_t status = nrfReadReg(STATUS); //700
        nrfWriteReg(STATUS, CLEAR_STATUS_INTS);
        if(status == 0x4E) {
            unlock(mutex_bus_spi);
            continue;
        }

        nrfReadRxPayload((uint8_t*)&pack);

        //Valid? -> write to global, valid_packet = true
        //Invalid? -> discard, dont valid_packet = false, flush nrf
        atomic_write(&g_packet, &pack, sizeof(NRF_Packet));

        unlock(mutex_bus_spi);
    }
}


/* ============================================================================
 * TELEMETRY            (1hz)           (Priority: 1)
 * ============================================================================
 *  Description: Transmit battery health telemetry
 *
 * */
void task_send_telem(void) {
    for(;;) {
        sleep(1000);
        lock(mutex_bus_spi);
        nrfSetTxMode();
        unlock(mutex_bus_spi);
    }
}


/* ============================================================================
 * IDLE                 (??hz)          (Priority: 2)
 * ============================================================================
*  Description: Do nothing task
*
*/
void idle(void) {
    for(;;) yield();
}


/* ============================================================================
 * SUB-ROUTINE IMPLEMENTATION
 * ============================================================================
*/

void gpioBIsr(void) {
    if(isPinInterrupt(NRF24L01_INT)) {
        clearPinInterrupt(NRF24L01_INT);
    }
}

void gpioEIsr(void) {
    if(isPinInterrupt(MPU6050_INT)) {
        _postSemaphore(semaphore_mpu_data_ready);
        clearPinInterrupt(MPU6050_INT);
    }
}

void initTaskHw(void) {

    //COMM PROTOCOLS (uart0, sp1, i2c1)
    initUart0();
    setUart0BaudRate(921600, 80e6);
    initI2c1();
    initSpi2(USE_SS2_RX);
    setSpi2BaudRate(4e6, 80e6);
    setSpi2Mode(0, 0);

    //GPIO (mpu, qmc, nrf interrupts)
    enablePort(PORTA);
    enablePort(PORTC);
    enablePort(PORTD);
    enablePort(PORTE);
    enablePort(PORTF);

    //enable pins
    selectPinPushPullOutput(MOTOR_FRONT_LEFT);
    selectPinPushPullOutput(MOTOR_FRONT_RIGHT);
    selectPinPushPullOutput(MOTOR_BACK_LEFT);
    selectPinPushPullOutput(MOTOR_BACK_RIGHT);

    //set to use pwm
    setPinAuxFunction(MOTOR_FRONT_LEFT, GPIO_PCTL_PC4_M0PWM6);
    setPinAuxFunction(MOTOR_FRONT_RIGHT, GPIO_PCTL_PC5_M0PWM7);
    setPinAuxFunction(MOTOR_BACK_LEFT, GPIO_PCTL_PD0_M1PWM0);
    setPinAuxFunction(MOTOR_BACK_RIGHT, GPIO_PCTL_PD1_M1PWM1);

    selectPinPushPullOutput(BLUE_LED);
    selectPinPushPullOutput(RED_LED);

//    selectPinDigitalInput(QMC5883P_INT);
    selectPinDigitalInput(MPU6050_INT); //cleared when read INT_STATUS
    selectPinDigitalInput(NRF24L01_INT);
    selectPinPushPullOutput(NRF24L01_CSN);
    selectPinPushPullOutput(NRF24L01_CE);

    selectPinInterruptRisingEdge(MPU6050_INT);
    selectPinInterruptFallingEdge(NRF24L01_INT);

    //Stopwatch
    SYSCTL_RCGCWTIMER_R |= SYSCTL_RCGCWTIMER_R3;
    _delay_cycles(3);

    WTIMER3_CTL_R  &= ~(TIMER_CTL_TAEN);
    WTIMER3_CFG_R   = 0x4;
    WTIMER3_TAMR_R  = TIMER_TAMR_TAMR_PERIOD | TIMER_TAMR_TACDIR;
    WTIMER3_TAV_R   = 0xFFFFFFFF;
    WTIMER3_CTL_R  |= TIMER_CTL_TAEN;

    WTIMER3_CTL_R  &= ~(TIMER_CTL_TBEN);
    WTIMER3_CFG_R   = 0x4;
    WTIMER3_TBMR_R  = TIMER_TBMR_TBMR_1_SHOT | TIMER_TBMR_TBCDIR;
    WTIMER3_TBV_R   = 0xFFFFFFFF;
    WTIMER3_CTL_R  |= TIMER_CTL_TBEN;

    //PWM (Motors)
    //MOTOR_FRONT_LEFT    PC4 M0PWM6 : M0 PWM3 GENA
    //MOTOR_FRONT_RIGHT   PC5 M0PWM7 : M0 PWM3 GENB
    //MOTOR_BACK_LEFT     PD0 M1PWM0 : M0 PWM0 GENA
    //MOTOR_BACK_RIGHT    PD1 M1PWM1 : M0 PWM0 GENB

    SYSCTL_RCGCPWM_R |= SYSCTL_RCGCPWM_R0 | SYSCTL_RCGCPWM_R1;
    _delay_cycles(3);

    //Reset
    SYSCTL_SRPWM_R = SYSCTL_SRPWM_R1 | SYSCTL_SRPWM_R0;
    SYSCTL_SRPWM_R = 0;

    //Turn off
    PWM0_3_CTL_R = 0;
    PWM1_0_CTL_R = 0;

    //Configure
    PWM0_3_GENA_R = PWM_3_GENA_ACTCMPAD_ONE | PWM_3_GENA_ACTLOAD_ZERO;
    PWM0_3_GENB_R = PWM_3_GENB_ACTCMPBD_ONE | PWM_3_GENB_ACTLOAD_ZERO;

    PWM1_0_GENA_R = PWM_0_GENA_ACTCMPAD_ONE | PWM_0_GENA_ACTLOAD_ZERO;
    PWM1_0_GENB_R = PWM_0_GENB_ACTCMPBD_ONE | PWM_0_GENB_ACTLOAD_ZERO;

    PWM0_3_LOAD_R = 1023;
    PWM1_0_LOAD_R = 1023;

    PWM0_3_CMPA_R = 0;
    PWM0_3_CMPB_R = 0;
    PWM1_0_CMPA_R = 0;
    PWM1_0_CMPB_R = 0;

    //Turn on Generators
    PWM0_3_CTL_R = PWM_0_CTL_ENABLE;
    PWM1_0_CTL_R = PWM_1_CTL_ENABLE;

    PWM0_SYNC_R = PWM_SYNC_SYNC3;
    PWM1_SYNC_R = PWM_SYNC_SYNC0;

    //Enable Outputs
    PWM0_ENABLE_R |= PWM_ENABLE_PWM6EN | PWM_ENABLE_PWM7EN;
    PWM1_ENABLE_R |= PWM_ENABLE_PWM0EN | PWM_ENABLE_PWM1EN;

    //MODULES
    mpu_init();
    qmc_init();
    initBme280();

    initDshot();
    uint8_t channel = 1;
    uint8_t addr[] = {0x11,0x22,0x33,0x44,0x55};
    initWireless(channel, addr);
}

float minf(float a, float b) {
    bool s = a > b;
    return s * b + !s * a;
}

float maxf(float a, float b) {
    bool s = a < b;
    return s * b + !s * a;
}

float clampf(float x, float min, float max) {
    return minf(max, maxf(min, x));
}

#define COUNT2SEC .0000000125 //80MHz
float deltaSeconds(void) {
    WTIMER3_CTL_R &= ~TIMER_CTL_TAEN;
    uint32_t counts = WTIMER3_TAV_R;
    WTIMER3_TAV_R = 0;
    WTIMER3_CTL_R |= TIMER_CTL_TAEN;
    return ((float)counts) * COUNT2SEC;
}

Vec3f gyroOffsets(void) {
    uint32_t i;
    MpuData m;
    Vec3f s = {0,0,0};
    for(i = 0; i < 1000; ++i) {
        m = mpu_read();
        s.x += m.g.x;
        s.y += m.g.y;
        s.z += m.g.z;
        waitMicrosecond(2e3);
    }
    s.x /= 1000;
    s.y /= 1000;
    s.z /= 1000;
    return s;
}

Vec3f correct(Vec3f raw, float A[3][3], float b[3]) {
    return (Vec3f) {
        .x=A[0][0] * raw.x + A[0][1] * raw.y + A[0][2] * raw.z + b[0],
        .y=A[1][0] * raw.x + A[1][1] * raw.y + A[1][2] * raw.z + b[1],
        .z=A[2][0] * raw.x + A[2][1] * raw.y + A[2][2] * raw.z + b[2]
    };
}

Vec3f sliding_window(Vec3f window[], Vec3f new_data, uint8_t size, uint8_t *window_idx) {
    window[((*window_idx)++) & (size-1)] = new_data;
    uint8_t i;
    Vec3f v = {0};
    for(i = 0; i < size; ++i) {
        v.x += window[i].x;
        v.y += window[i].y;
        v.z += window[i].z;
    }
    v.x /= (float)size;
    v.y /= (float)size;
    v.z /= (float)size;
    return v;
}

//returns correction
float pid_update(PidController *pid, float setpoint, float current, float dt) {
    if (dt < 0.0001f) dt = 0.0001f;
    float diff = setpoint - current;
    //proportional
    float p = pid->kp *diff;

    //integral
    pid->integral += diff * dt;
    pid->integral = clampf(pid->integral, PID_INT_MIN, PID_INT_MAX);
    float i = pid->ki * pid->integral;

    //derivative
    float d = -pid->kd * (current - pid->prev_diff) / dt;
        pid->prev_diff = current;

    //combine & return
    return clampf(p + i + d, CORRECTION_MIN, CORRECTION_MAX);
}

void _arm_seq(void) {
    const uint16_t zeros[4] = {0,0,0,0};
    uint16_t i;
    for(i = 0; i < 500; ++i) {
        setThrottles(zeros);
        sleep(2);   //2ms
    }
}

void _disarm_seq(void) {
    const uint16_t zeros[4] = {0,0,0,0};
    setThrottles(zeros);
    sleep(500);
}

//converts pitch roll yaw joysticks [-128,127] to [-45] (degrees)
//converts throttle from [-128,127] to [0,100]
void getSetpoints(float setpoints[4], const NRF_Packet *packet) {
    setpoints[PITCH]    = LINEAR_REMAP(packet->pitch, -128.0f, 127.0f, -45.0f, 45.0f);
    setpoints[ROLL]     = LINEAR_REMAP(packet->roll,  -128.0f, 127.0f, -45.0f, 45.0f);
    setpoints[YAW]      = LINEAR_REMAP(packet->yaw,   -128.0f, 127.0f, -180.0f, 180.0f);
    setpoints[THROTTLE] = LINEAR_REMAP(packet->throttle, -128.0f, 127.0f, 0.0f, 100.0f);
}

//takes in the correction values and maps them to motor speeds [48,2047]
//Throttle is a base value where the other corrections are applied on top
//corrections are limited to +/- 100 and the throttle is 0-100
void mix(uint16_t speeds[4], const float corrections[4]) {
    // Motor mixing:
    /*
    *         Front
    *
    *  (M0)           (M1)
    *      O          O
    *       \        /
    *        +------+
    *        |  /\  |
    *        |  ||  |
    *        +------+
    *       /        \
    *      O          O
    *  (M2)           (M3)
    *
    *          Back
    *
    *       Throttle+                     Pitch-
    *           ^                           ^
    *           |                           |
    * Yaw-  < --O-- > Yaw +       Roll- < --O-- > Roll+
    *           |                           |
    *           v                           v
    */

    //throttle needs to be remapped to: [48,2047-max_correction_value*3]
    float throttle_headroom = 3.0f * ((float)CORRECTION_MAX - (float)CORRECTION_MIN) / 2.0f;
    float throttle_min = (float)DSHOT_SPEED_MIN + throttle_headroom;
    float throttle_max = (float)DSHOT_SPEED_MAX - throttle_headroom;
    float throttle_base = LINEAR_REMAP(corrections[THROTTLE], 0, 100, throttle_min, throttle_max);

    //self clamped by the remapping base to handle for headroom
    speeds[0] = throttle_base - corrections[PITCH] + corrections[ROLL] - corrections[YAW];
    speeds[1] = throttle_base - corrections[PITCH] - corrections[ROLL] + corrections[YAW];
    speeds[2] = throttle_base + corrections[PITCH] + corrections[ROLL] + corrections[YAW];
    speeds[3] = throttle_base + corrections[PITCH] - corrections[ROLL] - corrections[YAW];
}

#define M_BETA   .02f
#define RAD2DEG  57.2957795131f
#define DEG2RAD  0.0174532925f
//============================================================
//9-DOF MADGWICK
//============================================================
void MadgwickQuaternionUpdate(float q[4], float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz, float deltat);

Vec3f MARG_AHRS_update(Quaternion *q_est, const Vec3f *a, const Vec3f *g, const Vec3f *m, float dt_s) {
    float q[4];
    q[0] = q_est->w;
    q[1] = q_est->x;
    q[2] = q_est->y;
    q[3] = q_est->z;

    Quaternion q_prev = *q_est;

    float ax = a->x, ay = a->y, az = a->z,
          gx = g->x * DEG2RAD, gy = g->y * DEG2RAD, gz = g->z * DEG2RAD,
          mx = m->x, my = m->y, mz = m->z;
    MadgwickQuaternionUpdate(q, ax, ay, az, gx, gy, gz, mx, my, mz, dt_s);
    q_est->w = q[0];
    q_est->x = q[1];
    q_est->y = q[2];
    q_est->z = q[3];

    float dot = q_est->w * q_prev.w + q_est->x * q_prev.x + q_est->y * q_prev.y + q_est->z * q_prev.z;
    if (dot < 0.0f) {
        q_est->w = -q_est->w;
        q_est->x = -q_est->x;
        q_est->y = -q_est->y;
        q_est->z = -q_est->z;
    }

    float r11 = 1 - 2*(q_est->y*q_est->y + q_est->z*q_est->z);
    float r21 = 2*(q_est->x*q_est->y - q_est->w*q_est->z);
    float r31 = 2*(q_est->x*q_est->z + q_est->w*q_est->y);
    float r32 = 2*(q_est->y*q_est->z - q_est->w*q_est->x);
    float r33 = 1 - 2*(q_est->x*q_est->x + q_est->y*q_est->y);

    return (Vec3f) {
        RAD2DEG * atan2f(r32, r33),
        RAD2DEG * asinf(-r31),
        RAD2DEG * atan2f(r21, r11)
    };
}
#undef M_BETA
#undef RAD2DEG
#undef DEG2RAD

//============================================================
//6-DOF MADGWICK
//============================================================

#define M_BETA       0.01f
#define RAD2DEG     57.2957795131
#define DEG2RAD      0.0174532925
Vec3f IMU_AHRS_update(Quaternion *q_est, const Vec3f *a, const Vec3f *g, float dt_s) {
    Quaternion q_prev = *q_est;

    //Estimate
    Quaternion q_accel = {0, a->x, a->y, a->z};
    q_accel = q_norm(q_accel);
    Quaternion q_gyro = {0, g->x*.5, g->y*.5, g->z*.5};
    q_gyro = q_scale(q_gyro, DEG2RAD);
    q_gyro = q_mul(q_prev, q_gyro);

    //Objective Function
    float f[3] = {
          2*(q_prev.x*q_prev.z - q_prev.w*q_prev.y) - q_accel.x,
          2*(q_prev.w*q_prev.x + q_prev.y*q_prev.z) - q_accel.y,
          2*(0.5 - q_prev.x*q_prev.x - q_prev.y*q_prev.y) - q_accel.z,
    };

    float j[3][4] =  {
          {-2 * q_prev.y, 2 * q_prev.z, -2 * q_prev.w, 2 * q_prev.x},
          {2 * q_prev.x, 2 * q_prev.w, 2 * q_prev.z, 2 * q_prev.y},
          {0, -4 * q_prev.x, -4 * q_prev.y, 0},
    };

    //Gradiant (J' * F)
    Quaternion q_grad = {
         j[0][0]*f[0] + j[1][0]*f[1] + j[2][0]*f[2],
         j[0][1]*f[0] + j[1][1]*f[1] + j[2][1]*f[2],
         j[0][2]*f[0] + j[1][2]*f[1] + j[2][2]*f[2],
         j[0][3]*f[0] + j[1][3]*f[1] + j[2][3]*f[2]
    };
    q_grad = q_norm(q_grad);
    q_grad = q_scale(q_grad, M_BETA);
    *q_est = q_add(q_prev, q_scale(q_sub(q_gyro, q_grad), dt_s));

    float dot = q_est->w * q_prev.w + q_est->x * q_prev.x + q_est->y * q_prev.y + q_est->z * q_prev.z;
    if (dot < 0.0f) {
        q_est->w = -q_est->w;
        q_est->x = -q_est->x;
        q_est->y = -q_est->y;
        q_est->z = -q_est->z;
    }

    // Rotation matrix (body to world, assuming ZYX order)
    float r11 = 1 - 2*(q_est->y*q_est->y + q_est->z*q_est->z);
    float r21 = 2*(q_est->x*q_est->y - q_est->w*q_est->z);
    float r31 = 2*(q_est->x*q_est->z + q_est->w*q_est->y);
    float r32 = 2*(q_est->y*q_est->z - q_est->w*q_est->x);
    float r33 = 1 - 2*(q_est->x*q_est->x + q_est->y*q_est->y);

    return (Vec3f) {
        RAD2DEG * atan2f(r32, r33),
        RAD2DEG * asinf(-r31),
        RAD2DEG * atan2f(r21, r11)
    };
}
#undef M_BETA
#undef RAD2DEG
#undef DEG2RAD

//============================================================================
// Using for speed (MARG AHRS UPDATE)
//============================================================================

#define M_BETA  0.2f
void MadgwickQuaternionUpdate(float q[4], float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz, float deltat)
{
    float beta = M_BETA;
    float q1 = q[0], q2 = q[1], q3 = q[2], q4 = q[3];   // short name local variable for readability
    float norm;
    float hx, hy, _2bx, _2bz;
    float s1, s2, s3, s4;
    float qDot1, qDot2, qDot3, qDot4;

    // Auxiliary variables to avoid repeated arithmetic
    float _2q1mx;
    float _2q1my;
    float _2q1mz;
    float _2q2mx;
    float _4bx;
    float _4bz;
    float _2q1 = 2.0f * q1;
    float _2q2 = 2.0f * q2;
    float _2q3 = 2.0f * q3;
    float _2q4 = 2.0f * q4;
    float _2q1q3 = 2.0f * q1 * q3;
    float _2q3q4 = 2.0f * q3 * q4;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q1q4 = q1 * q4;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q2q4 = q2 * q4;
    float q3q3 = q3 * q3;
    float q3q4 = q3 * q4;
    float q4q4 = q4 * q4;

    // Normalise accelerometer measurement
    float an = sqrtf(ax * ax + ay * ay + az * az);
    if(an > 0.0f) {
        norm = 1.0f / an;
        ax *= norm;
        ay *= norm;
        az *= norm;
    }

    // Normalise magnetometer measurement
    float mgn = sqrtf(mx * mx + my * my + mz * mz);
    if(mgn > 0.0f) {
        norm = 1.0f / mgn;
        mx *= norm;
        my *= norm;
        mz *= norm;
    }

    // Reference direction of Earth's magnetic field
    _2q1mx = 2.0f * q1 * mx;
    _2q1my = 2.0f * q1 * my;
    _2q1mz = 2.0f * q1 * mz;
    _2q2mx = 2.0f * q2 * mx;
    hx = mx * q1q1 - _2q1my * q4 + _2q1mz * q3 + mx * q2q2 + _2q2 * my * q3 + _2q2 * mz * q4 - mx * q3q3 - mx * q4q4;
    hy = _2q1mx * q4 + my * q1q1 - _2q1mz * q2 + _2q2mx * q3 - my * q2q2 + my * q3q3 + _2q3 * mz * q4 - my * q4q4;
    _2bx = sqrtf(hx * hx + hy * hy);
    _2bz = -_2q1mx * q3 + _2q1my * q2 + mz * q1q1 + _2q2mx * q4 - mz * q2q2 + _2q3 * my * q4 - mz * q3q3 + mz * q4q4;
    _4bx = 2.0f * _2bx;
    _4bz = 2.0f * _2bz;

    // Gradient decent algorithm corrective step
    s1 = -_2q3 * (2.0f * q2q4 - _2q1q3 - ax) + _2q2 * (2.0f * q1q2 + _2q3q4 - ay) - _2bz * q3 * (_2bx * (0.5f - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx) + (-_2bx * q4 + _2bz * q2) * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my) + _2bx * q3 * (_2bx * (q1q3 + q2q4) + _2bz * (0.5f - q2q2 - q3q3) - mz);
    s2 = _2q4 * (2.0f * q2q4 - _2q1q3 - ax) + _2q1 * (2.0f * q1q2 + _2q3q4 - ay) - 4.0f * q2 * (1.0f - 2.0f * q2q2 - 2.0f * q3q3 - az) + _2bz * q4 * (_2bx * (0.5f - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx) + (_2bx * q3 + _2bz * q1) * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my) + (_2bx * q4 - _4bz * q2) * (_2bx * (q1q3 + q2q4) + _2bz * (0.5f - q2q2 - q3q3) - mz);
    s3 = -_2q1 * (2.0f * q2q4 - _2q1q3 - ax) + _2q4 * (2.0f * q1q2 + _2q3q4 - ay) - 4.0f * q3 * (1.0f - 2.0f * q2q2 - 2.0f * q3q3 - az) + (-_4bx * q3 - _2bz * q1) * (_2bx * (0.5f - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx) + (_2bx * q2 + _2bz * q4) * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my) + (_2bx * q1 - _4bz * q3) * (_2bx * (q1q3 + q2q4) + _2bz * (0.5f - q2q2 - q3q3) - mz);
    s4 = _2q2 * (2.0f * q2q4 - _2q1q3 - ax) + _2q3 * (2.0f * q1q2 + _2q3q4 - ay) + (-_4bx * q4 + _2bz * q2) * (_2bx * (0.5f - q3q3 - q4q4) + _2bz * (q2q4 - q1q3) - mx) + (-_2bx * q1 + _2bz * q3) * (_2bx * (q2q3 - q1q4) + _2bz * (q1q2 + q3q4) - my) + _2bx * q2 * (_2bx * (q1q3 + q2q4) + _2bz * (0.5f - q2q2 - q3q3) - mz);

    float sn = s1 * s1 + s2 * s2 + s3 * s3 + s4 * s4;
    if( sn > 0.0f) {
        norm = 1.0f/sqrtf(sn);
        s1 *= norm;
        s2 *= norm;
        s3 *= norm;
        s4 *= norm;
    }

    // Compute rate of change of quaternion
    qDot1 = 0.5f * (-q2 * gx - q3 * gy - q4 * gz) - beta * s1;
    qDot2 = 0.5f * (q1 * gx + q3 * gz - q4 * gy) - beta * s2;
    qDot3 = 0.5f * (q1 * gy - q2 * gz + q4 * gx) - beta * s3;
    qDot4 = 0.5f * (q1 * gz + q2 * gy - q3 * gx) - beta * s4;

    // Integrate to yield quaternion
    q1 += qDot1 * deltat;
    q2 += qDot2 * deltat;
    q3 += qDot3 * deltat;
    q4 += qDot4 * deltat;

    float qn = q1 * q1 + q2 * q2 + q3 * q3 + q4 * q4;
    if(qn > 0.0f) {
        norm = 1.0f/sqrtf(qn);
        q[0] = q1 * norm;
        q[1] = q2 * norm;
        q[2] = q3 * norm;
        q[3] = q4 * norm;
    }
}
