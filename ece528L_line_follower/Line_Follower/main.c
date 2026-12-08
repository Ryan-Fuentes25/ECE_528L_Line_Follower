/**
 * @file main.c
 *
 * @brief Main source code for the Line_Follower program.
 *
 * This file contains the main entry point for the Line_Follower program.
 * The main controller demonstrates a Line Follower robot without using an advanced algorithm.
 *
 * It interfaces the following peripherals using GPIO to demonstrate line following:
 *  - 8-Channel QTRX Sensor Array module
 *
 * Timers are used in this lab:
 *  - SysTick:  Used to generate periodic interrupts at a specified rate (1 kHz)
 *  - Timer A0: Used to generate PWM signals that will be used to drive the DC motors
 *  - Timer A1: Used to generate periodic interrupts at a specified rate (1 kHz)
 *
 * @note For more information regarding the 8-Channel QTRX Sensor Array module,
 * refer to the product page: https://www.pololu.com/product/3672
 *
 * @author Ryan Fuentes
 *
 */

#include "msp.h"
#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/GPIO.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/Timer_A1_Interrupt.h"
#include "inc/SysTick_Interrupt.h"
#include "inc/Reflectance_Sensor.h"

// Initialize constant PWM duty cycle values for the motors
#define PWM_NOMINAL 4000

// Slower duty cycles for the inside wheel when steering back to the line
#define PWM_SLOW    1500
#define PWM_SLOWER  500

// Timing for the turns (in ms), these are just tuning numbers
#define INCH_FORWARD_MS 150
#define TURN_90_MIN_MS  250
#define TURN_180_MIN_MS 600

// Initialize a global variable for Timer A1 to keep track of elapsed time in milliseconds
static uint32_t Timer_A1_ms_elapsed = 0;

// Counts SysTick interrupts (1 ms each), used to time the turns
static volatile uint32_t SysTick_ms = 0;

typedef enum
{
    CENTER              = 0b00011000,
    SLIGHT_LEFT_CENTER  = 0b00011100,
    SLIGHT_RIGHT_CENTER = 0b00111000,
    FAR_LEFT            = 0b00000001,
    FAR_RIGHT           = 0b10000000,
    LEFT_TURN           = 0b11111000,
    RIGHT_TURN          = 0b00011111,
    T_INTERSECTION      = 0b11111111,
    DEAD_END            = 0b00000000
} Line_Position;

// States for the line follower FSM
typedef enum
{
    MOVE_FORWARD,
    MOVE_TO_LEFT,
    MOVE_TO_RIGHT,
    INCH_FORWARD,
    TURN_LEFT,
    TURN_RIGHT,
    TURN_AROUND,
    STOPPED
} Robot_State;

// Global variables for the controller
static Robot_State Current_State = MOVE_FORWARD;    // what the FSM is doing right now
static Robot_State Turn_After_Inch = TURN_LEFT;     // which turn comes after inching forward
static uint32_t State_Start_ms = 0;                 // SysTick_ms when the state started
static uint8_t Found_Line = 0;                      // 1 once the sensor has seen the line
static uint8_t Cross_Junction = 0;                  // 1 while driving straight across the T
static uint8_t T_Stage = 0;                         // where we are in exploring the T (see below)

/*
 * T_Stage values:
 *  0 = driving to the T-intersection
 *  1 = driving down the left arm
 *  2 = back from the left arm, going to the right arm
 *  3 = driving down the right arm
 *  4 = back from the right arm
 *  5 = going home to the start (the dead end)
 */

/**
 * @brief Looks at the reflectance sensor data and sets the LEDs to match the line position.
 *
 * The LED colors follow the table in the lab procedure. LED1 is on for the turns
 * and the RGB LED shows which position was detected.
 *
 * @param reflectance_sensor_data 8-bit value from the reflectance sensor (1 = black, 0 = white)
 *
 * @return None
 */
void Detect_Line_Position(uint8_t reflectance_sensor_data)
{
    switch(reflectance_sensor_data)
    {
        case CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_GREEN);
        }
        break;

        case SLIGHT_LEFT_CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_YELLOW);
        }
        break;

        case SLIGHT_RIGHT_CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_PINK);
        }
        break;

        case FAR_LEFT:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_WHITE);
        }
        break;

        case FAR_RIGHT:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_SKY_BLUE);
        }
        break;

        case LEFT_TURN:
        {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_WHITE);
        }
        break;

        case RIGHT_TURN:
        {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_SKY_BLUE);
        }
        break;

        case T_INTERSECTION:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_BLUE);
        }
        break;

        case DEAD_END:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_RED);
        }
        break;

        default:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_OFF);
        }
        break;
    }
}

/**
 * @brief Changes the FSM state and remembers when it changed.
 *
 * @param new_state The state to go to
 *
 * @return None
 */
static void Set_State(Robot_State new_state)
{
    Current_State = new_state;
    State_Start_ms = SysTick_ms;
}

/**
 * @brief Checks if a turn is finished.
 *
 * A turn is done when the minimum time has passed and the line
 * is back under the middle of the sensor array.
 *
 * @param data The latest reflectance sensor data
 * @param min_ms Minimum time (in ms) to keep turning
 *
 * @return 1 if the turn is done, 0 if not
 */
static uint8_t Turn_Done(uint8_t data, uint32_t min_ms)
{
    // Keep turning until enough time has passed
    if ((SysTick_ms - State_Start_ms) < min_ms)
    {
        return 0;
    }

    // Then keep turning until the line is in the middle again
    if ((data == CENTER) || (data == SLIGHT_LEFT_CENTER) || (data == SLIGHT_RIGHT_CENTER))
    {
        return 1;
    }

    return 0;
}

/**
 * @brief Drives along the line and picks the next state (MOVE_FORWARD, MOVE_TO_LEFT,
 * MOVE_TO_RIGHT, or the start of a turn / stop).
 *
 * The position from Reflectance_Sensor_Position is used for steering:
 *  - between -47 and 47: go straight
 *  - 47 or more: line is on the right, steer right
 *  - -47 or less: line is on the left, steer left
 * Turns, the T-intersection and the dead end are checked first.
 *
 * @param data The latest reflectance sensor data
 *
 * @return None
 */
static void Follow_Line(uint8_t data)
{
    int32_t position = Reflectance_Sensor_Position(data);

    // Crossing the T on the way to the right arm, so just go straight until it's gone
    if (Cross_Junction)
    {
        if ((data == RIGHT_TURN) || (data == LEFT_TURN) || (data == T_INTERSECTION))
        {
            Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
            return;
        }
        Cross_Junction = 0;
    }

    // All white
    if (data == DEAD_END)
    {
        // At the start the robot is sitting before the line, or a glitch: drive straight
        if ((Found_Line == 0) || (T_Stage == 0) || (T_Stage == 2) || (T_Stage == 4))
        {
            Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
        }
        // End of an arm of the T, so turn around
        else if ((T_Stage == 1) || (T_Stage == 3))
        {
            T_Stage++;
            Set_State(TURN_AROUND);
        }
        // Back at the start of the line, so stop
        else
        {
            Motor_Stop();
            Set_State(STOPPED);
        }
        return;
    }

    Found_Line = 1;

    // T-intersection: explore the left arm first
    if (data == T_INTERSECTION)
    {
        if (T_Stage == 0)
        {
            T_Stage = 1;
            Turn_After_Inch = TURN_LEFT;
            Set_State(INCH_FORWARD);
        }
        else
        {
            Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
        }
        return;
    }

    // Left turn
    if (data == LEFT_TURN)
    {
        // Coming back from the right arm, the stem of the T is on the left, so we go home
        if (T_Stage == 4)
        {
            T_Stage = 5;
        }
        Turn_After_Inch = TURN_LEFT;
        Set_State(INCH_FORWARD);
        return;
    }

    // Right turn
    if (data == RIGHT_TURN)
    {
        // Coming back from the left arm, the stem of the T is on the right
        // but we want to keep going straight to the right arm
        if (T_Stage == 2)
        {
            T_Stage = 3;
            Cross_Junction = 1;
            Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
        }
        else
        {
            Turn_After_Inch = TURN_RIGHT;
            Set_State(INCH_FORWARD);
        }
        return;
    }

    // Line is far to the left of the robot, so steer hard left
    if (position <= -332)
    {
        Motor_Forward(PWM_SLOWER, PWM_NOMINAL);
        Set_State(MOVE_TO_LEFT);
    }
    // Line is a little to the left, so steer left
    else if (position <= -47)
    {
        Motor_Forward(PWM_SLOW, PWM_NOMINAL);
        Set_State(MOVE_TO_LEFT);
    }
    // Line is far to the right of the robot, so steer hard right
    else if (position >= 332)
    {
        Motor_Forward(PWM_NOMINAL, PWM_SLOWER);
        Set_State(MOVE_TO_RIGHT);
    }
    // Line is a little to the right, so steer right
    else if (position >= 47)
    {
        Motor_Forward(PWM_NOMINAL, PWM_SLOW);
        Set_State(MOVE_TO_RIGHT);
    }
    // Line is in the middle, so go straight
    else
    {
        Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
        Set_State(MOVE_FORWARD);
    }
}

/**
 * @brief The Line Follower controller (one step of the FSM).
 *
 * Gets called every time the reflectance sensor is sampled (every 10 ms).
 * It runs the FSM that drives the motors based on the latest sensor data.
 *
 * @param data The latest reflectance sensor data
 *
 * @return None
 */
void Line_Follower_Controller(uint8_t data)
{
    switch (Current_State)
    {
        case MOVE_FORWARD:
        case MOVE_TO_LEFT:
        case MOVE_TO_RIGHT:
        {
            Follow_Line(data);
        }
        break;

        case INCH_FORWARD:
        {
            // Creep forward so the wheels are over the intersection before turning
            Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);
            if ((SysTick_ms - State_Start_ms) >= INCH_FORWARD_MS)
            {
                Set_State(Turn_After_Inch);
            }
        }
        break;

        case TURN_LEFT:
        {
            Motor_Left(PWM_NOMINAL, PWM_NOMINAL);
            if (Turn_Done(data, TURN_90_MIN_MS))
            {
                Set_State(MOVE_FORWARD);
            }
        }
        break;

        case TURN_RIGHT:
        {
            Motor_Right(PWM_NOMINAL, PWM_NOMINAL);
            if (Turn_Done(data, TURN_90_MIN_MS))
            {
                Set_State(MOVE_FORWARD);
            }
        }
        break;

        case TURN_AROUND:
        {
            Motor_Left(PWM_NOMINAL, PWM_NOMINAL);
            if (Turn_Done(data, TURN_180_MIN_MS))
            {
                Set_State(MOVE_FORWARD);
            }
        }
        break;

        case STOPPED:
        default:
        {
            Motor_Stop();
        }
        break;
    }
}

/**
 * @brief SysTick interrupt handler, runs every 1 ms.
 *
 * It only counts milliseconds so the controller can time its turns.
 *
 * @param None
 *
 * @return None
 */
void SysTick_Handler(void)
{
    SysTick_ms++;
}

/**
 * @brief Periodic task for Timer A1 (runs every 1 ms).
 *
 * Every 10 ms it tells the reflectance sensor to start sampling.
 * 1 ms later it reads the sensor, updates the LEDs with Detect_Line_Position
 * and runs the controller.
 *
 * @param None
 *
 * @return None
 */
void Timer_A1_Periodic_Task(void)
{
    // Increment Timer_A1_ms_elapsed by 1 every time the Timer A1 periodic interrupt occurs
    Timer_A1_ms_elapsed++;

    // Start the process of reading the reflectance sensor array every 10 ms (i.e. 10, 20, 30, ...)
    if ((Timer_A1_ms_elapsed % 10) == 0)
    {
        Reflectance_Sensor_Start();
    }

    // Finish reading the reflectance sensor array after 1 ms (i.e. 11, 21, 31, ...)
    // The > 1 skips the very first tick since no sampling was started yet
    if (((Timer_A1_ms_elapsed % 10) == 1) && (Timer_A1_ms_elapsed > 1))
    {
        uint8_t Reflectance_Sensor_Data = Reflectance_Sensor_End();
        Detect_Line_Position(Reflectance_Sensor_Data);
        Line_Follower_Controller(Reflectance_Sensor_Data);
    }
}

int main(void)
{
    // Ensure that interrupts are disabled during initialization
    DisableInterrupts();

    // Initialize the 48 MHz Clock
    Clock_Init48MHz();

    // Initialize the built-in red LED and the RGB LED on the MSP432 microcontroller
    LED1_Init();
    LED2_Init();

    // Initialize the EUSCI_A0_UART module
    EUSCI_A0_UART_Init_Printf();

    // Initialize the 8-Channel QTRX Reflectance Sensor Array module
    Reflectance_Sensor_Init();

    // Initialize the motors
    Motor_Init();

    // Initialize the SysTick timer to generate periodic interrupts every 1 ms
    SysTick_Interrupt_Init(SYSTICK_INT_NUM_CLK_CYCLES, SYSTICK_INT_PRIORITY);

    // Initialize Timer A1 periodic interrupts every 1 ms
    Timer_A1_Interrupt_Init(&Timer_A1_Periodic_Task, TIMER_A1_INT_CCR0_VALUE);

    // Enable the interrupts used by the modules
    EnableInterrupts();

    while(1)
    {

    }
}
