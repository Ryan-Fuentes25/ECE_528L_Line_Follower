# ECE 528/L - Robotics and Embedded Systems with Lab
**CSU Northridge**

**Department of Electrical and Computer Engineering**

## Line Follower Lab
The Line Follower lab interfaces with the following:

* User LEDs of the TI MSP432 LaunchPad
* Pololu Gearmotor with Encoder - [Product Link](https://www.pololu.com/product/3675)
* 8-Channel QTRX Sensor Array - [Product Link](https://www.pololu.com/product/3672)

## Pre-Lab Assignment

**Name:** Ryan Fuentes

### Question 1: Chassis_Board_LEDs_Init

P8.0, P8.5, P8.6, and P8.7 are the chassis board LEDs, so the mask for them is 0xE1 (Bits 0, 5, 6, and 7).

```c
void Chassis_Board_LEDs_Init()
{
    // Configure P8.0, P8.5, P8.6, and P8.7 as GPIO pins
    // by clearing those bits in the SEL0 and SEL1 registers
    P8->SEL0 &= ~0xE1;
    P8->SEL1 &= ~0xE1;

    // Set the pins as outputs by setting those bits in the DIR register
    P8->DIR |= 0xE1;

    // Start with all of the LEDs off (output value of 0)
    P8->OUT &= ~0xE1;
}
```

### Question 2: Print_Tenth

The full program is saved as `print_tenth.c` in this repository.

```c
void Print_Tenth()
{
    // Go from 10 to 51
    for (int i = 10; i <= 51; i++)
    {
        // 10, 20, 30, 40, 50
        if ((i % 10) == 0)
        {
            printf("Index %d: Every 10th iteration.\n", i);
        }
        // 11, 21, 31, 41, 51
        else if ((i % 10) == 1)
        {
            printf("Index %d: Following the 10th iteration.\n", i);
        }
    }
}
```

Output:

```
Index 10: Every 10th iteration.
Index 11: Following the 10th iteration.
Index 20: Every 10th iteration.
Index 21: Following the 10th iteration.
Index 30: Every 10th iteration.
Index 31: Following the 10th iteration.
Index 40: Every 10th iteration.
Index 41: Following the 10th iteration.
Index 50: Every 10th iteration.
Index 51: Following the 10th iteration.
```
