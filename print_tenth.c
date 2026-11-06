/**
 * @file print_tenth.c
 *
 * @brief Main source code for Print Tenth program.
 *
 * This file contains the main entry point and the implementation
 * of the Print_Tenth function that iterates from 10 to 51 and
 * prints a message every 10th iteration (10, 20, 30, 40, 50)
 * and a different message following the 10th iteration (11, 21,
 * 31, 41, 51).
 *
 * @author Ryan Fuentes
 */

#include <stdio.h>

void Print_Tenth();

int main()
{
    Print_Tenth();
    return 0;
}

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
