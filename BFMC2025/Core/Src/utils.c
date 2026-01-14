/*
 * utils.c
 *
 *  Created on: Aug 22, 2024
 *      Author: Federico Brunella
 */

#include "utils.h"
#include "vehicleConfig.h"

#include <stdlib.h>
#include <stdbool.h>
#include <string.h>

void parseCSV(const char *csvString, float *values) {
    char *token;
    char *copy = strdup(csvString); // Make a copy of the string to avoid modifying the original
    int index = 0;

    token = strtok(copy, ",");
    while (token != NULL && index < UART_MAX_NUM_RECEIVING_VALUES) {
        values[index++] = strtof(token, NULL); // Convert token to float and store in the array
        token = strtok(NULL, ",");
    }

    free(copy); // Free the dynamically allocated memory for the copied string
}

