/**
 * @file main.c
 * @brief Runs every unit-test suite. Exit status is the number of failed cases (capped).
 */
#include "ut.h"

void suite_azos(void);

int main(void)
{
    int failures;
    suite_azos();
    failures = ut_total_failures();
    return (failures > 100) ? 100 : failures;
}
