/**
 * @file main.c
 * @brief Runs every unit-test suite. Exit status is the number of failed cases (capped).
 */
#include "ut.h"

void suite_azos(void);
void suite_fcs(void);
void suite_drivetrain(void);

int main(void)
{
    int failures;
    suite_azos();
    suite_fcs();
    suite_drivetrain();
    failures = ut_total_failures();
    return (failures > 100) ? 100 : failures;
}
