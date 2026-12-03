/**
 * @file nan_watch.h
 * @brief No lane records a value that is not a number in a test case unless the case expects it
 *        (nan_watch.c).
 */
#ifndef NAN_WATCH_H
#define NAN_WATCH_H

/** Run the check after every case of ut_run. */
void nan_watch_install(void);
/** The case now running puts in a value that is not a number, or expects one. */
void nan_watch_expect(void);

#endif /* NAN_WATCH_H */
