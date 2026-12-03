/**
 * @file main.c
 * @brief Runs every unit-test suite. Exit status is the number of failed cases (capped).
 *        Takes the case selection of ut_args (--list, --case NAME, --shard I/N).
 */
#include "mon_watch.h"
#include "nan_watch.h"
#include "ut.h"

void suite_azos(void);
void suite_azos_os(void);
void suite_fcs(void);
void suite_fcs_faults(void);
void suite_lane_vote(void);
void suite_fcs_vis(void);
void suite_buses(void);
void suite_obstacles(void);
void suite_sim_obstacles(void);
void suite_route_plan(void);
void suite_drivetrain(void);
void suite_fms(void);
void suite_geo(void);
void suite_plan(void);
void suite_fms_path(void);
void suite_terrain(void);
void suite_cue(void);
void suite_pad(void);
void suite_act(void);
void suite_noise(void);
void suite_cigi(void);
void suite_params(void);
void suite_gtiles(void);
void suite_bit(void);
void suite_aural(void);
void suite_app(void);
void suite_safety(void);
void suite_elec(void);
void suite_camera(void);
void suite_vision(void);
void suite_lidar(void);
void suite_vis_lidar(void);
void suite_bcu(void);
void suite_mon(void);
void suite_ecu(void);
void suite_advice(void);

int main(int argc, char **argv)
{
    int failures;
    if (ut_args(argc, argv) != 0) {
        return 2;
    }
    mon_watch_install(); /* no lane monitor trips unless a case expects it */
    nan_watch_install(); /* no lane records a value that is not a number unless a case expects it */
    suite_azos();
    suite_azos_os();
    suite_fcs();
    suite_fcs_faults();
    suite_lane_vote();
    suite_fcs_vis();
    suite_buses();
    suite_obstacles();
    suite_drivetrain();
    suite_geo();
    suite_fms();
    suite_plan();
    suite_fms_path();
    suite_terrain();
    suite_sim_obstacles();
    suite_route_plan();
    suite_cue();
    suite_pad();
    suite_act();
    suite_noise();
    suite_cigi();
    suite_params();
    suite_gtiles();
    suite_bit();
    suite_aural();
    suite_app();
    suite_safety();
    suite_elec();
    suite_camera();
    suite_vision();
    suite_lidar();
    suite_vis_lidar();
    suite_bcu();
    suite_mon();
    suite_ecu();
    suite_advice();
    failures = ut_total_failures();
    return (failures > 100) ? 100 : failures;
}
