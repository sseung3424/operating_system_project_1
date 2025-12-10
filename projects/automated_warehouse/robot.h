#ifndef _PROJECTS_PROJECT1_ROBOT_H__
#define _PROJECTS_PROJECT1_ROBOT_H__

#include "projects/automated_warehouse/aw_message.h"

/**
 * A Structure representing robot
 */
struct robot {
    const char* name;
    int row;
    int col;
    int required_payload;
    int current_payload; 
    bool checkpoint_done;
};
char *final_dest;

void setRobot(struct robot* _robot, const char* name, int row, int col, int required_payload, int current_payload);
void calculate_path(struct robot* robot, struct message* msg, char target_char);
void get_target_position (char dest, int *row, int *col);
bool is_valid(int row, int col, int required_payload);
bool find_retreat_path(int sr, int sc, int required_payload,
    int* rr, int* rc, int robot_idx,
    struct message* s_msg);
    bool is_dest_cell(int row, int col);
    bool is_robot_on(int row, int col);
    bool is_future_position_conflict(int r, int c,
                                     int self_idx,
                                     struct message *s_msg);

#endif