#ifndef __PROJECTS_AUTOMATED_WAREHOUSE_H__
#define __PROJECTS_AUTOMATED_WAREHOUSE_H__

struct cnt_args {
    int r_num;
    char* dest;
};

void run_cnt(void *args_void);
void run_thread(void *index);
void run_automated_warehouse(char **argv);

#endif 
